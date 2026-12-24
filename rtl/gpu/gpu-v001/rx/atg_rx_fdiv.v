/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_fdiv: fp32 divider a / b, 1 quotient bit per cycle (fanout <= 16).
 * RNE, denormals flushed, canonical NaN 0x7FC00000.
 * Under !SYNTH_KINTEX7 (ASIC): SRT Radix-2 carry-save divider (<= 11 cmos3).
 */

`timescale 1ns / 1ps
`default_nettype none

`ifndef SYNTH_ASIC
(* keep_hierarchy = "yes" *)
`endif
module atg_rx_fdiv (
	input wire clk,
	input wire rst_n,
	input wire i_start,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	output wire busy,
	output wire o_done,
	output wire [31:0] o_r
);
	wire [11:0] unused_done_v;
	atg_rx_fdiv_core u_core (
		.clk(clk), .rst_n(rst_n), .i_start(i_start),
		.i_a(i_a), .i_b(i_b),
		.busy(busy), .o_done(o_done), .o_done_v(unused_done_v), .o_r(o_r)
	);
	wire unused_ok = &{1'b0, unused_done_v};
endmodule

`ifndef SYNTH_ASIC
(* keep_hierarchy = "yes" *)
`endif
module atg_rx_fdiv_asic (
	input wire clk,
	input wire rst_n,
	input wire i_start,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	output wire busy,
	output wire o_done,
	output wire [3:0] o_done_v,
	output wire [31:0] o_r
);
	wire [7:0] unused_done_hi;
	atg_rx_fdiv_core u_core (
		.clk(clk), .rst_n(rst_n), .i_start(i_start),
		.i_a(i_a), .i_b(i_b),
		.busy(busy), .o_done(o_done), .o_done_v({unused_done_hi, o_done_v}), .o_r(o_r)
	);
	wire unused_hi = &{1'b0, unused_done_hi};
endmodule

`ifndef SYNTH_ASIC
(* keep_hierarchy = "yes" *)
`endif
module atg_rx_fdiv_asic_v (
	input wire clk,
	input wire rst_n,
	input wire i_start,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	output wire busy,
	output wire o_done,
	output wire [11:0] o_done_v,
	output wire [31:0] o_r
);
	atg_rx_fdiv_core u_core (
		.clk(clk), .rst_n(rst_n), .i_start(i_start),
		.i_a(i_a), .i_b(i_b),
		.busy(busy), .o_done(o_done), .o_done_v(o_done_v), .o_r(o_r)
	);
endmodule

module atg_rx_fdiv_core (
	input wire clk,
	input wire rst_n,
	input wire i_start,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	output wire busy,
	output reg o_done,
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	output reg [11:0] o_done_v,
	output reg [31:0] o_r
);
	wire rst_sync = !rst_n;

	wire [7:0] ea = i_a[30:23];
	wire [7:0] eb = i_b[30:23];
	wire ea_ff_lo = &ea[5:0];
	wire ea_z_lo  = (ea[5:0] == 6'd0);
	wire eb_ff_lo = &eb[5:0];
	wire eb_z_lo  = (eb[5:0] == 6'd0);
	wire za = (ea[7:6] == 2'b00) && ea_z_lo;
	wire zb = (eb[7:6] == 2'b00) && eb_z_lo;
	wire ea_ff = (ea[7:6] == 2'b11) && ea_ff_lo;
	wire eb_ff = (eb[7:6] == 2'b11) && eb_ff_lo;
	wire sp_a = za || ea_ff;
	wire sp_b = zb || eb_ff;

	wire ma_nz_0 = (i_a[5:0]   != 6'd0);
	wire ma_nz_1 = (i_a[11:6]  != 6'd0);
	wire ma_nz_2 = (i_a[17:12] != 6'd0);
	wire ma_nz_3 = (i_a[22:18] != 5'd0);
	(* keep = "true" *) wire ma_nz = ma_nz_0 || ma_nz_1 || ma_nz_2 || ma_nz_3;

	wire mb_nz_0 = (i_b[5:0]   != 6'd0);
	wire mb_nz_1 = (i_b[11:6]  != 6'd0);
	wire mb_nz_2 = (i_b[17:12] != 6'd0);
	wire mb_nz_3 = (i_b[22:18] != 5'd0);
	(* keep = "true" *) wire mb_nz = mb_nz_0 || mb_nz_1 || mb_nz_2 || mb_nz_3;

	wire s = i_a[31] ^ i_b[31];
	wire [23:0] ma = {1'b1, i_a[22:0]};
	wire [23:0] mb = {1'b1, i_b[22:0]};

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg prep_ctrl_a, prep_ctrl_b, prep_ctrl_c, prep_ctrl_d0, prep_ctrl_d1, prep_ctrl_e, prep_ctrl_e1, prep_ctrl_f0, prep_ctrl_f1, prep_ctrl_g, prep_ctrl_r0, prep_ctrl_r1, prep_ctrl_fsm, prep_ctrl_fsm_b, prep_ctrl_fsm2, prep_ctrl_fsm2_b, prep_ctrl_h, prep_ctrl_q, prep_ctrl_p, prep_ctrl_p1, prep_ctrl_p2, prep_ctrl_qa1, prep_ctrl_qa2, prep_ctrl_qb1, prep_ctrl_qb2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg run_ctrl_a, run_ctrl_b, run_ctrl_c, run_ctrl_c0, run_ctrl_c1, run_ctrl_c2, run_ctrl_d, run_ctrl_rnd, run_ctrl_rnd_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg run_q0_a, run_q0_a1, run_q0_b, run_q0_b1, run_q0_t0, run_q0_t1, run_q0_t2, run_q0_t3, run_q1_a, run_q1_a1, run_q1_b, run_q1_b1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg run_r0, run_r0_s0, run_r0_s1, run_r0_c0, run_r0_c1, run_r1, run_r1_s0, run_r1_s1, run_r1_c0, run_r1_c1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg r_last, r_last_0, r_last_1, r_last_2, r_last_rnd, r_last_rnd_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg round_s1_ctrl, round_s1_neg, round_s1_neg_b, round_s1_a, round_s1_b, round_s1_c, round_s1_c1, round_s1_d0, round_s1_d1, round_s1_d2, round_s1_d3, round_s1_d4, round_s1_e, round_s1_f, round_s1_g;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg round_s2_ctrl, round_s2_a, round_s2_b, round_s2_c, round_s2_c0, round_s2_c1, round_s2_d, round_s2_e, round_s2_f, round_s2_g, round_s2_h;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [17:0] r_idle_rep;
	reg sgn;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg r_sp_any, r_sp_any_a, r_sp_any_b, r_sp_any_c0, r_sp_any_c1, r_sp_any_d, r_sp_any_e, r_sp_any_e1, r_sp_any_e2;
	reg r_sp_nan, r_sp_exp_ff;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg r_ma_lt_mb_a, r_ma_lt_mb_a0, r_ma_lt_mb_a1, r_ma_lt_mb_b0, r_ma_lt_mb_b1;
	(* extract_reset = "no" *) reg [9:0] r_eab;
	(* extract_reset = "no" *) reg [23:0] r_ma;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg r_round_up_a, r_round_up_b;
	(* extract_reset = "no" *) reg [24:0] r_m0_inc;
	(* extract_reset = "no" *) reg [7:0] r_ef_0, r_ef_1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg r_mz_0_a0, r_mz_0_a1, r_mz_0_b, r_mz_0_nz0, r_mz_0_nz1, r_mz_0_nzb, r_mz_0_z0, r_mz_0_z1, r_mz_0_zb;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg r_mz_1_a0, r_mz_1_a1, r_mz_1_b;
	reg [4:0] cnt;
	reg [9:0] e;
	(* extract_reset = "no" *) reg [23:0] d_lo, d_hi;
	(* extract_reset = "no" *) reg [24:0] q_reg;

	assign busy = prep_ctrl_a || run_ctrl_a || round_s1_ctrl || round_s2_ctrl;

	/* ma < mb via am_sub borrow-out */
	wire [22:0] ma_mb_unused;
	wire ma_lt_mb_raw;
	am_sub #(.W(23)) u_ma_lt_mb (.a(i_a[22:0]), .b(i_b[22:0]), .bi(1'b0), .d(ma_mb_unused), .bo(ma_lt_mb_raw));

	/* Exponent difference */
	wire [9:0] eab, e_n;
	wire [4:0] cnt_m1;
	wire eab_bo_unused, en_co_unused, cm_bo_unused;
	am_sub #(.W(10)) u_eab (.a({2'b00, ea}), .b({2'b00, eb}), .bi(1'b0), .d(eab), .bo(eab_bo_unused));
	am_add #(.W(10)) u_e_n (.a(r_eab), .b(10'd126), .ci(!r_ma_lt_mb_a), .s(e_n), .co(en_co_unused));
	am_sub #(.W(5)) u_cnt (.a(cnt), .b(5'd0), .bi(1'b1), .d(cnt_m1), .bo(cm_bo_unused));

	(* keep = "true" *) wire [12:0] rem_init_lo = {
		r_ma_lt_mb_a1 ? r_ma[11:6] : r_ma[12:7],
		r_ma_lt_mb_a0 ? {r_ma[5:0], 1'b0} : r_ma[6:0]
	};
	(* keep = "true" *) wire [24:13] rem_init_hi = {
		r_ma_lt_mb_b1 ? r_ma[23:18] : {1'b0, r_ma[23:19]},
		r_ma_lt_mb_b0 ? r_ma[17:12] : r_ma[18:13]
	};

	/* round_s1 common arithmetic */
	wire [24:0] m0_inc_w;
	wire [9:0] e_p1_w;
	wire m0_co_unused, ep1_co_unused;
	am_add #(.W(25)) u_m0 (.a({1'b0, q_reg[24:1]}), .b(25'd1), .ci(1'b0), .s(m0_inc_w), .co(m0_co_unused));
	am_add #(.W(10)) u_ef (.a(e), .b(10'd1), .ci(1'b0), .s(e_p1_w), .co(ep1_co_unused));

	(* keep = "true" *) wire ovf_0_w = !e[9] && (e[8] || (&e[7:0]));
	(* keep = "true" *) wire udf_0_w = e[9] || (e[8:0] == 9'd0);
	(* keep = "true" *) wire ovf_1_w = !e[9] && (e[8] || (&e[7:1]));
	(* keep = "true" *) wire udf_1_w = e[9] && (e != 10'h3FF);

	wire [7:0] ef_0_w = ovf_0_w ? 8'hFF : (udf_0_w ? 8'h00 : e[7:0]);
	wire [7:0] ef_1_w = ovf_1_w ? 8'hFF : (udf_1_w ? 8'h00 : e_p1_w[7:0]);
	wire mz_0_w = ovf_0_w || udf_0_w;
	wire mz_1_w = ovf_1_w || udf_1_w;

	(* keep = "true" *) wire sp_nan = (ea_ff && (ma_nz || eb_ff)) || (eb_ff && mb_nz) || (za && zb);
	(* keep = "true" *) wire sp_exp_ff = ea_ff || zb || (eb_ff && mb_nz);
	wire sp_any = sp_a || sp_b;
	(* keep = "true" *) wire start_ok_a = i_start && !prep_ctrl_a && !run_ctrl_a && !round_s1_ctrl && !round_s2_ctrl;
	(* keep = "true" *) wire start_ok_b = i_start && !prep_ctrl_b && !run_ctrl_b && !round_s1_ctrl && !round_s2_ctrl;
	(* keep = "true" *) wire start_ok_c0 = i_start && !prep_ctrl_h && !run_ctrl_d && !round_s1_e && !round_s2_c0;
	(* keep = "true" *) wire start_ok_c1 = i_start && !prep_ctrl_e && !run_ctrl_d && !round_s1_f && !round_s2_c1;
	(* keep = "true" *) wire start_ok_c2a = i_start && !prep_ctrl_p && !run_ctrl_c1 && !round_s1_g && !round_s2_f;
	(* keep = "true" *) wire start_ok_c2b = i_start && !prep_ctrl_fsm2_b && !run_ctrl_c0 && !round_s1_g && !round_s2_g;
	(* keep = "true" *) wire start_ok_c_ir = i_start && !prep_ctrl_fsm_b && !run_ctrl_c2 && !round_s1_c && !round_s2_h;
	(* keep = "true" *) wire start_ok_d = i_start && !prep_ctrl_e && !run_ctrl_c2 && !round_s1_f && !round_s2_d;

	wire start_d0, start_d1, start_d2, start_d3;
	wire start_d0_rnd, start_d3_rnd;
	wire start_m0, start_m1, start_eab;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sd0 (.I0(start_ok_a), .O(start_d0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sd1 (.I0(start_ok_a), .O(start_d1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sd2 (.I0(start_ok_b), .O(start_d2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sd3 (.I0(start_ok_b), .O(start_d3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sm0 (.I0(start_ok_a), .O(start_m0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sm1 (.I0(start_ok_b), .O(start_m1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_seab (.I0(start_ok_b), .O(start_eab));
	assign start_d0_rnd = start_d0;
	assign start_d3_rnd = start_d3;
	wire [13:0] start_as_en = 14'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
	assign start_d0 = start_ok_a;
	assign start_d1 = start_ok_a;
	assign start_d2 = start_ok_b;
	assign start_d3 = start_ok_b;
	assign start_d0_rnd = start_ok_a;
	assign start_d3_rnd = start_ok_b;
	assign start_m0 = start_ok_a;
	assign start_m1 = start_ok_b;
	assign start_eab = start_ok_b;
	wire [13:0] start_as_en = 14'd0;
`else
	assign start_d0     = 1'b0;
	assign start_d1     = 1'b0;
	assign start_d2     = 1'b0;
	assign start_d3     = 1'b0;
	assign start_d0_rnd = 1'b0;
	assign start_d3_rnd = 1'b0;
	assign start_m0     = 1'b0;
	assign start_m1     = 1'b0;
	assign start_eab    = 1'b0;
	/* <= 6 bits per start enable (2*6=12 loads); i_start drives 18 2-input gates */
	wire [17:0] start_as_en;
	genvar gst;
	generate
	for (gst = 0; gst < 18; gst = gst + 1) begin : g_st_en
		assign start_as_en[gst] = i_start && r_idle_rep[gst];
	end
	endgenerate
`endif

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire prep_sp_a0 = prep_ctrl_a && r_sp_any_a;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire prep_sp_a1 = prep_ctrl_a && r_sp_any_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire prep_sp_b0 = prep_ctrl_d0 && r_sp_any_d;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire prep_sp_b1 = prep_ctrl_d1 && r_sp_any_e;

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire ce_q0_a0 = run_q0_a || prep_ctrl_a;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire ce_q0_a1 = run_q0_a1 || prep_ctrl_qa1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire ce_q0_b0 = run_q0_b || prep_ctrl_c;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire ce_q0_b1 = run_q0_b1 || prep_ctrl_qb1;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire ce_q1_a0 = run_q1_a || prep_ctrl_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire ce_q1_a1 = run_q1_a1 || prep_ctrl_qa2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire ce_q1_b0 = run_q1_b || prep_ctrl_c;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	wire ce_q1_b1 = run_q1_b1 || prep_ctrl_qb2;
	(* keep = "true" *) wire ce_q0_a = ce_q0_a0;
	(* keep = "true" *) wire ce_q1_a = ce_q1_a0;
	(* keep = "true" *) wire ce_r0   = run_r0 || prep_ctrl_a;
	(* keep = "true" *) wire ce_r1   = run_r1 || prep_ctrl_b;

	wire [31:0] sp_or_val = {!r_sp_nan && sgn, {8{r_sp_exp_ff}}, r_sp_nan, 22'd0};

`ifdef SYNTH_KINTEX7
	(* extract_reset = "no" *) reg [25:0] rem;
	wire [25:0] rem_d_lo, rem_d_hi;
	wire rd_bo_lo, rd_bo_hi;
	am_sub #(.W(26)) u_rem_d_lo (.a(rem), .b({2'b00, d_lo}), .bi(1'b0), .d(rem_d_lo), .bo(rd_bo_lo));
	am_sub #(.W(26)) u_rem_d_hi (.a(rem), .b({2'b00, d_hi}), .bi(1'b0), .d(rem_d_hi), .bo(rd_bo_hi));

	wire [24:0] rem_next_shift;
	assign rem_next_shift[12:0]  = rd_bo_lo ? rem[12:0]  : rem_d_lo[12:0];
	assign rem_next_shift[24:13] = rd_bo_hi ? rem[24:13] : rem_d_hi[24:13];

	wire [24:0] q_n = {q_reg[23:0], !rd_bo_hi};
	wire round_up_w = q_reg[0] && (q_reg[1] || (rem[25:1] != 25'd0));

	(* keep = "true" *) wire use_e1 = r_round_up_b && r_m0_inc[24];
	wire [7:0] s2_e = use_e1 ? r_ef_1 : r_ef_0;
	(* keep = "true" *) wire mz_s2_a0 = (r_round_up_a && r_m0_inc[24]) ? r_mz_1_a0 : r_mz_0_a0;
	(* keep = "true" *) wire mz_s2_a1 = (r_round_up_a && r_m0_inc[24]) ? r_mz_1_a1 : r_mz_0_a1;
	(* keep = "true" *) wire mz_s2_b = use_e1 ? r_mz_1_b : r_mz_0_b;
	wire [22:0] s2_m;
	assign s2_m[7:0]   = mz_s2_a0 ? 8'd0 : (r_round_up_a ? r_m0_inc[7:0]   : q_reg[8:1]);
	assign s2_m[15:8]  = mz_s2_a1 ? 8'd0 : (r_round_up_a ? r_m0_inc[15:8]  : q_reg[16:9]);
	assign s2_m[22:16] = mz_s2_b  ? 7'd0 : (r_round_up_b ? r_m0_inc[22:16] : q_reg[23:17]);
	wire [31:0] s2_or_val = {sgn, s2_e, s2_m};

	wire unused_m = &{1'b0, rem_d_lo[25:13], rem_d_hi[12:0], e_p1_w[9:8],
		prep_ctrl_d0, prep_ctrl_d1, prep_ctrl_e, prep_ctrl_f0, prep_ctrl_f1, prep_ctrl_g,
		prep_ctrl_r0, prep_ctrl_r1, prep_ctrl_fsm, prep_ctrl_fsm2, prep_ctrl_h, prep_ctrl_q, prep_ctrl_p, prep_ctrl_p1, prep_ctrl_e1, prep_ctrl_qa1, prep_ctrl_qa2, prep_ctrl_qb1, prep_ctrl_qb2,
		run_ctrl_c0, run_ctrl_c1, run_ctrl_c2, run_ctrl_d, run_ctrl_rnd, run_ctrl_rnd_b, r_last_0, r_last_1, r_last_2, r_last_rnd, r_last_rnd_b,
		run_q0_a1, run_q0_b1, run_q0_t0, run_q0_t1, run_q0_t2, run_q0_t3, run_q1_a1, run_q1_b1,
		run_r0_s0, run_r0_s1, run_r0_c0, run_r0_c1, run_r1_s0, run_r1_s1, run_r1_c0, run_r1_c1,
		round_s1_neg, round_s1_neg_b, round_s1_c1, round_s1_d0, round_s1_d1, round_s1_d2, round_s1_d3, round_s1_d4, round_s1_e, round_s1_f, round_s1_g, round_s2_c, round_s2_c0, round_s2_c1, round_s2_d, round_s2_e, round_s2_f, round_s2_g, round_s2_h, start_ok_c0, start_ok_c1, start_ok_c2a, start_ok_c2b, start_ok_c_ir, start_ok_d, prep_ctrl_fsm_b, prep_ctrl_fsm2_b,
		r_sp_any_a, r_sp_any_b, r_sp_any_c0, r_sp_any_c1, r_sp_any_d, r_sp_any_e, r_sp_any_e1,
		r_mz_0_nz0, r_mz_0_nz1, r_mz_0_nzb, r_mz_0_z0, r_mz_0_z1, r_mz_0_zb, r_idle_rep,
		ma_mb_unused, eab_bo_unused, en_co_unused, cm_bo_unused, m0_co_unused, ep1_co_unused};
`elsif SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *) reg [25:0] rem;
	wire [25:0] rem_d_lo, rem_d_hi;
	wire rd_bo_lo, rd_bo_hi;
	am_sub #(.W(26)) u_rem_d_lo (.a(rem), .b({2'b00, d_lo}), .bi(1'b0), .d(rem_d_lo), .bo(rd_bo_lo));
	am_sub #(.W(26)) u_rem_d_hi (.a(rem), .b({2'b00, d_hi}), .bi(1'b0), .d(rem_d_hi), .bo(rd_bo_hi));

	wire [24:0] rem_next_shift;
	assign rem_next_shift[12:0]  = rd_bo_lo ? rem[12:0]  : rem_d_lo[12:0];
	assign rem_next_shift[24:13] = rd_bo_hi ? rem[24:13] : rem_d_hi[24:13];

	wire [24:0] q_n = {q_reg[23:0], !rd_bo_hi};
	wire round_up_w = q_reg[0] && (q_reg[1] || (rem[25:1] != 25'd0));

	(* keep = "true" *) wire use_e1 = r_round_up_b && r_m0_inc[24];
	wire [7:0] s2_e = use_e1 ? r_ef_1 : r_ef_0;
	(* keep = "true" *) wire mz_s2_a0 = (r_round_up_a && r_m0_inc[24]) ? r_mz_1_a0 : r_mz_0_a0;
	(* keep = "true" *) wire mz_s2_a1 = (r_round_up_a && r_m0_inc[24]) ? r_mz_1_a1 : r_mz_0_a1;
	(* keep = "true" *) wire mz_s2_b = use_e1 ? r_mz_1_b : r_mz_0_b;
	wire [22:0] s2_m;
	assign s2_m[7:0]   = mz_s2_a0 ? 8'd0 : (r_round_up_a ? r_m0_inc[7:0]   : q_reg[8:1]);
	assign s2_m[15:8]  = mz_s2_a1 ? 8'd0 : (r_round_up_a ? r_m0_inc[15:8]  : q_reg[16:9]);
	assign s2_m[22:16] = mz_s2_b  ? 7'd0 : (r_round_up_b ? r_m0_inc[22:16] : q_reg[23:17]);
	wire [31:0] s2_or_val = {sgn, s2_e, s2_m};

	wire unused_m = &{1'b0, rem_d_lo[25:13], rem_d_hi[12:0], e_p1_w[9:8],
		prep_ctrl_d0, prep_ctrl_d1, prep_ctrl_e, prep_ctrl_f0, prep_ctrl_f1, prep_ctrl_g,
		prep_ctrl_r0, prep_ctrl_r1, prep_ctrl_fsm, prep_ctrl_fsm2, prep_ctrl_h, prep_ctrl_q, prep_ctrl_p, prep_ctrl_p1, prep_ctrl_e1, prep_ctrl_qa1, prep_ctrl_qa2, prep_ctrl_qb1, prep_ctrl_qb2,
		run_ctrl_c0, run_ctrl_c1, run_ctrl_c2, run_ctrl_d, run_ctrl_rnd, run_ctrl_rnd_b, r_last_0, r_last_1, r_last_2, r_last_rnd, r_last_rnd_b,
		run_q0_a1, run_q0_b1, run_q0_t0, run_q0_t1, run_q0_t2, run_q0_t3, run_q1_a1, run_q1_b1,
		run_r0_s0, run_r0_s1, run_r0_c0, run_r0_c1, run_r1_s0, run_r1_s1, run_r1_c0, run_r1_c1,
		round_s1_neg, round_s1_neg_b, round_s1_c1, round_s1_d0, round_s1_d1, round_s1_d2, round_s1_d3, round_s1_d4, round_s1_e, round_s1_f, round_s1_g, round_s2_c, round_s2_c0, round_s2_c1, round_s2_d, round_s2_e, round_s2_f, round_s2_g, round_s2_h, start_ok_c0, start_ok_c1, start_ok_c2a, start_ok_c2b, start_ok_c_ir, start_ok_d, prep_ctrl_fsm_b, prep_ctrl_fsm2_b,
		r_sp_any_a, r_sp_any_b, r_sp_any_c0, r_sp_any_c1, r_sp_any_d, r_sp_any_e, r_sp_any_e1,
		r_mz_0_nz0, r_mz_0_nz1, r_mz_0_nzb, r_mz_0_z0, r_mz_0_z1, r_mz_0_zb, r_idle_rep,
		ma_mb_unused, eab_bo_unused, en_co_unused, cm_bo_unused, m0_co_unused, ep1_co_unused};
`else
	/* ASIC 15 FO4: SRT Radix-2 Carry-Save Divider (<= 11 cmos3/stage, same 28-cycle latency) */
	(* extract_reset = "no" *) reg [26:0] rem_s, rem_c;
	(* extract_reset = "no" *) reg [24:0] qm_reg;
	(* keep = "true", dont_touch = "true" *) reg [1:0] q_tail_a, q_tail_b, q_tail_c, q_tail_za, q_tail_zb, q_tail_zc, q_tail_p0, q_tail_p1, q_tail_p2, q_tail_p1_b, q_tail_p2_b;
	(* keep = "true", dont_touch = "true" *) reg [1:0] qm_tail_a, qm_tail_b, qm_tail_c, qm_tail_za, qm_tail_zb, qm_tail_zc, qm_tail_p0, qm_tail_p1, qm_tail_p2, qm_tail_p1_b, qm_tail_p2_b;
	(* keep = "true", dont_touch = "true" *) wire ce_qt_0 = run_q0_t0 || prep_ctrl_q;
	(* keep = "true", dont_touch = "true" *) wire ce_qt_1 = run_q0_t1 || prep_ctrl_q;
	(* keep = "true", dont_touch = "true" *) wire ce_qmt_0 = run_q0_t2 || prep_ctrl_p;
	(* keep = "true", dont_touch = "true" *) wire ce_qmt_1 = run_q0_t3 || prep_ctrl_p1;
	(* keep = "true", dont_touch = "true" *) reg r_rem_neg, r_rem_neg_e, r_rem_neg_e1, r_rem_neg_h, r_rem_neg_l0, r_rem_neg_l1, r_rem_neg_l1_b;
	(* keep = "true", dont_touch = "true" *) reg r_rem_neg_p2, r_rem_neg_p2_b, r_rem_neg_z;
	reg r_rem_zero, r_rem_neg_d;

	/* Fast 5-bit CLA sum + zero/-1/-2 decode for q-digit selection (<= 8 cmos3) */
	function [2:0] qd3_fn;
		input [4:0] vs_a;
		input [4:0] vs_b;
		input en;
		reg [3:0] g, o;
		reg [4:0] p, c, sum;
		reg g10, o21, g32, o32, q_pos, q_neg;
		begin
			g = vs_a[3:0] & vs_b[3:0];
			o = vs_a[3:0] | vs_b[3:0];
			p = vs_a ^ vs_b;
			g10 = g[1] | (o[1] & g[0]);
			o21 = o[2] & o[1];
			g32 = g[3] | (o[3] & g[2]);
			o32 = o[3] & o[2];
			c[0] = 1'b0;
			c[1] = g[0];
			c[2] = g10;
			c[3] = g[2] | (o[2] & g10);
			c[4] = g32 | (o32 & g10);
			sum  = p ^ c;
			q_pos = en && (!sum[4]) && (|sum[3:0]);
			q_neg = en && sum[4] && !(&sum[3:1]);
			qd3_fn = {q_pos, q_neg, !(q_pos || q_neg)};
		end
	endfunction

	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [59:0] rem_s_top;
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [59:0] rem_c_top;
	wire [2:0] qd_0  = qd3_fn(rem_s_top[4:0],   rem_c_top[4:0],   1'b1);
	wire [2:0] qd_1  = qd3_fn(rem_s_top[9:5],   rem_c_top[9:5],   run_r0_s0);
	wire [2:0] qd_2  = qd3_fn(rem_s_top[14:10], rem_c_top[14:10], run_r0_s1);
	wire [2:0] qd_3  = qd3_fn(rem_s_top[19:15], rem_c_top[19:15], run_r1_s0);
	wire [2:0] qd_4  = qd3_fn(rem_s_top[24:20], rem_c_top[24:20], run_r1_s1);
	wire [2:0] qd_5  = qd3_fn(rem_s_top[29:25], rem_c_top[29:25], 1'b1);
	wire [2:0] qd_6  = qd3_fn(rem_s_top[34:30], rem_c_top[34:30], 1'b1);
	wire [2:0] qd_7  = qd3_fn(rem_s_top[39:35], rem_c_top[39:35], 1'b1);
	wire [2:0] qd_k1 = qd3_fn(rem_s_top[44:40], rem_c_top[44:40], 1'b1);
	wire [2:0] qd_k2 = qd3_fn(rem_s_top[49:45], rem_c_top[49:45], 1'b1);
	wire [2:0] qd_k3 = qd3_fn(rem_s_top[54:50], rem_c_top[54:50], 1'b1);
	wire [2:0] qd_k4 = qd3_fn(rem_s_top[59:55], rem_c_top[59:55], 1'b1);

	wire q_plus1  = qd_0[2];
	wire q_minus1 = qd_0[1];
	wire q_zero   = qd_0[0];
	wire v_top_co_un = 1'b0;

	/* Speculative 3:2 CSAs + pre-muxed idle/run in parallel with q-digit selection (<= 11 cmos3 total) */
	wire [26:0] d_ext = {3'b000, d_hi[23:12], d_lo[11:0]};
	wire [26:0] dn_ext = ~d_ext;
	wire [26:0] csa_p = rem_s ^ rem_c;
	wire [26:0] csa_g = rem_s & rem_c;

	wire [10:0] k_sel_sub_lo = {
		({6{qd_k2[2]}} & dn_ext[10:5]) | ({6{qd_k2[1]}} & d_ext[10:5]),
		({5{qd_k1[2]}} & dn_ext[4:0])  | ({5{qd_k1[1]}} & d_ext[4:0])
	};
	wire [12:0] csa_k_run_lo = {
		csa_g[10:5] | (csa_p[10:5] & k_sel_sub_lo[10:5]),
		csa_g[4:0]  | (csa_p[4:0]  & k_sel_sub_lo[4:0]),
		qd_k1[2],
		1'b0
	};
	wire [24:11] k_sel_sub_hi = {
		({7{qd_k4[2]}} & dn_ext[24:18]) | ({7{qd_k4[1]}} & d_ext[24:18]),
		({7{qd_k3[2]}} & dn_ext[17:11]) | ({7{qd_k3[1]}} & d_ext[17:11])
	};
	wire [26:13] csa_k_run_hi = {
		csa_g[24:11] | (csa_p[24:11] & k_sel_sub_hi[24:11])
	};

	(* keep = "true" *) wire [12:0] rem_s_idle_lo = {
		prep_ctrl_d1 ? rem_init_lo[12:7] : rem_s[12:7],
		prep_ctrl_d0 ? rem_init_lo[6:0]  : rem_s[6:0]
	};
	(* keep = "true" *) wire [12:0] rem_c_idle_lo = prep_ctrl_e ? 13'd0 : rem_c[12:0];
	(* keep = "true" *) wire [26:13] rem_s_idle_hi = {
		prep_ctrl_f1 ? {2'b00, rem_init_hi[24:20]} : rem_s[26:20],
		prep_ctrl_f0 ? rem_init_hi[19:13]          : rem_s[19:13]
	};
	(* keep = "true" *) wire [26:13] rem_c_idle_hi = prep_ctrl_g ? 14'd0 : rem_c[26:13];

	wire [6:0]  s_sub_lo0 = run_r0_s0 ? {csa_p[5:0] ^ dn_ext[5:0], 1'b0}   : rem_s_idle_lo[6:0];
	wire [6:0]  s_add_lo0 = run_r0_s0 ? {csa_p[5:0] ^ d_ext[5:0],  1'b0}   : rem_s_idle_lo[6:0];
	wire [6:0]  s_zer_lo0 = run_r0_s0 ? {csa_p[5:0],               1'b0}   : rem_s_idle_lo[6:0];
	wire [12:7] s_sub_lo1 = run_r0_s1 ? (csa_p[11:6] ^ dn_ext[11:6])       : rem_s_idle_lo[12:7];
	wire [12:7] s_add_lo1 = run_r0_s1 ? (csa_p[11:6] ^ d_ext[11:6])        : rem_s_idle_lo[12:7];
	wire [12:7] s_zer_lo1 = run_r0_s1 ?  csa_p[11:6]                       : rem_s_idle_lo[12:7];
	wire [19:13] s_sub_hi0 = run_r1_s0 ? (csa_p[18:12] ^ dn_ext[18:12])    : rem_s_idle_hi[19:13];
	wire [19:13] s_add_hi0 = run_r1_s0 ? (csa_p[18:12] ^ d_ext[18:12])     : rem_s_idle_hi[19:13];
	wire [19:13] s_zer_hi0 = run_r1_s0 ?  csa_p[18:12]                     : rem_s_idle_hi[19:13];
	wire [26:20] s_sub_hi1 = run_r1_s1 ? (csa_p[25:19] ^ dn_ext[25:19])    : rem_s_idle_hi[26:20];
	wire [26:20] s_add_hi1 = run_r1_s1 ? (csa_p[25:19] ^ d_ext[25:19])     : rem_s_idle_hi[26:20];
	wire [26:20] s_zer_hi1 = run_r1_s1 ?  csa_p[25:19]                     : rem_s_idle_hi[26:20];

	wire [12:0] next_rem_s_lo = {
		({6{qd_2[2]}} & s_sub_lo1) | ({6{qd_2[1]}} & s_add_lo1) | ({6{qd_2[0]}} & s_zer_lo1),
		({7{qd_1[2]}} & s_sub_lo0) | ({7{qd_1[1]}} & s_add_lo0) | ({7{qd_1[0]}} & s_zer_lo0)
	};
	wire [12:0] next_rem_c_lo = {run_r0_c1 ? csa_k_run_lo[12:7] : rem_c_idle_lo[12:7], run_r0_c0 ? csa_k_run_lo[6:0] : rem_c_idle_lo[6:0]};
	wire [26:13] next_rem_s_hi = {
		({7{qd_4[2]}} & s_sub_hi1) | ({7{qd_4[1]}} & s_add_hi1) | ({7{qd_4[0]}} & s_zer_hi1),
		({7{qd_3[2]}} & s_sub_hi0) | ({7{qd_3[1]}} & s_add_hi0) | ({7{qd_3[0]}} & s_zer_hi0)
	};
	wire [26:13] next_rem_c_hi = {run_r1_c1 ? csa_k_run_hi[26:20] : rem_c_idle_hi[26:20], run_r1_c0 ? csa_k_run_hi[19:13] : rem_c_idle_hi[19:13]};
	wire [26:0] csa_s = {25'd0, ce_r0, ce_r1};
	wire [26:0] csa_k = 27'd0;

	/* On-the-fly quotient conversion (4 slices <= 7 bits each) */
	wire [24:0] q_n = {
		qd_7[1] ? qm_reg[23:18] : q_reg[23:18],
		qd_6[1] ? qm_reg[17:12] : q_reg[17:12],
		qd_5[1] ? qm_reg[11:6]  : q_reg[11:6],
		qd_0[1] ? {qm_reg[5:0], 1'b1} : {q_reg[5:0], q_plus1}
	};
	wire [24:0] qm_n = {
		qd_7[2] ? q_reg[23:18] : qm_reg[23:18],
		qd_6[2] ? q_reg[17:12] : qm_reg[17:12],
		qd_5[2] ? q_reg[11:6]  : qm_reg[11:6],
		qd_0[2] ? {q_reg[5:0],  1'b0} : {qm_reg[5:0], q_zero}
	};

	/* round_s1 final remainder sign via pure-LUT 2->4->8/12/13 parallel CLA (<= 7 cmos3) */
	wire [24:0] fs_g = rem_s[25:1] & rem_c[25:1];
	wire [24:0] fs_p = rem_s[25:1] | rem_c[25:1];
	wire [11:0] fs_g2, fs_p2;
	genvar gfs;
	generate
	for (gfs = 0; gfs < 12; gfs = gfs + 1) begin : g_fsg2
		assign fs_p2[gfs] = fs_p[2*gfs+1] & fs_p[2*gfs];
		assign fs_g2[gfs] = fs_g[2*gfs+1] | (fs_p[2*gfs+1] & fs_g[2*gfs]);
	end
	endgenerate
	wire [5:0] fs_g4, fs_p4;
	generate
	for (gfs = 0; gfs < 6; gfs = gfs + 1) begin : g_fsg4
		assign fs_p4[gfs] = fs_p2[2*gfs+1] & fs_p2[2*gfs];
		assign fs_g4[gfs] = fs_g2[2*gfs+1] | (fs_p2[2*gfs+1] & fs_g2[2*gfs]);
	end
	endgenerate
	wire fs_g12_lo = fs_g4[2] | (fs_p4[2] & fs_g4[1]) | (fs_p4[2] & fs_p4[1] & fs_g4[0]);
	wire fs_p12_lo = fs_p4[2] & fs_p4[1] & fs_p4[0];
	wire fs_g13_hi = fs_g[24] | (fs_p[24] & fs_g4[5]) | (fs_p[24] & fs_p4[5] & fs_g4[4]) | (fs_p[24] & fs_p4[5] & fs_p4[4] & fs_g4[3]);
	wire fs_p13_hi = fs_p[24] & fs_p4[5] & fs_p4[4] & fs_p4[3];
	wire fs_c25 = fs_g13_hi | (fs_p13_hi & fs_g12_lo);
	wire rem_neg_w = rem_s[26] ^ rem_c[26] ^ fs_c25;
	wire [25:0] fin_sum_w = {rem_neg_w, 25'd0};
	wire fin_sum_co_un = fs_p12_lo;

	wire [25:0] rz_eq_bit;
	assign rz_eq_bit[0] = !(rem_s[1] ^ rem_c[1]);
	genvar grz;
	generate
	for (grz = 1; grz < 26; grz = grz + 1) begin : g_rz
		assign rz_eq_bit[grz] = ((rem_s[grz + 1] ^ rem_c[grz + 1]) == (rem_s[grz] | rem_c[grz]));
	end
	endgenerate
	wire [6:0] rz_blk_w = {
		&rz_eq_bit[25:24],
		(&rz_eq_bit[23:22]) & (&rz_eq_bit[21:20]),
		(&rz_eq_bit[19:18]) & (&rz_eq_bit[17:16]),
		(&rz_eq_bit[15:14]) & (&rz_eq_bit[13:12]),
		(&rz_eq_bit[11:10]) & (&rz_eq_bit[9:8]),
		(&rz_eq_bit[7:6])   & (&rz_eq_bit[5:4]),
		(&rz_eq_bit[3:2])   & (&rz_eq_bit[1:0])
	};
	reg [6:0] r_rz_blk;
	wire rem_zero_w = 1'b0;

	(* equivalent_register_removal = "no", preserve = "true" *) reg [11:0] d_lo_rnd, d_hi_rnd;
	wire [25:0] d_s1 = {2'b00, d_hi_rnd, d_lo_rnd};
	wire [25:0] rnd_u_lo = rem_s[26:1] ^ rem_c[26:1];
	wire [25:0] rnd_u    = rnd_u_lo ^ d_s1;
	wire [25:0] rnd_v    = {((rem_s[25:1] & rem_c[25:1]) | (rem_s[25:1] & d_s1[24:0]) | (rem_c[25:1] & d_s1[24:0])), 1'b0};
	wire [25:0] rnd_eq_bit;
	assign rnd_eq_bit[0] = !(rnd_u[0] ^ rnd_v[0]);
	generate
	for (grz = 1; grz < 26; grz = grz + 1) begin : g_rnd
		wire pa = rem_s[grz];
		wire pb = rem_c[grz];
		wire pc = d_s1[grz - 1];
		wire rhs_v0 = !((pa & pb & pc) | (~pa & ~pb & ~pc));
		wire rhs_v1 = !((pa & pb) | ((pa | pb) & pc));
		wire rhs_w  = rnd_v[grz - 1] ? rhs_v1 : rhs_v0;
		assign rnd_eq_bit[grz] = (rnd_u[grz] == rhs_w);
	end
	endgenerate
	wire rnd_eq_p0_w = &rnd_eq_bit[12:0];
	wire rnd_eq_p1_w = &rnd_eq_bit[25:13];
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_rnd_g0, r_rnd_g1;
	(* keep = "true", dont_touch = "true" *) reg [6:0] r_rz_blk_b, r_rz_blk_c, r_rz_blk_d, r_rz_blk_e;
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_m0_inc24_rep;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_rem_neg_prep;
	wire rem_neg_d_w = 1'b0;
	wire round_up_w = 1'b0;

	/* round_s2 packing: compute both !rem_neg_d == 1 (nz) and == 0 (zero) using pre-reduced AND FFs */
	wire rnd_eq_all_e  = r_rnd_g0[0] & r_rnd_g1[0];
	wire rnd_eq_all_h  = r_rnd_g0[1] & r_rnd_g1[1];
	wire rnd_eq_all_l1 = r_rnd_g0[2] & r_rnd_g1[2];
	wire rnd_eq_all_l0 = r_rnd_g0[3] & r_rnd_g1[3];
	wire rem_zero_s2_a = &r_rz_blk;
	wire rem_zero_s2_b = &r_rz_blk_b;
	wire rem_zero_s2_c = &r_rz_blk_c;
	wire rem_zero_s2_d = &r_rz_blk_d;
	wire rem_zero_s2_e = &r_rz_blk_e;

	wire q0_eff_a = r_rem_neg ? qm_tail_a[0] : q_tail_a[0];
	wire q1_eff_a = r_rem_neg ? qm_tail_a[1] : q_tail_a[1];
	wire q0_eff_b = r_rem_neg ? qm_tail_b[0] : q_tail_b[0];
	wire q1_eff_b = r_rem_neg ? qm_tail_b[1] : q_tail_b[1];
	wire q0_eff_c = r_rem_neg_l0 ? qm_tail_c[0] : q_tail_c[0];
	wire q1_eff_c = r_rem_neg_l0 ? qm_tail_c[1] : q_tail_c[1];
	wire q0_eff_za = r_rem_neg_z ? qm_tail_za[0] : q_tail_za[0];
	wire q1_eff_za = r_rem_neg_z ? qm_tail_za[1] : q_tail_za[1];
	wire q0_eff_zb = r_rem_neg_z ? qm_tail_zb[0] : q_tail_zb[0];
	wire q1_eff_zb = r_rem_neg_z ? qm_tail_zb[1] : q_tail_zb[1];
	wire q0_eff_zc = r_rem_neg_z ? qm_tail_zc[0] : q_tail_zc[0];
	wire q1_eff_zc = r_rem_neg_z ? qm_tail_zc[1] : q_tail_zc[1];
	wire q0_eff_p0 = r_rem_neg_h ? qm_tail_p0[0] : q_tail_p0[0];
	wire q1_eff_p0 = r_rem_neg_h ? qm_tail_p0[1] : q_tail_p0[1];
	wire q0_eff_p1 = r_rem_neg_l1 ? qm_tail_p1[0] : q_tail_p1[0];
	wire q1_eff_p1 = r_rem_neg_l1 ? qm_tail_p1[1] : q_tail_p1[1];
	wire q0_eff_p2 = r_rem_neg_p2 ? qm_tail_p2[0] : q_tail_p2[0];
	wire q1_eff_p2 = r_rem_neg_p2 ? qm_tail_p2[1] : q_tail_p2[1];
	wire q0_eff_p1_b = r_rem_neg_l1_b ? qm_tail_p1_b[0] : q_tail_p1_b[0];
	wire q1_eff_p1_b = r_rem_neg_l1_b ? qm_tail_p1_b[1] : q_tail_p1_b[1];
	wire q0_eff_p2_b = r_rem_neg_p2_b ? qm_tail_p2_b[0] : q_tail_p2_b[0];
	wire q1_eff_p2_b = r_rem_neg_p2_b ? qm_tail_p2_b[1] : q_tail_p2_b[1];
	wire r_up_pos_a = q0_eff_p0 && (q1_eff_p0 || !rem_zero_s2_a);
	wire r_up_pos_b = q0_eff_p1 && (q1_eff_p1 || !rem_zero_s2_b);
	wire r_up_pos_c = q0_eff_p2 && (q1_eff_p2 || !rem_zero_s2_c);
	wire r_up_pos_b_lo = q0_eff_p1_b && (q1_eff_p1_b || !rem_zero_s2_d);
	wire r_up_pos_c_lo = q0_eff_p2_b && (q1_eff_p2_b || !rem_zero_s2_e);
	wire r_up_neg_nz_a = q0_eff_a;
	wire r_up_neg_z_a  = q0_eff_za && q1_eff_za;
	wire r_up_neg_nz_b = q0_eff_b;
	wire r_up_neg_z_b  = q0_eff_zb && q1_eff_zb;
	wire r_up_neg_nz_c = q0_eff_c;
	wire r_up_neg_z_c  = q0_eff_zc && q1_eff_zc;
	wire s2_e1_0 = !r_rem_neg_prep[0] && r_up_pos_a && r_m0_inc24_rep[0];
	wire s2_e1_1 = !r_rem_neg_prep[0] && r_up_pos_a && r_m0_inc24_rep[1];
	wire s2_e1_2 = !r_rem_neg_prep[1] && r_up_pos_b && r_m0_inc24_rep[2];
	wire s2_e1_3 = !r_rem_neg_prep[1] && r_up_pos_c && r_m0_inc24_rep[3];
	wire [30:0] s2_pos_val = {
		s2_e1_0 ? r_ef_1 : r_ef_0,
		s2_e1_1 ? (r_mz_1_b  ? 7'd0 : (r_up_pos_a    ? r_m0_inc[22:16] : q_reg[23:17]))
		        : (r_mz_0_b  ? 7'd0 : (r_up_pos_a    ? r_m0_inc[22:16] : q_reg[23:17])),
		s2_e1_2 ? (r_mz_1_a1 ? 8'd0 : {r_up_pos_b ? r_m0_inc[15:12] : q_reg[16:13], r_up_pos_b_lo ? r_m0_inc[11:8] : q_reg[12:9]})
		        : (r_mz_0_a1 ? 8'd0 : {r_up_pos_b ? r_m0_inc[15:12] : q_reg[16:13], r_up_pos_b_lo ? r_m0_inc[11:8] : q_reg[12:9]}),
		s2_e1_3 ? (r_mz_1_a0 ? 8'd0 : {r_up_pos_c ? r_m0_inc[7:4]   : q_reg[8:5],   r_up_pos_c_lo ? r_m0_inc[3:0]  : q_reg[4:1]})
		        : (r_mz_0_a0 ? 8'd0 : {r_up_pos_c ? r_m0_inc[7:4]   : q_reg[8:5],   r_up_pos_c_lo ? r_m0_inc[3:0]  : q_reg[4:1]})
	};
	wire [22:0] mant_neg_nz = {
		r_up_neg_nz_a ? q_reg[23:17] : qm_reg[23:17],
		r_up_neg_nz_b ? q_reg[16:9]  : qm_reg[16:9],
		r_up_neg_nz_c ? q_reg[8:1]   : qm_reg[8:1]
	};
	wire [22:0] mant_neg_z = {
		r_up_neg_z_a ? q_reg[23:17] : qm_reg[23:17],
		r_up_neg_z_b ? q_reg[16:9]  : qm_reg[16:9],
		r_up_neg_z_c ? q_reg[8:1]   : qm_reg[8:1]
	};
	wire [30:0] s2_neg_nz = {r_ef_0, r_mz_0_nzb ? 7'd0 : mant_neg_nz[22:16], r_mz_0_nz1 ? 8'd0 : mant_neg_nz[15:8], r_mz_0_nz0 ? 8'd0 : mant_neg_nz[7:0]};
	wire [30:0] s2_neg_z  = {r_ef_0, r_mz_0_zb  ? 7'd0 : mant_neg_z[22:16],  r_mz_0_z1  ? 8'd0 : mant_neg_z[15:8],  r_mz_0_z0  ? 8'd0 : mant_neg_z[7:0]};
	wire [31:0] s2_or_val;
	assign s2_or_val[31]    = sgn;
	assign s2_or_val[30:27] = !r_rem_neg_e  ? s2_pos_val[30:27] : (rnd_eq_all_e  ? s2_neg_z[30:27] : s2_neg_nz[30:27]);
	assign s2_or_val[26:23] = !r_rem_neg_e1 ? s2_pos_val[26:23] : (rnd_eq_all_e  ? s2_neg_z[26:23] : s2_neg_nz[26:23]);
	assign s2_or_val[22:16] = !r_rem_neg_h  ? s2_pos_val[22:16] : (rnd_eq_all_h  ? s2_neg_z[22:16] : s2_neg_nz[22:16]);
	assign s2_or_val[15:8]  = !r_rem_neg_l1 ? s2_pos_val[15:8]  : (rnd_eq_all_l1 ? s2_neg_z[15:8]  : s2_neg_nz[15:8]);
	assign s2_or_val[7:0]   = !r_rem_neg_l0 ? s2_pos_val[7:0]   : (rnd_eq_all_l0 ? s2_neg_z[7:0]   : s2_neg_nz[7:0]);

	wire unused_m = &{1'b0, v_top_co_un, fin_sum_co_un, fin_sum_w[24:0], csa_s[26], csa_k[26],
		r_round_up_a, r_round_up_b, e_p1_w[9:8], ma_mb_unused, eab_bo_unused, en_co_unused,
		cm_bo_unused, m0_co_unused, ep1_co_unused, r_rem_zero, r_rem_neg_d};
`endif

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			o_done <= 1'b0;
			o_done_v <= 12'd0;
			prep_ctrl_a <= 1'b0;
			prep_ctrl_b <= 1'b0;
			prep_ctrl_c <= 1'b0;
			prep_ctrl_d0 <= 1'b0;
			prep_ctrl_d1 <= 1'b0;
			prep_ctrl_e <= 1'b0;
			prep_ctrl_e1 <= 1'b0;
			prep_ctrl_f0 <= 1'b0;
			prep_ctrl_f1 <= 1'b0;
			prep_ctrl_g <= 1'b0;
			prep_ctrl_r0 <= 1'b0;
			prep_ctrl_r1 <= 1'b0;
			prep_ctrl_fsm <= 1'b0;
			prep_ctrl_fsm_b <= 1'b0;
			prep_ctrl_fsm2 <= 1'b0;
			prep_ctrl_fsm2_b <= 1'b0;
			prep_ctrl_h <= 1'b0;
			prep_ctrl_q <= 1'b0;
			prep_ctrl_p <= 1'b0;
			prep_ctrl_p1 <= 1'b0;
			prep_ctrl_p2 <= 1'b0;
			prep_ctrl_qa1 <= 1'b0;
			prep_ctrl_qa2 <= 1'b0;
			prep_ctrl_qb1 <= 1'b0;
			prep_ctrl_qb2 <= 1'b0;
			run_ctrl_a <= 1'b0;
			run_ctrl_b <= 1'b0;
			run_ctrl_c <= 1'b0;
			run_ctrl_c0 <= 1'b0;
			run_ctrl_c1 <= 1'b0;
			run_ctrl_c2 <= 1'b0;
			run_ctrl_d <= 1'b0;
			run_ctrl_rnd <= 1'b0;
			run_ctrl_rnd_b <= 1'b0;
			run_q0_a <= 1'b0;
			run_q0_a1 <= 1'b0;
			run_q0_b <= 1'b0;
			run_q0_b1 <= 1'b0;
			run_q0_t0 <= 1'b0;
			run_q0_t1 <= 1'b0;
			run_q0_t2 <= 1'b0;
			run_q0_t3 <= 1'b0;
			run_q1_a <= 1'b0;
			run_q1_a1 <= 1'b0;
			run_q1_b <= 1'b0;
			run_q1_b1 <= 1'b0;
			run_r0 <= 1'b0;
			run_r0_s0 <= 1'b0;
			run_r0_s1 <= 1'b0;
			run_r0_c0 <= 1'b0;
			run_r0_c1 <= 1'b0;
			run_r1 <= 1'b0;
			run_r1_s0 <= 1'b0;
			run_r1_s1 <= 1'b0;
			run_r1_c0 <= 1'b0;
			run_r1_c1 <= 1'b0;
			r_last <= 1'b0;
			r_last_0 <= 1'b0;
			r_last_1 <= 1'b0;
			r_last_2 <= 1'b0;
			r_last_rnd <= 1'b0;
			r_last_rnd_b <= 1'b0;
			round_s1_ctrl <= 1'b0;
			round_s1_neg <= 1'b0;
			round_s1_neg_b <= 1'b0;
			round_s1_a <= 1'b0;
			round_s1_b <= 1'b0;
			round_s1_c <= 1'b0;
			round_s1_c1 <= 1'b0;
			round_s1_d0 <= 1'b0;
			round_s1_d1 <= 1'b0;
			round_s1_d2 <= 1'b0;
			round_s1_d3 <= 1'b0;
			round_s1_d4 <= 1'b0;
			round_s1_e <= 1'b0;
			round_s1_f <= 1'b0;
			round_s1_g <= 1'b0;
			round_s2_ctrl <= 1'b0;
			round_s2_a <= 1'b0;
			round_s2_b <= 1'b0;
			round_s2_c <= 1'b0;
			round_s2_c0 <= 1'b0;
			round_s2_c1 <= 1'b0;
			round_s2_d <= 1'b0;
			round_s2_e <= 1'b0;
			round_s2_f <= 1'b0;
			round_s2_g <= 1'b0;
			round_s2_h <= 1'b0;
			r_idle_rep <= 18'h3FFFF;
		end else begin
			o_done <= (prep_ctrl_b && r_sp_any_a) || round_s2_ctrl;
			o_done_v[1:0] <= {2{(prep_ctrl_c && r_sp_any_b) || round_s2_a}};
			o_done_v[3:2] <= {2{(prep_ctrl_d0 && r_sp_any_c0) || round_s2_b}};
			o_done_v[5:4] <= {2{(prep_ctrl_a && r_sp_any_a) || round_s2_ctrl}};
			o_done_v[7:6] <= {2{(prep_ctrl_d1 && r_sp_any_d) || round_s2_b}};
			o_done_v[9:8] <= {2{(prep_ctrl_e && r_sp_any_b) || round_s2_a}};
			o_done_v[11:10] <= {2{(prep_ctrl_d1 && r_sp_any_d) || round_s2_b}};

			if (start_ok_a) begin
				r_idle_rep[5:0] <= 6'd0;
			end else if ((prep_ctrl_a && r_sp_any_a) || round_s2_ctrl) begin
				r_idle_rep[5:0] <= 6'h3F;
			end
			if (start_ok_b) begin
				r_idle_rep[11:6] <= 6'd0;
			end else if ((prep_ctrl_h && r_sp_any_d) || round_s2_a) begin
				r_idle_rep[11:6] <= 6'h3F;
			end
			if (start_ok_c_ir) begin
				r_idle_rep[17:12] <= 6'd0;
			end else if ((prep_ctrl_d1 && r_sp_any_d) || round_s2_b) begin
				r_idle_rep[17:12] <= 6'h3F;
			end

			if (start_ok_b) begin
				prep_ctrl_a <= 1'b1;
				prep_ctrl_b <= 1'b1;
				prep_ctrl_c <= 1'b1;
			end else if (prep_ctrl_a) begin
				prep_ctrl_a <= 1'b0;
				prep_ctrl_b <= 1'b0;
				prep_ctrl_c <= 1'b0;
			end
			if (start_ok_c0) begin
				prep_ctrl_d0 <= 1'b1;
				prep_ctrl_d1 <= 1'b1;
				prep_ctrl_e <= 1'b1;
				prep_ctrl_e1 <= 1'b1;
				prep_ctrl_f0 <= 1'b1;
				prep_ctrl_fsm <= 1'b1;
			end else if (prep_ctrl_fsm) begin
				prep_ctrl_d0 <= 1'b0;
				prep_ctrl_d1 <= 1'b0;
				prep_ctrl_e <= 1'b0;
				prep_ctrl_e1 <= 1'b0;
				prep_ctrl_f0 <= 1'b0;
				prep_ctrl_fsm <= 1'b0;
			end
			if (start_ok_c1) begin
				prep_ctrl_f1 <= 1'b1;
				prep_ctrl_g <= 1'b1;
				prep_ctrl_r0 <= 1'b1;
				prep_ctrl_r1 <= 1'b1;
				prep_ctrl_fsm_b <= 1'b1;
			end else if (prep_ctrl_fsm_b) begin
				prep_ctrl_f1 <= 1'b0;
				prep_ctrl_g <= 1'b0;
				prep_ctrl_r0 <= 1'b0;
				prep_ctrl_r1 <= 1'b0;
				prep_ctrl_fsm_b <= 1'b0;
			end
			if (start_ok_c2a) begin
				prep_ctrl_fsm2 <= 1'b1;
				prep_ctrl_h <= 1'b1;
				prep_ctrl_q <= 1'b1;
				prep_ctrl_p <= 1'b1;
				prep_ctrl_p1 <= 1'b1;
				prep_ctrl_p2 <= 1'b1;
			end else if (prep_ctrl_fsm2) begin
				prep_ctrl_fsm2 <= 1'b0;
				prep_ctrl_h <= 1'b0;
				prep_ctrl_q <= 1'b0;
				prep_ctrl_p <= 1'b0;
				prep_ctrl_p1 <= 1'b0;
				prep_ctrl_p2 <= 1'b0;
			end
			if (start_ok_c2b) begin
				prep_ctrl_fsm2_b <= 1'b1;
				prep_ctrl_qa1 <= 1'b1;
				prep_ctrl_qa2 <= 1'b1;
				prep_ctrl_qb1 <= 1'b1;
				prep_ctrl_qb2 <= 1'b1;
			end else if (prep_ctrl_fsm2_b) begin
				prep_ctrl_fsm2_b <= 1'b0;
				prep_ctrl_qa1 <= 1'b0;
				prep_ctrl_qa2 <= 1'b0;
				prep_ctrl_qb1 <= 1'b0;
				prep_ctrl_qb2 <= 1'b0;
			end

			if (prep_ctrl_p && !r_sp_any_e) begin
				run_ctrl_a <= 1'b1;
				run_ctrl_b <= 1'b1;
				run_ctrl_c <= 1'b1;
				run_ctrl_c0 <= 1'b1;
			end else if (run_ctrl_c0 && r_last_0) begin
				run_ctrl_a <= 1'b0;
				run_ctrl_b <= 1'b0;
				run_ctrl_c <= 1'b0;
				run_ctrl_c0 <= 1'b0;
			end
			if (prep_ctrl_p2 && !r_sp_any_e2) begin
				run_ctrl_c1 <= 1'b1;
				run_ctrl_c2 <= 1'b1;
				run_ctrl_d <= 1'b1;
				run_ctrl_rnd <= 1'b1;
				run_ctrl_rnd_b <= 1'b1;
			end else if (run_ctrl_c0 && r_last_0) begin
				run_ctrl_c1 <= 1'b0;
				run_ctrl_c2 <= 1'b0;
				run_ctrl_d <= 1'b0;
				run_ctrl_rnd <= 1'b0;
				run_ctrl_rnd_b <= 1'b0;
			end

			if (prep_ctrl_q && !r_sp_any_e1) begin
				run_q0_a <= 1'b1;
				run_q0_a1 <= 1'b1;
				run_q0_b <= 1'b1;
				run_q0_b1 <= 1'b1;
				run_q0_t0 <= 1'b1;
				run_q0_t1 <= 1'b1;
			end else if (run_ctrl_c1 && r_last_1) begin
				run_q0_a <= 1'b0;
				run_q0_a1 <= 1'b0;
				run_q0_b <= 1'b0;
				run_q0_b1 <= 1'b0;
				run_q0_t0 <= 1'b0;
				run_q0_t1 <= 1'b0;
			end
			if (prep_ctrl_b && !r_sp_any_b) begin
				run_q0_t2 <= 1'b1;
				run_q0_t3 <= 1'b1;
				run_q1_a <= 1'b1;
				run_q1_a1 <= 1'b1;
				run_q1_b <= 1'b1;
				run_q1_b1 <= 1'b1;
			end else if (run_ctrl_c1 && r_last_1) begin
				run_q0_t2 <= 1'b0;
				run_q0_t3 <= 1'b0;
				run_q1_a <= 1'b0;
				run_q1_a1 <= 1'b0;
				run_q1_b <= 1'b0;
				run_q1_b1 <= 1'b0;
			end

			if (prep_ctrl_r0 && !r_sp_any_c0) begin
				run_r0 <= 1'b1;
				run_r0_s0 <= 1'b1;
				run_r0_s1 <= 1'b1;
				run_r0_c0 <= 1'b1;
				run_r0_c1 <= 1'b1;
			end else if (run_ctrl_c1 && r_last_1) begin
				run_r0 <= 1'b0;
				run_r0_s0 <= 1'b0;
				run_r0_s1 <= 1'b0;
				run_r0_c0 <= 1'b0;
				run_r0_c1 <= 1'b0;
			end

			if (prep_ctrl_r1 && !r_sp_any_c1) begin
				run_r1 <= 1'b1;
				run_r1_s0 <= 1'b1;
				run_r1_s1 <= 1'b1;
				run_r1_c0 <= 1'b1;
				run_r1_c1 <= 1'b1;
			end else if (run_ctrl_c2 && r_last_2) begin
				run_r1 <= 1'b0;
				run_r1_s0 <= 1'b0;
				run_r1_s1 <= 1'b0;
				run_r1_c0 <= 1'b0;
				run_r1_c1 <= 1'b0;
			end

			if (prep_ctrl_p1) begin
				r_last <= 1'b0;
				r_last_0 <= 1'b0;
				r_last_1 <= 1'b0;
				r_last_2 <= 1'b0;
				r_last_rnd <= 1'b0;
				r_last_rnd_b <= 1'b0;
			end else if (run_ctrl_d) begin
				r_last <= (cnt == 5'd1);
				r_last_0 <= (cnt == 5'd1);
				r_last_1 <= (cnt == 5'd1);
				r_last_2 <= (cnt == 5'd1);
				r_last_rnd <= (cnt == 5'd1);
				r_last_rnd_b <= (cnt == 5'd1);
			end

			if (run_ctrl_rnd && r_last_rnd) begin
				round_s1_ctrl <= 1'b1;
				round_s1_neg <= 1'b1;
				round_s1_neg_b <= 1'b1;
				round_s1_a <= 1'b1;
				round_s1_b <= 1'b1;
				round_s1_c <= 1'b1;
				round_s1_c1 <= 1'b1;
			end else if (round_s1_f) begin
				round_s1_ctrl <= 1'b0;
				round_s1_neg <= 1'b0;
				round_s1_neg_b <= 1'b0;
				round_s1_a <= 1'b0;
				round_s1_b <= 1'b0;
				round_s1_c <= 1'b0;
				round_s1_c1 <= 1'b0;
			end
			if (run_ctrl_rnd_b && r_last_rnd_b) begin
				round_s1_d0 <= 1'b1;
				round_s1_d1 <= 1'b1;
				round_s1_d2 <= 1'b1;
				round_s1_d3 <= 1'b1;
				round_s1_d4 <= 1'b1;
				round_s1_e <= 1'b1;
				round_s1_f <= 1'b1;
				round_s1_g <= 1'b1;
			end else if (round_s1_g) begin
				round_s1_d0 <= 1'b0;
				round_s1_d1 <= 1'b0;
				round_s1_d2 <= 1'b0;
				round_s1_d3 <= 1'b0;
				round_s1_d4 <= 1'b0;
				round_s1_e <= 1'b0;
				round_s1_f <= 1'b0;
				round_s1_g <= 1'b0;
			end

			if (round_s1_e) begin
				round_s2_ctrl <= 1'b1;
				round_s2_a <= 1'b1;
				round_s2_b <= 1'b1;
				round_s2_c <= 1'b1;
				round_s2_c0 <= 1'b1;
				round_s2_c1 <= 1'b1;
			end else if (round_s2_h) begin
				round_s2_ctrl <= 1'b0;
				round_s2_a <= 1'b0;
				round_s2_b <= 1'b0;
				round_s2_c <= 1'b0;
				round_s2_c0 <= 1'b0;
				round_s2_c1 <= 1'b0;
			end
			if (round_s1_f) begin
				round_s2_d <= 1'b1;
				round_s2_e <= 1'b1;
				round_s2_f <= 1'b1;
				round_s2_g <= 1'b1;
				round_s2_h <= 1'b1;
			end else if (round_s2_h) begin
				round_s2_d <= 1'b0;
				round_s2_e <= 1'b0;
				round_s2_f <= 1'b0;
				round_s2_g <= 1'b0;
				round_s2_h <= 1'b0;
			end
		end
	end

	integer itop;
	always @(posedge clk) begin
		if (start_ok_a) begin
			sgn <= s;
			r_sp_any    <= sp_any;
			r_sp_any_a  <= sp_any;
			r_sp_any_b  <= sp_any;
			r_sp_any_c0 <= sp_any;
			r_sp_any_c1 <= sp_any;
		end
		if (start_ok_d) begin
			r_sp_any_d  <= sp_any;
			r_sp_any_e  <= sp_any;
			r_sp_any_e1 <= sp_any;
			r_sp_any_e2 <= sp_any;
			r_sp_nan <= sp_nan;
			r_sp_exp_ff <= sp_exp_ff;
			r_ma_lt_mb_a  <= ma_lt_mb_raw;
			r_ma_lt_mb_a0 <= ma_lt_mb_raw;
			r_ma_lt_mb_a1 <= ma_lt_mb_raw;
			r_ma_lt_mb_b0 <= ma_lt_mb_raw;
			r_ma_lt_mb_b1 <= ma_lt_mb_raw;
		end

		if (round_s1_ctrl) begin
			r_round_up_a <= round_up_w;
			r_round_up_b <= round_up_w;
			r_mz_0_a0  <= mz_0_w;
			r_mz_0_a1  <= mz_0_w;
			r_mz_0_b   <= mz_0_w;
			r_mz_0_nz0 <= mz_0_w;
			r_mz_0_nz1 <= mz_0_w;
			r_mz_0_nzb <= mz_0_w;
			r_mz_1_a0  <= mz_1_w;
			r_mz_1_a1  <= mz_1_w;
			r_mz_1_b   <= mz_1_w;
		end
		if (round_s1_g) begin
			r_mz_0_z0  <= mz_0_w;
			r_mz_0_z1  <= mz_0_w;
			r_mz_0_zb  <= mz_0_w;
		end
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
		if (round_s1_neg) begin
			r_rem_neg      <= rem_neg_w;
			r_rem_neg_prep <= {2{rem_neg_w}};
			r_rem_neg_e    <= rem_neg_w;
			r_rem_neg_e1   <= rem_neg_w;
			r_rem_neg_h    <= rem_neg_w;
			r_rem_neg_l0   <= rem_neg_w;
			r_rem_neg_l1   <= rem_neg_w;
		end
		if (round_s1_neg_b) begin
			r_rem_neg_l1_b <= rem_neg_w;
			r_rem_neg_p2   <= rem_neg_w;
			r_rem_neg_p2_b <= rem_neg_w;
			r_rem_neg_z    <= rem_neg_w;
			r_rem_zero     <= rem_zero_w;
			r_rem_neg_d    <= rem_neg_d_w;
		end
		if (round_s1_d0) begin
			r_rz_blk       <= rz_blk_w;
			r_rnd_g0       <= {4{rnd_eq_p0_w}};
		end
		if (round_s1_d1) begin
			r_rz_blk_b     <= rz_blk_w;
			r_rnd_g1       <= {4{rnd_eq_p1_w}};
		end
		if (round_s1_d2) begin
			r_rz_blk_c     <= rz_blk_w;
			r_m0_inc24_rep <= {4{m0_inc_w[24]}};
		end
		if (round_s1_d3) begin
			r_rz_blk_d     <= rz_blk_w;
		end
		if (round_s1_d4) begin
			r_rz_blk_e     <= rz_blk_w;
		end
`endif

`ifdef SYNTH_KINTEX7
		if (start_eab) r_eab <= eab;
`elsif SYNTH_KINTEX_ULTRASCALE
		if (start_eab) r_eab <= eab;
`else
		if (start_ok_d) r_eab[4:0] <= eab[4:0];
		if (start_ok_b) r_eab[9:5] <= eab[9:5];
`endif
		if (prep_ctrl_h) begin
			e[4:0] <= e_n[4:0];
		end
		if (prep_ctrl_e1) begin
			e[9:5] <= e_n[9:5];
		end
		if (prep_ctrl_c) begin
			cnt <= 5'd24;
		end else if (run_ctrl_c) begin
			cnt <= cnt_m1;
		end

`ifdef SYNTH_KINTEX7
		if (start_m0) r_ma[11:0]  <= ma[11:0];
		if (start_m1) r_ma[23:12] <= ma[23:12];
		if (start_d0) d_lo[11:0]  <= mb[11:0];
		if (start_d1) d_lo[23:12] <= mb[23:12];
		if (start_d2) d_hi[11:0]  <= mb[11:0];
		if (start_d3) d_hi[23:12] <= mb[23:12];
		if (ce_q0_a) q_reg[12:0]  <= !run_q0_a ? 13'd0 : q_n[12:0];
		if (ce_q1_a) q_reg[24:13] <= !run_q1_a ? 12'd0 : q_n[24:13];
		if (ce_r0) rem[12:0]  <= !run_r0 ? rem_init_lo : {rem_next_shift[11:0], 1'b0};
		if (ce_r1) rem[25:13] <= !run_r1 ? {1'b0, rem_init_hi} : rem_next_shift[24:12];
`elsif SYNTH_KINTEX_ULTRASCALE
		if (start_m0) r_ma[11:0]  <= ma[11:0];
		if (start_m1) r_ma[23:12] <= ma[23:12];
		if (start_d0) d_lo[11:0]  <= mb[11:0];
		if (start_d1) d_lo[23:12] <= mb[23:12];
		if (start_d2) d_hi[11:0]  <= mb[11:0];
		if (start_d3) d_hi[23:12] <= mb[23:12];
		if (ce_q0_a) q_reg[12:0]  <= !run_q0_a ? 13'd0 : q_n[12:0];
		if (ce_q1_a) q_reg[24:13] <= !run_q1_a ? 12'd0 : q_n[24:13];
		if (ce_r0) rem[12:0]  <= !run_r0 ? rem_init_lo : {rem_next_shift[11:0], 1'b0};
		if (ce_r1) rem[25:13] <= !run_r1 ? {1'b0, rem_init_hi} : rem_next_shift[24:12];
`else
		if (start_as_en[2])  r_ma[5:0]     <= ma[5:0];
		if (start_as_en[3])  r_ma[11:6]    <= ma[11:6];
		if (start_as_en[4])  r_ma[17:12]   <= ma[17:12];
		if (start_as_en[5])  r_ma[23:18]   <= ma[23:18];
		if (start_as_en[6])  d_lo[5:0]     <= mb[5:0];
		if (start_as_en[7])  d_lo[11:6]    <= mb[11:6];
		if (start_as_en[8])  d_lo[17:12]   <= mb[17:12];
		if (start_as_en[9])  d_lo[23:18]   <= mb[23:18];
		if (start_as_en[10]) d_hi[5:0]     <= mb[5:0];
		if (start_as_en[11]) d_hi[11:6]    <= mb[11:6];
		if (start_as_en[12]) d_hi[17:12]   <= mb[17:12];
		if (start_as_en[13]) d_hi[23:18]   <= mb[23:18];
		if (start_as_en[14]) d_lo_rnd[5:0]  <= mb[5:0];
		if (start_as_en[15]) d_lo_rnd[11:6] <= mb[11:6];
		if (start_as_en[16]) d_hi_rnd[5:0]  <= mb[5:0];
		if (start_as_en[17]) d_hi_rnd[11:6] <= mb[11:6];

		if (ce_q0_a0) q_reg[6:0]    <= !run_q0_a ? 7'd0 : q_n[6:0];
		if (ce_q0_a1) q_reg[12:7]   <= !run_q0_a ? 6'd0 : q_n[12:7];
		if (ce_q1_a0) q_reg[18:13]  <= !run_q1_a ? 6'd0 : q_n[18:13];
		if (ce_q1_a1) q_reg[24:19]  <= !run_q1_a ? 6'd0 : q_n[24:19];
		if (ce_q0_b0) qm_reg[6:0]   <= !run_q0_b ? 7'd0 : qm_n[6:0];
		if (ce_q0_b1) qm_reg[12:7]  <= !run_q0_b ? 6'd0 : qm_n[12:7];
		if (ce_q1_b0) qm_reg[18:13] <= !run_q1_b ? 6'd0 : qm_n[18:13];
		if (ce_q1_b1) qm_reg[24:19] <= !run_q1_b ? 6'd0 : qm_n[24:19];
		if (ce_qt_0) begin
			q_tail_a   <= !run_q0_t0 ? 2'd0 : q_n[1:0];
			q_tail_b   <= !run_q0_t0 ? 2'd0 : q_n[1:0];
			q_tail_c   <= !run_q0_t0 ? 2'd0 : q_n[1:0];
			q_tail_za  <= !run_q0_t0 ? 2'd0 : q_n[1:0];
		end
		if (ce_qt_1) begin
			q_tail_zb  <= !run_q0_t1 ? 2'd0 : q_n[1:0];
			q_tail_zc  <= !run_q0_t1 ? 2'd0 : q_n[1:0];
			q_tail_p0  <= !run_q0_t1 ? 2'd0 : q_n[1:0];
			q_tail_p1  <= !run_q0_t1 ? 2'd0 : q_n[1:0];
			q_tail_p2  <= !run_q0_t1 ? 2'd0 : q_n[1:0];
			q_tail_p1_b <= !run_q0_t1 ? 2'd0 : q_n[1:0];
			q_tail_p2_b <= !run_q0_t1 ? 2'd0 : q_n[1:0];
		end
		if (ce_qmt_0) begin
			qm_tail_a  <= !run_q0_t2 ? 2'd0 : qm_n[1:0];
			qm_tail_b  <= !run_q0_t2 ? 2'd0 : qm_n[1:0];
			qm_tail_c  <= !run_q0_t2 ? 2'd0 : qm_n[1:0];
			qm_tail_za <= !run_q0_t2 ? 2'd0 : qm_n[1:0];
		end
		if (ce_qmt_1) begin
			qm_tail_zb <= !run_q0_t3 ? 2'd0 : qm_n[1:0];
			qm_tail_zc <= !run_q0_t3 ? 2'd0 : qm_n[1:0];
			qm_tail_p0 <= !run_q0_t3 ? 2'd0 : qm_n[1:0];
			qm_tail_p1 <= !run_q0_t3 ? 2'd0 : qm_n[1:0];
			qm_tail_p2 <= !run_q0_t3 ? 2'd0 : qm_n[1:0];
			qm_tail_p1_b <= !run_q0_t3 ? 2'd0 : qm_n[1:0];
			qm_tail_p2_b <= !run_q0_t3 ? 2'd0 : qm_n[1:0];
		end
		rem_s[12:0]  <= next_rem_s_lo;
		rem_c[12:0]  <= next_rem_c_lo;
		rem_s[26:13] <= next_rem_s_hi;
		rem_c[26:13] <= next_rem_c_hi;
		for (itop = 0; itop < 12; itop = itop + 1) begin
			rem_s_top[5 * itop +: 5] <= next_rem_s_hi[26:22];
			rem_c_top[5 * itop +: 5] <= next_rem_c_hi[26:22];
		end
`endif

		if (round_s1_a)
			r_m0_inc[7:0] <= m0_inc_w[7:0];
		if (round_s1_f)
			r_m0_inc[15:8] <= m0_inc_w[15:8];
		if (round_s1_b)
			r_m0_inc[24:16] <= m0_inc_w[24:16];
		if (round_s1_c)
			r_ef_0[3:0] <= ef_0_w[3:0];
		if (round_s1_c1)
			r_ef_0[7:4] <= ef_0_w[7:4];
		if (round_s1_g)
			r_ef_1 <= ef_1_w;

		if (prep_sp_a0)
			o_r[7:0] <= sp_or_val[7:0];
		else if (round_s2_a)
			o_r[7:0] <= s2_or_val[7:0];

		if (prep_sp_a1)
			o_r[15:8] <= sp_or_val[15:8];
		else if (round_s2_c)
			o_r[15:8] <= s2_or_val[15:8];

		if (prep_sp_b0)
			o_r[23:16] <= sp_or_val[23:16];
		else if (round_s2_b)
			o_r[23:16] <= s2_or_val[23:16];

		if (prep_sp_b1)
			o_r[31:24] <= sp_or_val[31:24];
		else begin
			if (round_s2_d) o_r[27:24] <= s2_or_val[27:24];
			if (round_s2_e) o_r[31:28] <= s2_or_val[31:28];
		end
	end
	wire unused_ok = &{1'b0, unused_m};
endmodule

`default_nettype wire
