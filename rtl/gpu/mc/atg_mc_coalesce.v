/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_coalesce: Memory Controller AXI Burst Coalescer (ws001-p027).
 *
 * Monitors incoming single-line requests (from clients or LLC) and
 * merges consecutive line accesses into multi-beat AXI bursts (up to
 * MAX_BURST beats, e.g. ARLEN=3 for 128B or ARLEN=7 for 256B).
 *
 * Coalescing rules:
 *   1. Requests must be sequential: next_line == active_line + len + 1.
 *   2. Requests must share the same direction (read vs write).
 *   3. Requests must reside within the same 4 KiB address boundary.
 *   4. Bursts are issued when:
 *      - Maximum burst length (MAX_BURST) is reached.
 *      - A non-consecutive or opposite-direction request arrives.
 *      - Idle timeout (TIMEOUT_CYCLES) elapses.
 *
 * Response Demultiplexing:
 *   - Read burst data beats are demuxed to original client tags in order.
 *   - Write completion acknowledgements are distributed to all merged tags.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_coalesce #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter MAX_BURST = 8,	/* Maximum 8 beats: ARLEN/AWLEN 0 to 7 */
	parameter TIMEOUT_CYCLES = 8
) (
	input wire clk,
	input wire rst_n,

	/* Upstream (Client/Single-line) Interface */
	input wire in_req_valid,
	output wire in_req_ready,
	input wire in_req_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] in_req_line,
	input wire [LINE_BYTES*8-1:0] in_req_wdata,
	input wire [7:0] in_req_tag,

	output reg in_rsp_valid,
	output reg in_rsp_write,
	output reg [LINE_BYTES*8-1:0] in_rsp_rdata,
	output reg [7:0] in_rsp_tag,
	output reg in_rsp_error,

	/* Downstream (AXI/Burst) Interface */
	output reg out_req_valid,
	input wire out_req_ready,
	output reg out_req_write,
	output reg [ADDR_W-LINE_SHIFT-1:0] out_req_line,
	output reg [7:0] out_req_len,
	output reg [LINE_BYTES*8-1:0] out_req_wdata,
	output reg [7:0] out_req_tag,

	input wire out_rsp_valid,
	input wire out_rsp_write,
	input wire [LINE_BYTES*8-1:0] out_rsp_rdata,
	input wire [7:0] out_rsp_tag,
	input wire out_rsp_last,
	input wire out_rsp_error,

	output wire idle
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam [3:0] TIMEOUT_LIMIT = (TIMEOUT_CYCLES > 0) ? (TIMEOUT_CYCLES[3:0] - 4'd1) : 4'd7;

	localparam [2:0] S_IDLE         = 3'd0;
	localparam [2:0] S_COALESCE     = 3'd1;
	localparam [2:0] S_ISSUE_REQ    = 3'd2;
	localparam [2:0] S_WRITE_BEATS  = 3'd3;
	localparam [2:0] S_WAIT_RSP     = 3'd4;
	localparam [2:0] S_DELIVER_WRSP = 3'd5;

	reg [2:0] state;

	/* Active Coalescing Buffer */
	reg [LA_W-1:0] active_line;
	reg [LA_W-1:0] expected_line_r;
	reg same_page_r;
	reg len_lt_7_r;
	reg active_write;
	reg [2:0] active_len;
	reg [2:0] active_len_p1;
	(* ram_style = "registers" *) reg [7:0] active_tags [0:MAX_BURST-1];
	reg [3:0] idle_cnt;

	/* Replicated cluster compare copies (4 clusters x 4 banks x 16-bit/dual-8-bit slices) */
	localparam integer N_CLUST = 2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [LA_W-1:0] c_exp_line_r [0:N_CLUST-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_CLUST-1:0] c_same_page_r, c_len_lt_7_r, c_aw_r, c_al7_r, c_al7_prev_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [2:0]         c_alp1_r [0:N_CLUST-1];

	/* Staged Request Buffer (when non-consecutive request arrives) */
	localparam integer EXP_HALF = LA_W / 2;
	reg staged_v;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [3:0] sv_line_lo_sel, sv_line_hi_sel;
	reg staged_write;
	reg [LA_W-1:0] staged_line;
	reg [7:0] staged_tag;

	/* In-flight Burst Tracking */
	reg [2:0] inflight_len;
	reg inflight_write;
	(* ram_style = "registers" *) reg [7:0] inflight_tags [0:MAX_BURST-1];
	reg [2:0] wbeat_cnt;
	reg [2:0] rbeat_cnt;
	reg [2:0] wrsp_cnt;

	/* Arithmetic: active_len_p1 + 1 using am_add */
	wire [2:0] next_len_p2;
	wire len_co;
	am_add #(.W(3)) len_add (
		.a(active_len_p1), .b(3'd0), .ci(1'b1),
		.s(next_len_p2), .co(len_co)
	);

	/* Split start_line selects (<= 8 FFs/gates per bit) & 7-bit intra-page adder for S_COALESCE */
	wire [EXP_HALF-1:0]    start_line_lo_a;
	wire [LA_W-1:EXP_HALF] start_line_hi_a;
	assign start_line_lo_a[6:0]             = sv_line_lo_sel[0] ? staged_line[6:0]             : in_req_line[6:0];
	assign start_line_lo_a[EXP_HALF-1:7]    = sv_line_lo_sel[1] ? staged_line[EXP_HALF-1:7]    : in_req_line[EXP_HALF-1:7];
	assign start_line_hi_a[EXP_HALF+6:EXP_HALF] = sv_line_hi_sel[0] ? staged_line[EXP_HALF+6:EXP_HALF] : in_req_line[EXP_HALF+6:EXP_HALF];
	assign start_line_hi_a[LA_W-1:EXP_HALF+7]   = sv_line_hi_sel[1] ? staged_line[LA_W-1:EXP_HALF+7]   : in_req_line[LA_W-1:EXP_HALF+7];

	wire [EXP_HALF-1:0]    start_line_lo_b;
	wire [LA_W-1:EXP_HALF] start_line_hi_b;
	assign start_line_lo_b[6:0]             = sv_line_lo_sel[2] ? staged_line[6:0]             : in_req_line[6:0];
	assign start_line_lo_b[EXP_HALF-1:7]    = sv_line_lo_sel[3] ? staged_line[EXP_HALF-1:7]    : in_req_line[EXP_HALF-1:7];
	assign start_line_hi_b[EXP_HALF+6:EXP_HALF] = sv_line_hi_sel[2] ? staged_line[EXP_HALF+6:EXP_HALF] : in_req_line[EXP_HALF+6:EXP_HALF];
	assign start_line_hi_b[LA_W-1:EXP_HALF+7]   = sv_line_hi_sel[3] ? staged_line[LA_W-1:EXP_HALF+7]   : in_req_line[LA_W-1:EXP_HALF+7];

	wire [LA_W-1:0]        start_line_in = {start_line_hi_a, start_line_lo_a};
	wire [LA_W-1:0]        start_line_b  = {start_line_hi_b, start_line_lo_b};
	wire [LA_W-1:0]        start_line_p1;
	wire [6:0]             coal_page_p1;
	wire exp_co, coal_pg_co;
	am_add #(.W(LA_W)) line_add (
		.a(start_line_b), .b({{(LA_W-1){1'b0}}, 1'b1}), .ci(1'b0),
		.s(start_line_p1), .co(exp_co)
	);
	/* Within a 4 KiB page (same_page_r == 1), adding 1 never carries out of [6:0]. */
	am_add #(.W(7)) coal_page_add (
		.a(expected_line_r[6:0]), .b(7'd0), .ci(1'b1),
		.s(coal_page_p1), .co(coal_pg_co)
	);

	/* Arithmetic: Timeout counter using am_add */
	wire [3:0] next_idle_cnt;
	wire idle_co;
	am_add #(.W(4)) idle_add (
		.a(idle_cnt), .b(4'd0), .ci(1'b1),
		.s(next_idle_cnt), .co(idle_co)
	);

	/* Arithmetic: Write beat counter using am_add */
	wire [2:0] next_wbeat;
	wire wbeat_co;
	am_add #(.W(3)) wbeat_add (
		.a(wbeat_cnt), .b(3'd0), .ci(1'b1),
		.s(next_wbeat), .co(wbeat_co)
	);

	/* Arithmetic: Read response beat counter using am_add */
	wire [2:0] next_rbeat;
	wire rbeat_co;
	am_add #(.W(3)) rbeat_add (
		.a(rbeat_cnt), .b(3'd0), .ci(1'b1),
		.s(next_rbeat), .co(rbeat_co)
	);

	/* Arithmetic: Write response delivery counter using am_add */
	wire [2:0] next_wrsp_idx;
	wire wrsp_co;
	am_add #(.W(3)) wrsp_add (
		.a(wrsp_cnt), .b(3'd0), .ci(1'b1),
		.s(next_wrsp_idx), .co(wrsp_co)
	);

	/* Balanced 2-bit-chunked expected_line comparator (<= 7 cmos3 total) */
	wire [13:0] eq2_f;
	genvar gc2_t;
	generate
		for (gc2_t = 0; gc2_t < 14; gc2_t = gc2_t + 1) begin : g_eq2
			localparam integer LO2 = gc2_t * 2;
			if (LO2 < LA_W) begin : g_act
				localparam integer HI2 = (LO2 + 1 < LA_W) ? (LO2 + 1) : (LA_W - 1);
				assign eq2_f[gc2_t] = (in_req_line[HI2:LO2] == expected_line_r[HI2:LO2]);
			end else begin : g_pad
				assign eq2_f[gc2_t] = 1'b1;
			end
		end
	endgenerate
	wire is_same_dir = (in_req_write == active_write);
	wire [3:0] eq_t_top;
	assign eq_t_top[0] = (eq2_f[0] && eq2_f[1]) && (eq2_f[2]  && eq2_f[3]);
	assign eq_t_top[1] = (eq2_f[4] && eq2_f[5]) && (eq2_f[6]  && eq2_f[7]);
	assign eq_t_top[2] = (eq2_f[8] && eq2_f[9]) && (eq2_f[10] && eq2_f[11]);
	assign eq_t_top[3] = (eq2_f[12] && eq2_f[13]) && (is_same_dir && same_page_r && len_lt_7_r);
	wire is_consec   = (eq_t_top[0] && eq_t_top[1]) && eq_t_top[2];
	wire ok_merge_c  = &eq_t_top;
	wire can_merge   = in_req_valid && ok_merge_c;
	wire in_nmerge_c = in_req_valid && !ok_merge_c;
	wire g_tmo_hit   = (idle_cnt == TIMEOUT_LIMIT);
	wire coal_iss_c  = (in_req_valid && (!ok_merge_c || al7_r[1])) || (!in_req_valid && g_tmo_hit);
	wire coal_iss_b  = (in_req_valid && (!ok_merge_c || al7_r[0])) || (!in_req_valid && g_tmo_hit);
	wire coal_iss_d  = (in_req_valid && (!ok_merge_c || al7_r[2])) || (!in_req_valid && g_tmo_hit);

	/*
	 * Clustered LINE_BITS datapath: 2 clusters x 8 sub-clusters x 1..2 16-bit slices (8-bit halves)
	 * Keeps in_req_valid/out_rsp_* port_fo <= 14, gate_fo <= 15, ff_fo <= 15, cmos3 <= 12.
	 */
	localparam integer SUB_PER_C  = 8;
	localparam integer N_SUB      = N_CLUST * SUB_PER_C;
	localparam integer SL_W       = 16;
	localparam integer N_SL       = LINE_BITS / SL_W;
	localparam integer SL_PER_SC  = (N_SL + N_SUB - 1) / N_SUB;

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [2:0] state_b, state_c, state_d, state_e, state_f, state_g, state_fsm2, state_brc;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg       is_iss_a_r, is_iss_g_r, active_write_b, active_write_c;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [4:0] sv_ctl_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [9:0] iw_ctl_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [2:0] al7_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [1:0] sp_fsm_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [13:0] ln_w0_idle_r, ln_coal_r, ln_sv_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [8:0] ln_iss_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg       ln_rd_wait_r, ln_wr_wait_r, ln_dw_r, ln_iw_r, ln_il0_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [3:0] ln_end_idle_r, ln_end_sv_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg       staged_write_c;
	reg al0_r;

	assign in_req_ready = (state_b == S_IDLE) || (state_b == S_COALESCE && !sv_ctl_r[0]);
	assign idle = (state_b == S_IDLE) && !sv_ctl_r[1] && !in_rsp_valid;

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_CLUST-1:0]   cl_idle_r, cl_coal_r, cl_sv_r, cl_wait_r, cl_iss_r, cl_wb_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_CLUST*2-1:0] cl_hi_idle_r, cl_hi_sv_r, cl_lo_idle_r, cl_lo_sv_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_CLUST*2-1:0] cl_ctl_idle_r, cl_ctl_sv_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_CLUST*2-1:0] cl_sp_r, cl_l7_r, cl_al7_r, cl_coal_b_r, c_aw_g;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_SUB-1:0]     sc_idle_r, sc_coal_a_r, sc_coal_b_r, sc_iss_r, sc_wb_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_SUB-1:0]     sc_wait_r, sc_dw_r, sc_sv_r, sc_iw_r, sc_iw_a_r, sc_iw_b_r, sc_il0_r, sc_aw_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [2:0]           sc_alp1_r [0:N_SUB-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [2:0]           sc_wbcnt_r [0:N_SUB-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [N_SL-1:0]      sl_sv_a_r, sl_sv_b_r;

	reg rbeat_last_r, wbeat_last_r, wrsp_last_r, inflight_len_zero_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [1:0] wrsp_last_c_r, wbeat_last_c_r, rbeat_last_c_r;

	wire g_out_fire  = out_req_valid && out_req_ready;
	wire g_wr_done_c = out_rsp_valid && out_rsp_write;
	wire g_rd_beat_c = out_rsp_valid && !out_rsp_write;
	wire g_rd_done_c = g_rd_beat_c && (rbeat_last_r || out_rsp_last);

	/* 14 dedicated line/tag/FSM control slices (zero-lag sync, <= 13 FFs per wire) */
	wire [13:0] ln_w0_c, ln_wm_c;
	wire [10:0] ln_st_c;
	wire ln_rd_end_w = ln_rd_wait_r && g_rd_done_c;
	wire ln_wr_end_w = (ln_wr_wait_r && g_wr_done_c && ln_il0_r) || (ln_dw_r && wrsp_last_r);
	wire ln_end_w    = ln_rd_end_w || ln_wr_end_w;
	wire ln_w0_in_a  = ln_end_idle_r[0] && !ln_end_sv_r[0] && in_req_valid;
	wire ln_w0_in_b  = ln_end_idle_r[1] && !ln_end_sv_r[1] && in_req_valid;
	wire ln_w0_in_c  = ln_end_idle_r[2] && !ln_end_sv_r[2] && in_req_valid;
	wire ln_w0_in_d  = ln_end_idle_r[3] && !ln_end_sv_r[3] && in_req_valid;
	genvar gl;
	generate
		for (gl = 0; gl < 14; gl = gl + 1) begin : g_ln_ctl
			wire gl_w0_in = (gl < 7) ? ln_w0_in_a : ln_w0_in_b;
			assign ln_w0_c[gl] = (ln_sv_r[gl] && (ln_w0_idle_r[gl] || ln_end_w)) || gl_w0_in;
			assign ln_wm_c[gl] = ln_coal_r[gl] && can_merge;
		end
		for (gl = 0; gl < 11; gl = gl + 1) begin : g_ln_st
			assign ln_st_c[gl] = ln_coal_r[gl] && in_nmerge_c;
		end
	endgenerate

	genvar gc, gsc, gsl;
	generate
		for (gc = 0; gc < N_CLUST; gc = gc + 1) begin : g_dp_clust
			/* Per-cluster duplicated 2-bit-chunked consecutive comparator (<= 7 cmos3 total) */
			wire [13:0] c_eq2;
			genvar gc2;
			for (gc2 = 0; gc2 < 14; gc2 = gc2 + 1) begin : g_ceq2
				localparam integer CLO = gc2 * 2;
				if (CLO < LA_W) begin : g_act
					localparam integer CHI = (CLO + 1 < LA_W) ? (CLO + 1) : (LA_W - 1);
					assign c_eq2[gc2] = (in_req_line[CHI:CLO] == c_exp_line_r[gc][CHI:CLO]);
				end else begin : g_pad
					assign c_eq2[gc2] = 1'b1;
				end
			end
			wire [2:0] c_eq_t;
			assign c_eq_t[0] = (c_eq2[0] && c_eq2[1]) && (c_eq2[2]  && c_eq2[3]);
			assign c_eq_t[1] = (c_eq2[4] && c_eq2[5]) && (c_eq2[6]  && c_eq2[7]);
			assign c_eq_t[2] = (c_eq2[8] && c_eq2[9]) && (c_eq2[10] && c_eq2[11]);
			wire c_is_same_dir = (in_req_write == c_aw_r[gc]);
			wire c_eq_hi     = (c_eq_t[0] && c_eq_t[1]) && c_eq_t[2];
			wire c_eq_t3_a   = (c_eq2[12] && c_eq2[13]) && (c_is_same_dir && cl_sp_r[2*gc]   && cl_l7_r[2*gc]);
			wire c_eq_t3_b   = (c_eq2[12] && c_eq2[13]) && (c_is_same_dir && cl_sp_r[2*gc+1] && cl_l7_r[2*gc+1]);
			wire c_ok_merge_a = c_eq_hi && c_eq_t3_a;
			wire c_ok_merge_b = c_eq_hi && c_eq_t3_b;
			wire c_can_merge_a = in_req_valid && c_ok_merge_a;
			wire c_can_merge_b = in_req_valid && c_ok_merge_b;
			wire c_in_nmerge   = in_req_valid && !c_ok_merge_a;
			wire c_coal_iss_a  = (in_req_valid && (!c_ok_merge_a || cl_al7_r[2*gc]))   || (!in_req_valid && g_tmo_hit);
			wire c_coal_iss_b  = (in_req_valid && (!c_ok_merge_b || cl_al7_r[2*gc+1])) || (!in_req_valid && g_tmo_hit);
			wire c_w0_in_top   = (gc == 0) ? ln_w0_in_c : ln_w0_in_d;
			wire c_w0_in_sub   = cl_hi_idle_r[2*gc] && !cl_hi_sv_r[2*gc] && in_req_valid;

			wire [6:0] c_coal_pg_p1;
			wire c_pg_co;
			am_add #(.W(7)) u_c_pg_add (.a(c_exp_line_r[gc][6:0]), .b(7'd0), .ci(1'b1), .s(c_coal_pg_p1), .co(c_pg_co));

			wire [2:0] c_next_len_p2;
			wire c_len_co;
			am_add #(.W(3)) u_c_len_add (.a(c_alp1_r[gc]), .b(3'd0), .ci(1'b1), .s(c_next_len_p2), .co(c_len_co));

			/* Local per-cluster merge enables keep top can_merge fanout <= 14 */
			wire c_wm_pg_lo  = cl_coal_r[gc]       && c_can_merge_a;
			wire c_wm_pg_hi  = cl_coal_b_r[2*gc]   && c_can_merge_a;
			wire c_wm_ctl_a  = cl_coal_r[gc]       && c_can_merge_a;
			wire c_wm_ctl_b  = cl_coal_b_r[2*gc+1] && c_can_merge_b;

			/* Per-cluster duplicated bus handshakes + local end-of-txn avoiding global ln_end_w fanout */
			wire c_out_fire   = cl_iss_r[gc] && out_req_valid && out_req_ready;
			wire c_rd_beat_c  = cl_wait_r[gc] && out_rsp_valid && !out_rsp_write;
			wire c_wr_done_c  = cl_wait_r[gc] && out_rsp_valid && out_rsp_write;
			wire c_rd_done_c  = c_rd_beat_c && (rbeat_last_c_r[gc] || out_rsp_last);
			wire c_wb_done_c  = cl_wb_r[gc] && out_req_ready && wbeat_last_c_r[gc];
			wire c_wb_step_c  = cl_wb_r[gc] && out_req_ready && !wbeat_last_c_r[gc];

			/* Track cluster wait/iss/wb copies for c_rd_beat_c / c_wr_done_c / c_out_fire / c_wb_* */
			reg cl_aw_loc, cl_al0_loc, cl_al0_loc_b, cl_il0_loc, cl_dw_loc;
			wire c_rd_end_w   = cl_wait_r[gc] && !cl_aw_loc && c_rd_done_c;
			wire c_wr_end_w   = (cl_wait_r[gc] && cl_aw_loc && c_wr_done_c && cl_il0_loc) || (cl_dw_loc && wrsp_last_c_r[gc]);
			wire c_end_w      = c_rd_end_w || c_wr_end_w;

			wire c_ev_w0      = (cl_sv_r[gc] && (cl_idle_r[gc] || c_end_w)) || c_w0_in_top;
			wire c_ev_w0_c    = (cl_lo_sv_r[2*gc+1] && (cl_lo_idle_r[2*gc+1] || c_end_w)) || c_w0_in_top;
			wire c_ev_w0_aw   = (cl_ctl_sv_r[2*gc]   && (cl_ctl_idle_r[2*gc]   || c_end_w)) || c_w0_in_top;
			wire c_ev_w0_lo2  = (cl_ctl_sv_r[2*gc+1] && (cl_ctl_idle_r[2*gc+1] || c_end_w)) || c_w0_in_top;
			wire c_ev_w0_lo   = (cl_lo_sv_r[2*gc]   && (cl_lo_idle_r[2*gc]   || c_end_w)) || c_w0_in_top;
			wire c_ev_w0_hi_a = (cl_hi_sv_r[2*gc]   && (cl_hi_idle_r[2*gc]   || c_end_w)) || c_w0_in_top;
			wire c_ev_w0_hi_b = (cl_hi_sv_r[2*gc+1] && (cl_hi_idle_r[2*gc+1] || c_end_w)) || c_w0_in_top;
			wire c_ev_iss_req = cl_coal_r[gc] && c_coal_iss_b;
			wire c_ev_staged  = ln_st_c[6 + gc];
			wire c_ev_end_id  = !cl_sv_r[gc] && c_end_w;
			wire c_ev_wb_wt   = c_wb_done_c;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					cl_idle_r[gc]         <= 1'b1;
					cl_coal_r[gc]         <= 1'b0;
					cl_coal_b_r[2*gc]     <= 1'b0;
					cl_coal_b_r[2*gc+1]   <= 1'b0;
					cl_sv_r[gc]           <= 1'b0;
					cl_iss_r[gc]          <= 1'b0;
					cl_wb_r[gc]           <= 1'b0;
					cl_wait_r[gc]         <= 1'b0;
					cl_lo_idle_r[2*gc]    <= 1'b1;
					cl_lo_idle_r[2*gc+1]  <= 1'b1;
					cl_lo_sv_r[2*gc]      <= 1'b0;
					cl_lo_sv_r[2*gc+1]    <= 1'b0;
					cl_hi_idle_r[2*gc]    <= 1'b1;
					cl_hi_idle_r[2*gc+1]  <= 1'b1;
					cl_hi_sv_r[2*gc]      <= 1'b0;
					cl_hi_sv_r[2*gc+1]    <= 1'b0;
					cl_ctl_idle_r[2*gc]   <= 1'b1;
					cl_ctl_idle_r[2*gc+1] <= 1'b1;
					cl_ctl_sv_r[2*gc]     <= 1'b0;
					cl_ctl_sv_r[2*gc+1]   <= 1'b0;
					c_exp_line_r[gc]      <= {LA_W{1'b0}};
					c_same_page_r[gc]     <= 1'b0;
					cl_sp_r[2*gc]         <= 1'b0;
					cl_sp_r[2*gc+1]       <= 1'b0;
					c_len_lt_7_r[gc]      <= 1'b0;
					cl_l7_r[2*gc]         <= 1'b0;
					cl_l7_r[2*gc+1]       <= 1'b0;
					c_aw_r[gc]            <= 1'b0;
					c_aw_g[2*gc]          <= 1'b0;
					c_aw_g[2*gc+1]        <= 1'b0;
					c_al7_r[gc]           <= 1'b0;
					cl_al7_r[2*gc]        <= 1'b0;
					cl_al7_r[2*gc+1]      <= 1'b0;
					c_al7_prev_r[gc]      <= 1'b0;
					c_alp1_r[gc]          <= 3'd1;
					cl_aw_loc             <= 1'b0;
					cl_al0_loc            <= 1'b1;
					cl_al0_loc_b          <= 1'b1;
					cl_il0_loc            <= 1'b1;
					cl_dw_loc             <= 1'b0;
				end else begin
					if (c_ev_w0)               cl_idle_r[gc]        <= 1'b0;
					else if (c_ev_end_id)      cl_idle_r[gc]        <= 1'b1;

					if (c_ev_w0_lo)            cl_lo_idle_r[2*gc]   <= 1'b0;
					else if (!cl_lo_sv_r[2*gc] && c_end_w) cl_lo_idle_r[2*gc] <= 1'b1;

					if (c_ev_w0_hi_b)          cl_lo_idle_r[2*gc+1] <= 1'b0;
					else if (!cl_lo_sv_r[2*gc+1] && c_end_w) cl_lo_idle_r[2*gc+1] <= 1'b1;

					if (c_ev_w0_hi_a)          cl_hi_idle_r[2*gc]   <= 1'b0;
					else if (!cl_hi_sv_r[2*gc] && c_end_w) cl_hi_idle_r[2*gc] <= 1'b1;

					if (c_ev_w0_hi_b)          cl_hi_idle_r[2*gc+1] <= 1'b0;
					else if (!cl_hi_sv_r[2*gc+1] && c_end_w) cl_hi_idle_r[2*gc+1] <= 1'b1;

					if (c_ev_w0_aw)            cl_ctl_idle_r[2*gc]   <= 1'b0;
					else if (!cl_ctl_sv_r[2*gc] && c_end_w) cl_ctl_idle_r[2*gc] <= 1'b1;

					if (c_ev_w0_lo2)           cl_ctl_idle_r[2*gc+1] <= 1'b0;
					else if (!cl_ctl_sv_r[2*gc+1] && c_end_w) cl_ctl_idle_r[2*gc+1] <= 1'b1;

					if (c_ev_w0) begin
						cl_coal_r[gc]      <= 1'b1;
						cl_coal_b_r[2*gc]  <= 1'b1;
						cl_coal_b_r[2*gc+1] <= 1'b1;
					end else begin
						if (c_ev_iss_req)              cl_coal_r[gc]       <= 1'b0;
						if (cl_coal_b_r[2*gc] && c_coal_iss_a)   cl_coal_b_r[2*gc]   <= 1'b0;
						if (cl_coal_b_r[2*gc+1] && c_coal_iss_b) cl_coal_b_r[2*gc+1] <= 1'b0;
					end

					if (c_ev_iss_req)          cl_iss_r[gc]         <= 1'b1;
					else if (c_out_fire)       cl_iss_r[gc]         <= 1'b0;

					if (c_out_fire && cl_aw_loc && !cl_al0_loc)
						cl_wb_r[gc] <= 1'b1;
					else if (c_ev_wb_wt)
						cl_wb_r[gc] <= 1'b0;

					if ((c_out_fire && (!cl_aw_loc || cl_al0_loc)) || c_ev_wb_wt)
						cl_wait_r[gc] <= 1'b1;
					else if (c_ev_w0 || c_ev_end_id || (c_wr_done_c && cl_aw_loc && !cl_il0_loc))
						cl_wait_r[gc] <= 1'b0;

					if (c_wr_done_c && cl_aw_loc && !cl_il0_loc)
						cl_dw_loc <= 1'b1;
					else if (c_ev_w0 || c_ev_end_id)
						cl_dw_loc <= 1'b0;

					if (c_ev_staged) begin
						cl_sv_r[gc]           <= 1'b1;
						cl_lo_sv_r[2*gc]      <= 1'b1;
						cl_lo_sv_r[2*gc+1]    <= 1'b1;
						cl_hi_sv_r[2*gc]      <= 1'b1;
						cl_hi_sv_r[2*gc+1]    <= 1'b1;
						cl_ctl_sv_r[2*gc]     <= 1'b1;
						cl_ctl_sv_r[2*gc+1]   <= 1'b1;
					end else begin
						if (c_ev_w0)           cl_sv_r[gc]          <= 1'b0;
						if (c_ev_w0_lo)        cl_lo_sv_r[2*gc]     <= 1'b0;
						if (c_ev_w0_hi_b)      cl_lo_sv_r[2*gc+1]   <= 1'b0;
						if (c_ev_w0_hi_a)      cl_hi_sv_r[2*gc]     <= 1'b0;
						if (c_ev_w0_hi_b)      cl_hi_sv_r[2*gc+1]   <= 1'b0;
						if (c_ev_w0_aw)        cl_ctl_sv_r[2*gc]    <= 1'b0;
						if (c_ev_w0_lo2)       cl_ctl_sv_r[2*gc+1]  <= 1'b0;
					end

					if (c_ev_w0_lo2) begin
						cl_sp_r[2*gc]     <= (start_line_in[6:0] != 7'h7F);
						cl_sp_r[2*gc+1]   <= (start_line_in[6:0] != 7'h7F);
						cl_l7_r[2*gc]     <= 1'b1;
						cl_l7_r[2*gc+1]   <= 1'b1;
						cl_al7_r[2*gc]    <= 1'b0;
						cl_al7_r[2*gc+1]  <= 1'b0;
					end else begin
						if (c_wm_ctl_a) begin
							cl_sp_r[2*gc]     <= (c_exp_line_r[gc][6:0] != 7'h7F);
							cl_l7_r[2*gc]     <= !cl_al7_r[2*gc];
							cl_al7_r[2*gc]    <= cl_al7_r[2*gc] ? 1'b0 : (c_alp1_r[gc] == 3'd6);
						end
						if (c_wm_ctl_b) begin
							cl_sp_r[2*gc+1]  <= (c_exp_line_r[gc][6:0] != 7'h7F);
							cl_l7_r[2*gc+1]  <= !cl_al7_r[2*gc+1];
							cl_al7_r[2*gc+1] <= cl_al7_r[2*gc+1] ? 1'b0 : (c_alp1_r[gc] == 3'd6);
						end
					end

					if (c_ev_w0_aw) begin
						c_aw_r[gc]        <= cl_sv_r[gc] ? staged_write : in_req_write;
						c_aw_g[2*gc]      <= cl_sv_r[gc] ? staged_write_c : in_req_write;
						c_aw_g[2*gc+1]    <= cl_sv_r[gc] ? staged_write_c : in_req_write;
						cl_aw_loc         <= cl_sv_r[gc] ? staged_write : in_req_write;
						cl_al0_loc        <= 1'b1;
						cl_al0_loc_b      <= 1'b1;
					end else if (c_wm_ctl_a) begin
						cl_al0_loc        <= 1'b0;
						cl_al0_loc_b      <= 1'b0;
					end

					if (c_ev_w0_c) begin
						c_same_page_r[gc] <= (start_line_in[6:0] != 7'h7F);
						c_len_lt_7_r[gc]  <= 1'b1;
						c_al7_r[gc]       <= 1'b0;
						c_al7_prev_r[gc]  <= 1'b0;
					end else if (c_wm_ctl_a) begin
						c_same_page_r[gc] <= (c_exp_line_r[gc][6:0] != 7'h7F);
						c_len_lt_7_r[gc]  <= !c_al7_r[gc];
						c_al7_r[gc]       <= c_al7_r[gc] ? 1'b0 : (c_alp1_r[gc] == 3'd6);
						c_al7_prev_r[gc]  <= (c_alp1_r[gc] == 3'd5);
					end
					if (c_out_fire)
						cl_il0_loc <= cl_al0_loc;
					if (c_ev_w0_lo)
						c_exp_line_r[gc][3:0] <= start_line_p1[3:0];
					else if (c_wm_pg_lo)
						c_exp_line_r[gc][3:0] <= c_coal_pg_p1[3:0];

					if (c_ev_w0_lo)
						c_exp_line_r[gc][6:4] <= start_line_p1[6:4];
					else if (c_wm_pg_hi)
						c_exp_line_r[gc][6:4] <= c_coal_pg_p1[6:4];

					if (c_ev_w0_hi_a)
						c_exp_line_r[gc][16:7] <= start_line_p1[16:7];
					if (c_ev_w0_hi_b)
						c_exp_line_r[gc][LA_W-1:17] <= start_line_p1[LA_W-1:17];

					if (ln_iss_r[8] || c_wm_ctl_b)
						c_alp1_r[gc] <= ln_iss_r[8] ? 3'd1 : c_next_len_p2;
				end
			end

			for (gsc = 0; gsc < SUB_PER_C; gsc = gsc + 1) begin : g_dp_sub
				localparam integer SC = gc * SUB_PER_C + gsc;
				wire [2:0] sc_next_len_p2, sc_next_wbeat;
				wire sc_len_co, sc_wb_co;
				am_add #(.W(3)) u_sc_len_add (.a(sc_alp1_r[SC]), .b(3'd0), .ci(1'b1), .s(sc_next_len_p2), .co(sc_len_co));
				am_add #(.W(3)) u_sc_wb_add  (.a(sc_wbcnt_r[SC]), .b(3'd0), .ci(1'b1), .s(sc_next_wbeat), .co(sc_wb_co));

				wire sc_can_merge = (gsc < 4) ? c_can_merge_a : c_can_merge_b;
				wire sc_coal_iss  = (gsc < 4) ? c_coal_iss_a  : c_coal_iss_b;
				wire sc_aw_src    = c_aw_g[2*gc + ((gsc >= 4) ? 1 : 0)];
				wire sc_al0_src   = (gsc < 4) ? cl_al0_loc : cl_al0_loc_b;
				wire sc_rd_end    = sc_wait_r[SC] && !sc_iw_r[SC] && c_rd_done_c;
				wire sc_wr_end    = (sc_wait_r[SC] && sc_iw_r[SC] && c_wr_done_c && sc_il0_r[SC]) || (sc_dw_r[SC] && wrsp_last_c_r[gc]);
				wire sc_end       = sc_rd_end || sc_wr_end;
				wire sc_ev_w0_st  = sc_sv_r[SC] && (sc_idle_r[SC] || sc_end);
				wire sc_ev_w0     = sc_ev_w0_st || c_w0_in_sub;
				wire sc_ev_end_id = !sc_sv_r[SC] && sc_end;
				wire sc_ev_staged = (gsc < 4) ? ln_st_c[8 + gc] : (sc_coal_a_r[SC] && c_in_nmerge);
				wire sc_sv_en     = sc_ev_staged || sc_ev_w0;
				wire sc_ev_wm     = sc_coal_a_r[SC] && sc_can_merge;
				wire sc_ev_iss    = sc_coal_a_r[SC] && sc_coal_iss;
				wire sc_iss_fire  = sc_iss_r[SC] && c_out_fire;
				wire sc_ev_iss_wb = sc_iss_fire && sc_aw_r[SC] && !sc_al0_src;
				wire sc_ev_iss_wt = sc_iss_fire && (!sc_aw_r[SC] || sc_al0_src);
				wire sc_ev_wb_wt  = sc_wb_r[SC] && c_wb_done_c;
				wire sc_ev_wb_stp = sc_wb_r[SC] && c_wb_step_c;
				wire sc_ev_wait_dw = sc_wait_r[SC] && sc_iw_r[SC] && c_wr_done_c && !sc_il0_r[SC];
				wire sc_rsp_we_c  = sc_wait_r[SC] || sc_dw_r[SC];
				wire sc_alp_en    = sc_iss_r[SC] || sc_ev_wm;
				wire [2:0] sc_alp_nxt = sc_iss_r[SC] ? 3'd1 : sc_next_len_p2;

				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						sc_idle_r[SC]   <= 1'b1;
						sc_coal_a_r[SC] <= 1'b0;
						sc_coal_b_r[SC] <= 1'b0;
						sc_iss_r[SC]    <= 1'b0;
						sc_wb_r[SC]     <= 1'b0;
						sc_wait_r[SC]   <= 1'b0;
						sc_dw_r[SC]     <= 1'b0;
						sc_sv_r[SC]     <= 1'b0;
						sc_iw_r[SC]     <= 1'b0;
						sc_iw_a_r[SC]   <= 1'b0;
						sc_iw_b_r[SC]   <= 1'b0;
						sc_il0_r[SC]    <= 1'b1;
						sc_aw_r[SC]     <= 1'b0;
						sc_alp1_r[SC]   <= 3'd1;
						sc_wbcnt_r[SC]  <= 3'd1;
					end else begin
						if (sc_ev_w0)            sc_idle_r[SC]   <= 1'b0;
						else if (sc_ev_end_id)   sc_idle_r[SC]   <= 1'b1;

						if (sc_ev_w0) begin
							sc_coal_a_r[SC] <= 1'b1;
							sc_coal_b_r[SC] <= 1'b1;
						end else if (sc_ev_iss) begin
							sc_coal_a_r[SC] <= 1'b0;
							sc_coal_b_r[SC] <= 1'b0;
						end

						if (sc_ev_iss)           sc_iss_r[SC]    <= 1'b1;
						else if (sc_iss_fire)    sc_iss_r[SC]    <= 1'b0;

						if (sc_ev_iss_wb)        sc_wb_r[SC]     <= 1'b1;
						else if (sc_ev_wb_wt)    sc_wb_r[SC]     <= 1'b0;

						if (sc_ev_iss_wt || sc_ev_wb_wt)
							sc_wait_r[SC] <= 1'b1;
						else if (sc_ev_w0 || sc_ev_end_id || sc_ev_wait_dw)
							sc_wait_r[SC] <= 1'b0;

						if (sc_ev_wait_dw)       sc_dw_r[SC]     <= 1'b1;
						else if (sc_ev_w0 || sc_ev_end_id)
							sc_dw_r[SC] <= 1'b0;

						if (sc_sv_en)
							sc_sv_r[SC] <= sc_ev_staged;

						if (sc_iss_fire) begin
							sc_iw_r[SC]   <= sc_aw_r[SC];
							sc_iw_a_r[SC] <= sc_aw_r[SC];
							sc_iw_b_r[SC] <= sc_aw_r[SC];
							sc_il0_r[SC]  <= sc_al0_src;
						end

						if (sc_coal_b_r[SC])
							sc_aw_r[SC] <= sc_aw_src;

						if (sc_alp_en)
							sc_alp1_r[SC] <= sc_alp_nxt;

						if (sc_ev_iss_wb)        sc_wbcnt_r[SC]  <= 3'd1;
						else if (sc_ev_wb_stp)   sc_wbcnt_r[SC]  <= sc_next_wbeat;
					end
				end

				for (gsl = 0; gsl < SL_PER_SC; gsl = gsl + 1) begin : g_dp_sl
					localparam integer SL = SC * SL_PER_SC + gsl;
					if (SL < N_SL) begin : g_sl_act
						localparam integer LO = SL * SL_W;
						reg [7:0] sl_staged_lo, sl_staged_hi;
						reg [7:0] sl_wdata_lo [0:MAX_BURST-1];
						reg [7:0] sl_wdata_hi [0:MAX_BURST-1];

						always @(posedge clk or negedge rst_n) begin
							if (!rst_n) begin
								sl_sv_a_r[SL] <= 1'b0;
								sl_sv_b_r[SL] <= 1'b0;
							end else begin
								if (sc_sv_r[SC] && sc_iss_r[SC]) begin
									sl_sv_a_r[SL] <= 1'b1;
									sl_sv_b_r[SL] <= 1'b1;
								end else if (sc_ev_w0_st) begin
									sl_sv_a_r[SL] <= 1'b0;
									sl_sv_b_r[SL] <= 1'b0;
								end
							end
						end

						wire sl_ev_w0_st_a = sl_sv_a_r[SL] && sc_ev_w0_st;
						wire sl_ev_w0_st_b = sl_sv_b_r[SL] && sc_ev_w0_st;
						wire sl_mem_we_a   = (!sl_sv_a_r[SL] && sc_idle_r[SC]) || sl_ev_w0_st_a || sc_coal_a_r[SC];
						wire sl_mem_we_b   = (!sl_sv_b_r[SL] && sc_idle_r[SC]) || sl_ev_w0_st_b || sc_coal_b_r[SC];
						wire [2:0] sl_mem_wa_a = sc_coal_a_r[SC] ? sc_alp1_r[SC] : 3'd0;
						wire [2:0] sl_mem_wa_b = sc_coal_b_r[SC] ? sc_alp1_r[SC] : 3'd0;
						wire [7:0] sl_mem_wd_a = sl_ev_w0_st_a ? sl_staged_lo : in_req_wdata[LO +: 8];
						wire [7:0] sl_mem_wd_b = sl_ev_w0_st_b ? sl_staged_hi : in_req_wdata[LO+8 +: 8];

						wire sl_ev_out0    = sc_iss_fire;
						wire sl_ev_outn    = sc_wb_r[SC];
						wire [2:0] sl_mem_ra = sl_ev_outn ? sc_wbcnt_r[SC] : 3'd0;
						wire sl_out_we_a   = sl_ev_out0 || sl_ev_outn;
						wire sl_out_we_b   = sl_ev_out0 || sl_ev_outn;

						always @(posedge clk) begin
							if (sl_mem_we_a)
								sl_wdata_lo[sl_mem_wa_a] <= sl_mem_wd_a;
							if (sl_mem_we_b)
								sl_wdata_hi[sl_mem_wa_b] <= sl_mem_wd_b;
						end

						always @(posedge clk) begin
							if (sc_coal_a_r[SC])
								sl_staged_lo <= in_req_wdata[LO +: 8];
							if (sc_coal_b_r[SC])
								sl_staged_hi <= in_req_wdata[LO+8 +: 8];
						end

						always @(posedge clk or negedge rst_n) begin
							if (!rst_n) begin
								out_req_wdata[LO +: SL_W] <= {SL_W{1'b0}};
								in_rsp_rdata[LO +: SL_W]  <= {SL_W{1'b0}};
							end else begin
								if (sl_out_we_a)
									out_req_wdata[LO +: 8]   <= sl_wdata_lo[sl_mem_ra];
								if (sl_out_we_b)
									out_req_wdata[LO+8 +: 8] <= sl_wdata_hi[sl_mem_ra];
								if (sc_rsp_we_c) begin
									in_rsp_rdata[LO +: 8]    <= sc_iw_a_r[SC] ? 8'd0 : out_rsp_rdata[LO +: 8];
									in_rsp_rdata[LO+8 +: 8]  <= sc_iw_b_r[SC] ? 8'd0 : out_rsp_rdata[LO+8 +: 8];
								end
							end
						end
					end
				end
			end
		end
	endgenerate

	/* Tag storage & sliced address registers (zero-lag state tracking; <= 13 FFs per ln_* bit) */
	integer ti;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (ti = 0; ti < MAX_BURST; ti = ti + 1) begin
				active_tags[ti]   <= 8'd0;
				inflight_tags[ti] <= 8'd0;
			end
		end else begin
			if (ln_w0_c[2])
				active_tags[0][3:0] <= ln_sv_r[2] ? staged_tag[3:0] : in_req_tag[3:0];
			else if (ln_coal_r[9])
				active_tags[active_len_p1][3:0] <= in_req_tag[3:0];
			if (ln_w0_c[8])
				active_tags[0][7:4] <= ln_sv_r[8] ? staged_tag[7:4] : in_req_tag[7:4];
			else if (ln_coal_r[10])
				active_tags[active_len_p1][7:4] <= in_req_tag[7:4];
			for (ti = 0; ti < MAX_BURST; ti = ti + 1) begin
				if (ln_iss_r[ti])
					inflight_tags[ti] <= active_tags[ti];
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			active_line     <= {LA_W{1'b0}};
			expected_line_r <= {LA_W{1'b0}};
			staged_line     <= {LA_W{1'b0}};
		end else begin
			if (ln_w0_c[3])
				active_line[11:0] <= start_line_lo_a[11:0];
			if (ln_w0_c[4])
				active_line[23:12] <= {start_line_hi_a[23:EXP_HALF], start_line_lo_a[EXP_HALF-1:12]};
			if (ln_w0_c[5] && (LA_W > 24))
				active_line[LA_W-1:24] <= start_line_hi_a[LA_W-1:24];
			if (ln_w0_c[11])
				expected_line_r[3:0] <= start_line_p1[3:0];
			else if (ln_wm_c[11])
				expected_line_r[3:0] <= coal_page_p1[3:0];
			if (ln_w0_c[5])
				expected_line_r[6:4] <= start_line_p1[6:4];
			else if (ln_wm_c[5])
				expected_line_r[6:4] <= coal_page_p1[6:4];
			if (ln_w0_c[6])
				expected_line_r[16:7] <= start_line_p1[16:7];
			if (ln_w0_c[7])
				expected_line_r[LA_W-1:17] <= start_line_p1[LA_W-1:17];
			if (ln_st_c[1])
				staged_line[EXP_HALF-1:0] <= in_req_line[EXP_HALF-1:0];
			if (ln_st_c[2])
				staged_line[LA_W-1:EXP_HALF] <= in_req_line[LA_W-1:EXP_HALF];
		end
	end

	wire ln_ev_iss_a      = ln_coal_r[0] && coal_iss_c;
	wire ln_ev_iss_c      = ln_coal_r[8] && coal_iss_b;
	wire ln_ev_iss_b      = ln_coal_r[4] && coal_iss_d;
	wire ln_ev_iss_end    = ln_iss_r[8] && g_out_fire;
	wire ln_ev_iss_wt     = ln_iss_r[8] && g_out_fire && (!active_write || al0_r);
	wire ln_ev_wb_wt      = (state_c == S_WRITE_BEATS) && out_req_ready && wbeat_last_r;
	wire ln_ev_wait_dw    = ln_wr_wait_r && g_wr_done_c && !ln_il0_r;
	wire ln_ev_end_idle_a = !ln_sv_r[9] && ln_end_w;
	wire ln_ev_end_idle_b = !ln_sv_r[10] && ln_end_w;
	wire ln_ev_end_idle_c = !ln_sv_r[11] && ln_end_w;
	integer gi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ln_w0_idle_r  <= 14'h3FFF;
			ln_coal_r     <= 14'd0;
			ln_sv_r       <= 14'd0;
			ln_iss_r      <= 9'd0;
			ln_rd_wait_r  <= 1'b0;
			ln_wr_wait_r  <= 1'b0;
			ln_dw_r       <= 1'b0;
			ln_iw_r       <= 1'b0;
			ln_il0_r      <= 1'b1;
			ln_end_idle_r <= 4'hF;
			ln_end_sv_r   <= 4'd0;
			sp_fsm_r      <= 2'd0;
		end else begin
			for (gi = 0; gi < 14; gi = gi + 1) begin
				if (gi < 6) begin
					if (ln_w0_c[gi])            ln_w0_idle_r[gi] <= 1'b0;
					else if (ln_ev_end_idle_a)  ln_w0_idle_r[gi] <= 1'b1;
				end else begin
					if (ln_w0_c[gi])            ln_w0_idle_r[gi] <= 1'b0;
					else if (ln_ev_end_idle_c)  ln_w0_idle_r[gi] <= 1'b1;
				end

				if (gi < 8) begin
					if (ln_w0_c[gi])            ln_coal_r[gi] <= 1'b1;
					else if (ln_ev_iss_a)       ln_coal_r[gi] <= 1'b0;
				end else begin
					if (ln_w0_c[gi])            ln_coal_r[gi] <= 1'b1;
					else if (ln_ev_iss_c)       ln_coal_r[gi] <= 1'b0;
				end

				if (gi < 6) begin
					if (ln_st_c[3])             ln_sv_r[gi] <= 1'b1;
					else if (ln_w0_c[gi])       ln_sv_r[gi] <= 1'b0;
				end else begin
					if (ln_st_c[10])            ln_sv_r[gi] <= 1'b1;
					else if (ln_w0_c[gi])       ln_sv_r[gi] <= 1'b0;
				end
			end

			if (ln_w0_c[2])                 ln_end_idle_r <= 4'd0;
			else if (ln_ev_end_idle_b)      ln_end_idle_r <= 4'hF;

			if (ln_st_c[4])                 ln_end_sv_r <= 4'hF;
			else if (ln_w0_c[2])            ln_end_sv_r <= 4'd0;

			if (ln_ev_iss_b)         ln_iss_r <= 9'h1FF;
			else if (ln_ev_iss_end)  ln_iss_r <= 9'd0;

			if (ln_ev_iss_wt && !active_write)
				ln_rd_wait_r <= 1'b1;
			else if (ln_w0_c[10] || ln_ev_end_idle_b)
				ln_rd_wait_r <= 1'b0;

			if ((ln_ev_iss_wt && active_write) || ln_ev_wb_wt)
				ln_wr_wait_r <= 1'b1;
			else if (ln_w0_c[10] || ln_ev_end_idle_b || ln_ev_wait_dw)
				ln_wr_wait_r <= 1'b0;

			if (ln_ev_wait_dw)
				ln_dw_r <= 1'b1;
			else if (ln_w0_c[10] || ln_ev_end_idle_b)
				ln_dw_r <= 1'b0;

			if (ln_ev_iss_end) begin
				ln_iw_r  <= active_write_b;
				ln_il0_r <= al0_r;
			end

			if (ln_st_c[4])          sp_fsm_r <= 2'd3;
			else if (ln_w0_c[10])    sp_fsm_r <= 2'd0;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
			state_b <= S_IDLE;
			state_c <= S_IDLE;
			state_d <= S_IDLE;
			state_e <= S_IDLE;
			state_f <= S_IDLE;
			state_g <= S_IDLE;
			state_fsm2 <= S_IDLE;
			state_brc  <= S_IDLE;
			is_iss_a_r <= 1'b0;
			is_iss_g_r <= 1'b0;
			same_page_r <= 1'b0;
			len_lt_7_r <= 1'b0;
			active_write <= 1'b0;
			active_write_b <= 1'b0;
			active_write_c <= 1'b0;
			active_len <= 3'd0;
			active_len_p1 <= 3'd1;
			al0_r <= 1'b1;
			al7_r <= 3'd0;
			idle_cnt <= 4'd0;
			staged_v <= 1'b0;
			sv_ctl_r <= 5'd0;
			sv_line_lo_sel <= 4'd0;
			sv_line_hi_sel <= 4'd0;
			staged_write <= 1'b0;
			staged_write_c <= 1'b0;
			staged_tag <= 8'd0;
			inflight_len <= 3'd0;
			inflight_len_zero_r <= 1'b1;
			inflight_write <= 1'b0;
			iw_ctl_r <= 10'd0;
			wbeat_cnt <= 3'd0;
			rbeat_cnt <= 3'd0;
			wrsp_cnt <= 3'd0;
			rbeat_last_r <= 1'b1;
			wbeat_last_r <= 1'b1;
			wrsp_last_r <= 1'b1;
			rbeat_last_c_r <= 2'b11;
			wbeat_last_c_r <= 2'b11;
			wrsp_last_c_r  <= 2'b11;
			out_req_valid <= 1'b0;
			out_req_write <= 1'b0;
			out_req_line <= {LA_W{1'b0}};
			out_req_len <= 8'd0;
			out_req_tag <= 8'd0;
			in_rsp_valid <= 1'b0;
			in_rsp_write <= 1'b0;
			in_rsp_tag <= 8'd0;
			in_rsp_error <= 1'b0;
		end else begin
			in_rsp_valid <= 1'b0;

			/* Decoupled coalescer payload/counter updates (<= 13 FFs per ln_* slice) */
			if (ln_st_c[0]) begin
				staged_write   <= in_req_write;
				staged_write_c <= in_req_write;
				staged_tag     <= in_req_tag;
			end
			if (ln_st_c[4]) begin
				staged_v <= 1'b1;
				sv_ctl_r <= 5'h1F;
			end else if (ln_w0_c[1]) begin
				staged_v <= 1'b0;
				sv_ctl_r <= 5'd0;
			end
			if (ln_st_c[5]) begin
				sv_line_lo_sel <= 4'hF;
				sv_line_hi_sel <= 4'hF;
			end else if (ln_w0_c[9]) begin
				sv_line_lo_sel <= 4'd0;
				sv_line_hi_sel <= 4'd0;
			end

			if (ln_w0_c[2])
				active_write_b <= sv_ctl_r[2] ? staged_write_c : in_req_write;
			if (ln_w0_c[5])
				active_write_c <= sv_ctl_r[2] ? staged_write_c : in_req_write;
			if (ln_w0_c[12]) begin
				same_page_r    <= (start_line_in[6:0] != 7'h7F);
				len_lt_7_r     <= 1'b1;
			end else if (ln_wm_c[12]) begin
				len_lt_7_r     <= !al7_r[0];
				same_page_r    <= (expected_line_r[6:0] != 7'h7F);
			end
			if (ln_w0_c[13])
				active_len_p1 <= 3'd1;
			else if (ln_wm_c[13])
				active_len_p1 <= next_len_p2;

			if (ln_w0_c[0]) begin
				active_write   <= sv_ctl_r[2] ? staged_write : in_req_write;
				active_len     <= 3'd0;
				al0_r          <= 1'b1;
			end else if (ln_wm_c[0]) begin
				active_len    <= active_len_p1;
				al0_r         <= 1'b0;
			end

			if (ln_w0_c[1] || ln_wm_c[1]) begin
				idle_cnt <= 4'd0;
			end else if (ln_coal_r[1] && !in_req_valid && (idle_cnt != TIMEOUT_LIMIT)) begin
				idle_cnt <= next_idle_cnt;
			end

			if (ln_w0_c[1])
				al7_r <= 3'd0;
			else if (ln_wm_c[1])
				al7_r <= al7_r[0] ? 3'd0 : {3{(active_len_p1 == 3'd6)}};

			case (state)
				S_IDLE: begin
					if (sv_ctl_r[2] || in_req_valid) begin
						state <= S_COALESCE; state_b <= S_COALESCE; state_c <= S_COALESCE;
					end
				end

				S_COALESCE: begin
					if (coal_iss_c) begin
						state <= S_ISSUE_REQ; state_b <= S_ISSUE_REQ; state_c <= S_ISSUE_REQ;
					end
				end

				S_ISSUE_REQ: begin
					if (out_req_valid && out_req_ready) begin
						if (active_write && !al0_r) begin
							state <= S_WRITE_BEATS; state_b <= S_WRITE_BEATS; state_c <= S_WRITE_BEATS;
						end else begin
							state <= S_WAIT_RSP; state_b <= S_WAIT_RSP; state_c <= S_WAIT_RSP;
						end
					end
				end

				S_WRITE_BEATS: begin
					if (out_req_ready && wbeat_last_r) begin
						state <= S_WAIT_RSP; state_b <= S_WAIT_RSP; state_c <= S_WAIT_RSP;
					end
				end

				S_WAIT_RSP: begin
					if (!iw_ctl_r[2] && out_rsp_valid && !out_rsp_write) begin
						if (rbeat_last_r || out_rsp_last) begin
							if (sv_ctl_r[3]) begin
								state <= S_COALESCE; state_b <= S_COALESCE; state_c <= S_COALESCE;
							end else begin
								state <= S_IDLE; state_b <= S_IDLE; state_c <= S_IDLE;
							end
						end
					end else if (iw_ctl_r[3] && out_rsp_valid && out_rsp_write) begin
						if (inflight_len_zero_r) begin
							if (sv_ctl_r[3]) begin
								state <= S_COALESCE; state_b <= S_COALESCE; state_c <= S_COALESCE;
							end else begin
								state <= S_IDLE; state_b <= S_IDLE; state_c <= S_IDLE;
							end
						end else begin
							state <= S_DELIVER_WRSP; state_b <= S_DELIVER_WRSP; state_c <= S_DELIVER_WRSP;
						end
					end
				end

				S_DELIVER_WRSP: begin
					if (wrsp_last_r) begin
						if (sv_ctl_r[4]) begin
							state <= S_COALESCE; state_b <= S_COALESCE; state_c <= S_COALESCE;
						end else begin
							state <= S_IDLE; state_b <= S_IDLE; state_c <= S_IDLE;
						end
					end
				end

				default: begin
					state <= S_IDLE; state_b <= S_IDLE; state_c <= S_IDLE;
				end
			endcase

			case (state_fsm2)
				S_IDLE: begin
					if (sv_ctl_r[2] || in_req_valid) begin
						state_fsm2 <= S_COALESCE; state_d <= S_COALESCE; state_e <= S_COALESCE; state_f <= S_COALESCE; state_g <= S_COALESCE;
					end
				end

				S_COALESCE: begin
					if (coal_iss_b) begin
						state_fsm2 <= S_ISSUE_REQ; state_d <= S_ISSUE_REQ; state_e <= S_ISSUE_REQ; state_f <= S_ISSUE_REQ; state_g <= S_ISSUE_REQ;
					end
				end

				S_ISSUE_REQ: begin
					if (out_req_valid && out_req_ready) begin
						if (active_write_b && !al0_r) begin
							state_fsm2 <= S_WRITE_BEATS; state_d <= S_WRITE_BEATS; state_e <= S_WRITE_BEATS; state_f <= S_WRITE_BEATS; state_g <= S_WRITE_BEATS;
						end else begin
							state_fsm2 <= S_WAIT_RSP; state_d <= S_WAIT_RSP; state_e <= S_WAIT_RSP; state_f <= S_WAIT_RSP; state_g <= S_WAIT_RSP;
						end
					end
				end

				S_WRITE_BEATS: begin
					if (out_req_ready && wbeat_last_r) begin
						state_fsm2 <= S_WAIT_RSP; state_d <= S_WAIT_RSP; state_e <= S_WAIT_RSP; state_f <= S_WAIT_RSP; state_g <= S_WAIT_RSP;
					end
				end

				S_WAIT_RSP: begin
					if (!iw_ctl_r[6] && out_rsp_valid && !out_rsp_write) begin
						if (rbeat_last_r || out_rsp_last) begin
							if (sv_ctl_r[3]) begin
								state_fsm2 <= S_COALESCE; state_d <= S_COALESCE; state_e <= S_COALESCE; state_f <= S_COALESCE; state_g <= S_COALESCE;
							end else begin
								state_fsm2 <= S_IDLE; state_d <= S_IDLE; state_e <= S_IDLE; state_f <= S_IDLE; state_g <= S_IDLE;
							end
						end
					end else if (iw_ctl_r[7] && out_rsp_valid && out_rsp_write) begin
						if (inflight_len_zero_r) begin
							if (sv_ctl_r[3]) begin
								state_fsm2 <= S_COALESCE; state_d <= S_COALESCE; state_e <= S_COALESCE; state_f <= S_COALESCE; state_g <= S_COALESCE;
							end else begin
								state_fsm2 <= S_IDLE; state_d <= S_IDLE; state_e <= S_IDLE; state_f <= S_IDLE; state_g <= S_IDLE;
							end
						end else begin
							state_fsm2 <= S_DELIVER_WRSP; state_d <= S_DELIVER_WRSP; state_e <= S_DELIVER_WRSP; state_f <= S_DELIVER_WRSP; state_g <= S_DELIVER_WRSP;
						end
					end
				end

				S_DELIVER_WRSP: begin
					if (wrsp_last_r) begin
						if (sv_ctl_r[4]) begin
							state_fsm2 <= S_COALESCE; state_d <= S_COALESCE; state_e <= S_COALESCE; state_f <= S_COALESCE; state_g <= S_COALESCE;
						end else begin
							state_fsm2 <= S_IDLE; state_d <= S_IDLE; state_e <= S_IDLE; state_f <= S_IDLE; state_g <= S_IDLE;
						end
					end
				end

				default: begin
					state_fsm2 <= S_IDLE; state_d <= S_IDLE; state_e <= S_IDLE; state_f <= S_IDLE; state_g <= S_IDLE;
				end
			endcase

			case (state_brc)
				S_IDLE: begin
					if (sv_ctl_r[2] || in_req_valid)
						state_brc <= S_COALESCE;
				end

				S_COALESCE: begin
					if (coal_iss_d) begin
						state_brc  <= S_ISSUE_REQ;
						is_iss_a_r <= 1'b1;
						is_iss_g_r <= 1'b1;
					end
				end

				S_ISSUE_REQ: begin
					wbeat_cnt <= 3'd0;
					if (out_req_valid && out_req_ready) begin
						is_iss_a_r <= 1'b0;
						is_iss_g_r <= 1'b0;
						if (active_write_c) begin
							if (al0_r) begin
								state_brc <= S_WAIT_RSP;
							end else begin
								wbeat_cnt      <= 3'd1;
								wbeat_last_r   <= (active_len == 3'd1);
								wbeat_last_c_r <= {2{(active_len == 3'd1)}};
								state_brc      <= S_WRITE_BEATS;
							end
						end else begin
							rbeat_cnt      <= 3'd0;
							rbeat_last_r   <= al0_r;
							rbeat_last_c_r <= {2{al0_r}};
							state_brc      <= S_WAIT_RSP;
						end
					end
				end

				S_WRITE_BEATS: begin
					if (out_req_ready) begin
						if (wbeat_last_r) begin
							state_brc <= S_WAIT_RSP;
						end else begin
							wbeat_cnt      <= next_wbeat;
							wbeat_last_r   <= (next_wbeat == inflight_len);
							wbeat_last_c_r <= {2{(next_wbeat == inflight_len)}};
						end
					end
				end

				S_WAIT_RSP: begin
					if (ln_rd_wait_r && g_rd_beat_c) begin
						if (rbeat_last_r || out_rsp_last) begin
							state_brc <= sv_ctl_r[3] ? S_COALESCE : S_IDLE;
						end else begin
							rbeat_cnt      <= next_rbeat;
							rbeat_last_r   <= (next_rbeat == inflight_len);
							rbeat_last_c_r <= {2{(next_rbeat == inflight_len)}};
						end
					end else if (ln_wr_wait_r && g_wr_done_c) begin
						if (inflight_len_zero_r) begin
							state_brc <= sv_ctl_r[3] ? S_COALESCE : S_IDLE;
						end else begin
							wrsp_cnt      <= 3'd1;
							wrsp_last_r   <= (inflight_len == 3'd1);
							wrsp_last_c_r <= {2{(inflight_len == 3'd1)}};
							state_brc     <= S_DELIVER_WRSP;
						end
					end
				end

				S_DELIVER_WRSP: begin
					if (wrsp_last_r) begin
						state_brc <= sv_ctl_r[4] ? S_COALESCE : S_IDLE;
					end else begin
						wrsp_cnt      <= next_wrsp_idx;
						wrsp_last_r   <= (next_wrsp_idx == inflight_len);
						wrsp_last_c_r <= {2{(next_wrsp_idx == inflight_len)}};
					end
				end

				default: begin
					state_brc <= S_IDLE;
				end
			endcase

			/* Replicated state trackers keeping per-gate fanout <= 14 */
			if (is_iss_a_r)
				out_req_line[13:0] <= active_line[13:0];

			if (state_b == S_ISSUE_REQ)
				out_req_line[LA_W-1:14] <= active_line[LA_W-1:14];

			case (state_c)
				S_ISSUE_REQ: begin
					out_req_valid <= !(out_req_valid && out_req_ready);
					out_req_write <= active_write;
					out_req_len   <= {5'd0, active_len};
				end
				S_WRITE_BEATS: begin
					out_req_valid <= !(out_req_ready && wbeat_last_r);
					out_req_write <= 1'b1;
				end
				default: ;
			endcase

			case (state_d)
				S_ISSUE_REQ: begin
					inflight_len        <= active_len;
					inflight_len_zero_r <= al0_r;
					inflight_write      <= active_write_b;
					out_req_tag         <= active_tags[0];
				end
				S_WRITE_BEATS: begin
					out_req_tag <= inflight_tags[wbeat_cnt];
				end
				default: ;
			endcase

			case (state_e)
				S_WAIT_RSP: begin
					if (!iw_ctl_r[0]) begin
						if (out_rsp_valid && !out_rsp_write) begin
							in_rsp_valid <= 1'b1;
							in_rsp_write <= 1'b0;
							in_rsp_error <= out_rsp_error;
						end
					end else if (iw_ctl_r[1]) begin
						if (out_rsp_valid && out_rsp_write) begin
							in_rsp_valid <= 1'b1;
							in_rsp_write <= 1'b1;
							in_rsp_error <= out_rsp_error;
						end
					end
				end
				S_DELIVER_WRSP: begin
					in_rsp_valid <= 1'b1;
					in_rsp_write <= 1'b1;
					in_rsp_error <= 1'b0;
				end
				default: ;
			endcase

			case (state_f)
				S_WAIT_RSP: begin
					if (!iw_ctl_r[4] && out_rsp_valid && !out_rsp_write)
						in_rsp_tag[3:0] <= inflight_tags[rbeat_cnt][3:0];
					else if (iw_ctl_r[5] && out_rsp_valid && out_rsp_write)
						in_rsp_tag[3:0] <= inflight_tags[0][3:0];
				end
				S_DELIVER_WRSP: begin
					in_rsp_tag[3:0] <= inflight_tags[wrsp_cnt][3:0];
				end
				default: ;
			endcase

			case (state_g)
				S_WAIT_RSP: begin
					if (!iw_ctl_r[8] && out_rsp_valid && !out_rsp_write)
						in_rsp_tag[7:4] <= inflight_tags[rbeat_cnt][7:4];
					else if (iw_ctl_r[9] && out_rsp_valid && out_rsp_write)
						in_rsp_tag[7:4] <= inflight_tags[0][7:4];
				end
				S_DELIVER_WRSP: begin
					in_rsp_tag[7:4] <= inflight_tags[wrsp_cnt][7:4];
				end
				default: ;
			endcase

			if (is_iss_g_r)
				iw_ctl_r <= {10{active_write_c}};
		end
	end

	wire unused_co = &{1'b0, exp_co, coal_pg_co, idle_co, wbeat_co, rbeat_co, wrsp_co, out_rsp_tag, len_co, can_merge,
		staged_v, inflight_write, sp_fsm_r, ln_iw_r, is_same_dir, is_consec,
		ln_end_idle_r[2:1], ln_end_sv_r[2:1], eq2_f,
		c_exp_line_r[0], start_line_in, c_al7_prev_r};
endmodule

`default_nettype wire
