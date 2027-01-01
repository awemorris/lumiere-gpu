/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_tex_ret: the return half of atg_su_tex: a FIFO of the records of
 * the lane groups sent to the TU (rq_*, pushed by the send half when it
 * takes a group) and, for the oldest record, the gathering of its returned
 * quads and the long beats to atg_su_wb.
 *
 * The TU answers in request order, so the returned quads (tr_*) belong to
 * the oldest record, one per set bit of its quad mask, in increasing quad
 * order.  When all are in, the group's results go out: rd, rd+1, rd+2,
 * rd+3 (R, G, B, A of each lane; texsz: rd only, word 0 of each lane), each
 * beat with the record's EXEC lanes, l_wr 1, class t, l_last on the last
 * beat of a record with rq_last.  A record without quads (no EXEC lane)
 * writes its beats at once (no lanes).
 *
 * States: HEAD →(a record)→ GATHER (quad q) →(all in)→ BEAT (c) →(last
 * beat taken)→ HEAD.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_tex_fifo #(
	parameter W = 8,
	parameter DEPTH_LOG2 = 2
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire in_valid,
	output wire in_ready,
	input wire [W-1:0] in_data,
	output wire out_valid,
	input wire out_ready,
	output wire [W-1:0] out_data,
	output wire [DEPTH_LOG2:0] count
);
	reg [DEPTH_LOG2:0] wp;
	reg [DEPTH_LOG2:0] rp;

	wire [DEPTH_LOG2:0] used;
	wire unused_used_bo;
	am_sub #(.W(DEPTH_LOG2 + 1)) u_used (
		.a(wp), .b(rp), .bi(1'b0), .d(used), .bo(unused_used_bo)
	);
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg r_in_ready;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg r_in_ready_ext;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg r_valid;
	wire push = in_valid && r_in_ready;
	wire pop = r_valid && out_ready;

	wire [DEPTH_LOG2:0] wp_next;
	wire unused_wp_co;
	am_add #(.W(DEPTH_LOG2 + 1)) u_wp (
		.a(wp), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1), .s(wp_next), .co(unused_wp_co)
	);

	wire [DEPTH_LOG2:0] rp_next;
	wire unused_rp_co;
	am_add #(.W(DEPTH_LOG2 + 1)) u_rp (
		.a(rp), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1), .s(rp_next), .co(unused_rp_co)
	);

	wire will_empty = (rp_next == wp);
	wire will_full  = (wp_next[DEPTH_LOG2-1:0] == rp[DEPTH_LOG2-1:0]) && (wp_next[DEPTH_LOG2] != rp[DEPTH_LOG2]);
	assign count = used;
	assign in_ready = r_in_ready_ext;
	assign out_valid = r_valid;

	localparam N_TF_SL = (W + 3) / 4;
	genvar gtf, gtf_b;
	generate
	for (gtf = 0; gtf < N_TF_SL; gtf = gtf + 1) begin : g_tf_sl
		localparam TF_W = (gtf * 4 + 4 <= W) ? 4 : (W - gtf * 4);
		(* ram_style = "distributed" *) reg [TF_W-1:0] mem_sl [0:(1 << DEPTH_LOG2) - 1];
		wire push_s;
		wire [DEPTH_LOG2-1:0] wp_s;
		wire [DEPTH_LOG2-1:0] rp_s;
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'b10)) u_tpush (.I0(push), .O(push_s));
		for (gtf_b = 0; gtf_b < DEPTH_LOG2; gtf_b = gtf_b + 1) begin : g_tp_b
			LUT1 #(.INIT(2'b10)) u_twp (.I0(wp[gtf_b]), .O(wp_s[gtf_b]));
			LUT1 #(.INIT(2'b10)) u_trp (.I0(rp[gtf_b]), .O(rp_s[gtf_b]));
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		assign push_s = push;
		for (gtf_b = 0; gtf_b < DEPTH_LOG2; gtf_b = gtf_b + 1) begin : g_tp_b
			assign wp_s[gtf_b] = wp[gtf_b];
			assign rp_s[gtf_b] = rp[gtf_b];
		end
`else
		assign push_s = push;
		assign wp_s   = wp[DEPTH_LOG2-1:0];
		assign rp_s   = rp[DEPTH_LOG2-1:0];
`endif
`ifndef SYNTH_KINTEX_ULTRASCALE
		
`endif
		wire [TF_W-1:0] wd_s = in_data[gtf*4 +: TF_W];
		always @(posedge clk)
			if (push_s)
				mem_sl[wp_s] <= wd_s;
		assign out_data[gtf*4 +: TF_W] = mem_sl[rp_s];
	end
	endgenerate

	wire rst_p = !rst_n;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wp <= {(DEPTH_LOG2 + 1){1'b0}};
			rp <= {(DEPTH_LOG2 + 1){1'b0}};
			r_valid <= 1'b0;
			r_in_ready <= 1'b1;
			r_in_ready_ext <= 1'b1;
		end else if (flush) begin
			wp <= {(DEPTH_LOG2 + 1){1'b0}};
			rp <= {(DEPTH_LOG2 + 1){1'b0}};
			r_valid <= 1'b0;
			r_in_ready <= 1'b1;
			r_in_ready_ext <= 1'b1;
		end else begin
			if (push)
				wp <= wp_next;
			if (pop)
				rp <= rp_next;
			case ({push, pop})
			2'b10: begin
				r_valid <= 1'b1;
				r_in_ready <= !will_full;
				r_in_ready_ext <= !will_full;
			end
			2'b01: begin
				r_valid <= !will_empty;
				r_in_ready <= 1'b1;
				r_in_ready_ext <= 1'b1;
			end
			default: ;
			endcase
		end
	end
endmodule

module atg_su_tex_ret #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter GRP_W = 2,	/* log2(32/NPHYS) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES) */
	parameter ENABLE_NON_UNIFORM_TEX_IDX = 0
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	output wire ret_busy,
	/* Records from the send half (one per lane group) */
	input wire rq_valid,
	output wire rq_ready,
	input wire [WARP_W-1:0] rq_warp,
	input wire [GRP_W-1:0] rq_grp,
	input wire [6:0] rq_rd,
	input wire [SBE_W:0] rq_sbe,
	input wire rq_last,
	input wire rq_sz,
	input wire [NPHYS/4-1:0] rq_qmask,
	input wire [NPHYS-1:0] rq_vlanes,
	input wire [NPHYS-1:0] rq_lanes,
	/* Sub-beat mask stream for non-uniform texture indexing (one per TU tx) */
	input wire sb_valid,
	output wire sb_ready,
	input wire [3:0] sb_mask,
	input wire sb_last,
	/* Returned quads from the TU */
	input wire tr_valid,
	output wire tr_ready,
	input wire [511:0] tr_data,
	/* Long result to atg_su_wb */
	output wire l_valid,
	input wire l_ready,
	output wire [WARP_W-1:0] l_warp,
	output wire [GRP_W-1:0] l_grp,
	output wire [6:0] l_rd,
	output reg [NPHYS*32-1:0] l_data,
	output wire [NPHYS-1:0] l_lanes,
	output wire l_wr,
	output wire l_last,
	output wire [SBE_W:0] l_sbe,
	output wire [2:0] l_cls
);
`include "atg_su_uop.vh"

	localparam NQ = NPHYS / 4;
	localparam QW = NQ > 1 ? $clog2(NQ) : 1;
	localparam RW = WARP_W + GRP_W + 7 + SBE_W + 1 + 2 + NQ + 2*NPHYS;
	localparam [1:0] HEAD = 2'd0, GATHER = 2'd1, BEAT = 2'd2;

	wire f_valid;
	wire [2:0] f_count;
	wire [RW-1:0] f_data;
	(* fsm_encoding = "none" *) reg [1:0] st;
	reg [QW-1:0] q;
	reg [1:0] c;
	reg [WARP_W-1:0] warp;
	reg [GRP_W-1:0] grp;
	reg [6:0] rd;
	reg [SBE_W:0] sbe;
	reg last, sz;
	reg [NQ-1:0] qm;
	reg [NPHYS-1:0] vlanes;
	reg [NPHYS-1:0] lanes;

	atg_su_tex_fifo #(.W(RW), .DEPTH_LOG2(2)) fifo (
		.clk(clk), .rst_n(rst_n), .flush(sess_abort),
		.in_valid(rq_valid && !sess_abort), .in_ready(rq_ready),
		.in_data({rq_warp, rq_grp, rq_rd, rq_sbe, rq_last, rq_sz, rq_qmask, rq_vlanes, rq_lanes}),
		.out_valid(f_valid), .out_ready(!sess_abort && (st == HEAD)), .out_data(f_data), .count(f_count)
	);

	wire sb_out_valid;
	wire [3:0] sb_out_mask;
	wire sb_out_last;
	wire sb_pop = !sess_abort && (st == GATHER) && qm[q] && tr_valid && sb_out_valid;
	generate
		if (ENABLE_NON_UNIFORM_TEX_IDX != 0) begin : g_sb_fifo
			wire [5:0] sb_cnt;
			wire       sb_fifo_rdy_unused;
			wire [4:0] sb_out_data;
			reg        sb_valid_r;
			reg [3:0]  sb_mask_r;
			reg        sb_last_r;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					sb_valid_r <= 1'b0;
					sb_mask_r  <= 4'd0;
					sb_last_r  <= 1'b0;
				end else if (sess_abort) begin
					sb_valid_r <= 1'b0;
				end else begin
					sb_valid_r <= sb_valid;
					if (sb_valid) begin
						sb_mask_r <= sb_mask;
						sb_last_r <= sb_last;
					end
				end
			end
			atg_su_tex_fifo #(.W(5), .DEPTH_LOG2(5)) sb_fifo (
				.clk(clk), .rst_n(rst_n), .flush(sess_abort),
				.in_valid(sb_valid_r && !sess_abort), .in_ready(sb_fifo_rdy_unused),
				.in_data({sb_mask_r, sb_last_r}),
				.out_valid(sb_out_valid), .out_ready(sb_pop),
				.out_data(sb_out_data), .count(sb_cnt)
			);
			assign sb_ready    = (sb_cnt < 6'd30);
			assign sb_out_mask = sb_out_data[4:1];
			assign sb_out_last = sb_out_data[0];
			wire unused_sb_cnt = &{1'b0, sb_fifo_rdy_unused};
		end else begin : g_no_sb_fifo
			assign sb_ready     = 1'b1;
			assign sb_out_valid = 1'b1;
			assign sb_out_mask  = 4'hF;
			assign sb_out_last  = 1'b1;
			wire unused_sb_in = &{1'b0, sb_valid, sb_mask, sb_last, sb_pop};
		end
	endgenerate

	wire q_end = {{(32 - QW){1'b0}}, q} == NQ - 1;
	assign tr_ready = sess_abort ? 1'b1 : ((st == GATHER) && qm[q] && sb_out_valid);
	wire gather_we = !sess_abort && (st == GATHER) && qm[q] && tr_valid && sb_out_valid;
	wire gather_q_adv = !qm[q] || (tr_valid && sb_out_valid && sb_out_last);
	reg [1:0] c_rep [0:NPHYS-1];
	assign ret_busy = (st != HEAD) || f_valid;

	/* Beat c: channel c of each lane (lane 4*gq + glq: quad gq, lane glq),
	 * stored in per-lane/half registers so each CE/mux net drives <= 16 bits. */
	wire [NPHYS*32-1:0] l_data_w;
	genvar gq, glq, gh;
	generate
	for (gq = 0; gq < NQ; gq = gq + 1) begin : g_bufq_quad
		wire bufq_we_raw = gather_we && (q == gq[QW-1:0]);
		wire [3:0] bufq_we_lane;
		genvar glb;
		for (glb = 0; glb < 4; glb = glb + 1) begin : g_bwe_l
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'b10)) u_buf_lane (.I0(bufq_we_raw && sb_out_mask[glb]), .O(bufq_we_lane[glb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign bufq_we_lane[glb] = bufq_we_raw && sb_out_mask[glb];
`else
			assign bufq_we_lane[glb] = bufq_we_raw && sb_out_mask[glb];
`endif
		end
		for (glq = 0; glq < 4; glq = glq + 1) begin : g_bufq_lane
			for (gh = 0; gh < 2; gh = gh + 1) begin : g_bufq_half
				localparam L_IDX = gq * 4 + glq;
				localparam TR_BASE = glq * 128 + gh * 16;
				wire bufq_we_0, bufq_we_1, bufq_we_2, bufq_we_3;
`ifdef SYNTH_KINTEX7
				LUT1 #(.INIT(2'b10)) u_buf_bwe0 (.I0(bufq_we_lane[glq]), .O(bufq_we_0));
				LUT1 #(.INIT(2'b10)) u_buf_bwe1 (.I0(bufq_we_lane[glq]), .O(bufq_we_1));
				LUT1 #(.INIT(2'b10)) u_buf_bwe2 (.I0(bufq_we_lane[glq]), .O(bufq_we_2));
				LUT1 #(.INIT(2'b10)) u_buf_bwe3 (.I0(bufq_we_lane[glq]), .O(bufq_we_3));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign bufq_we_0 = bufq_we_lane[glq];
				assign bufq_we_1 = bufq_we_lane[glq];
				assign bufq_we_2 = bufq_we_lane[glq];
				assign bufq_we_3 = bufq_we_lane[glq];
`else
				assign bufq_we_0 = bufq_we_lane[glq];
				assign bufq_we_1 = bufq_we_lane[glq];
				assign bufq_we_2 = bufq_we_lane[glq];
				assign bufq_we_3 = bufq_we_lane[glq];
`endif
`ifndef SYNTH_KINTEX_ULTRASCALE
				
`endif
				wire [1:0] c_sl = c;
				(* shreg_extract = "no" *) reg [15:0] b_c0, b_c1, b_c2, b_c3;
				always @(posedge clk) begin
					if (bufq_we_0) b_c0 <= tr_data[TR_BASE + 0*32 +: 16];
					if (bufq_we_1) b_c1 <= tr_data[TR_BASE + 1*32 +: 16];
					if (bufq_we_2) b_c2 <= tr_data[TR_BASE + 2*32 +: 16];
					if (bufq_we_3) b_c3 <= tr_data[TR_BASE + 3*32 +: 16];
				end
`ifdef SYNTH_KINTEX7
				assign l_data_w[L_IDX*32 + gh*16 +: 16] = vlanes[L_IDX] ? (
					(c_sl == 2'd0) ? b_c0 :
					(c_sl == 2'd1) ? b_c1 :
					(c_sl == 2'd2) ? b_c2 : b_c3) : 16'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
				assign l_data_w[L_IDX*32 + gh*16 +: 16] = vlanes[L_IDX] ? (
					(c_sl == 2'd0) ? b_c0 :
					(c_sl == 2'd1) ? b_c1 :
					(c_sl == 2'd2) ? b_c2 : b_c3) : 16'd0;
`else
				wire unused_c_sl = &{1'b0, c_sl};
				genvar gnib;
				for (gnib = 0; gnib < 4; gnib = gnib + 1) begin : g_c_nib
					localparam integer N_OFF = gnib * 4;
					wire [1:0] c_nib = c_rep[L_IDX];
					assign l_data_w[L_IDX*32 + gh*16 + N_OFF +: 4] = vlanes[L_IDX] ? (
						(c_nib == 2'd0) ? b_c0[N_OFF +: 4] :
						(c_nib == 2'd1) ? b_c1[N_OFF +: 4] :
						(c_nib == 2'd2) ? b_c2[N_OFF +: 4] : b_c3[N_OFF +: 4]) : 4'd0;
				end
`endif
			end
		end
	end
	endgenerate
	always @(*) l_data = l_data_w;

	/* The beat's register rd + c, the next beat and the next quad. */
	wire [6:0] rd_c;
	wire [1:0] c_next;
	wire [QW-1:0] q_next;
	wire rc_co_unused, cn_co_unused, qn_co_unused;
	am_add #(.W(7)) u_rd (.a(rd), .b({5'd0, c}), .ci(1'b0), .s(rd_c), .co(rc_co_unused));
	am_add #(.W(2)) u_c (.a(c), .b(2'd0), .ci(1'b1), .s(c_next), .co(cn_co_unused));
	am_add #(.W(QW)) u_q (.a(q), .b({QW{1'b0}}), .ci(1'b1), .s(q_next), .co(qn_co_unused));

	assign l_valid = !sess_abort && (st == BEAT);
	assign l_warp = warp;
	assign l_grp = grp;
	assign l_rd = rd_c;
	assign l_lanes = lanes;
	assign l_wr = 1'b1;
	assign l_last = last && (sz || c == 2'd3);
	assign l_sbe = sbe;
	assign l_cls = ATG_CLS_T;

	wire rst_p = !rst_n;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire head_take_a = !rst_p && (st == HEAD) && f_valid;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire head_take_b = !rst_p && (st == HEAD) && f_valid;
	integer kcr;
	wire beat_adv_raw = (st == BEAT) && l_ready;
	wire beat_adv_g0  = beat_adv_raw;
	wire beat_adv_g1  = beat_adv_raw;
	wire beat_adv_g2  = beat_adv_raw;
	wire head_go_raw  = (st == HEAD) && f_valid;
	wire head_go_g0   = head_go_raw;
	wire head_go_g1   = head_go_raw;
	wire head_go_g2   = head_go_raw;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			for (kcr = 0; kcr < NPHYS; kcr = kcr + 1)
				c_rep[kcr] <= 2'd0;
			st <= HEAD;
			q <= {QW{1'b0}};
			c <= 2'd0;
			warp <= {WARP_W{1'b0}};
			grp <= {GRP_W{1'b0}};
			rd <= 7'd0;
			sbe <= {(SBE_W+1){1'b0}};
			last <= 1'b0;
			sz <= 1'b0;
			qm <= {NQ{1'b0}};
			vlanes <= {NPHYS{1'b0}};
			lanes <= {NPHYS{1'b0}};
		end else if (sess_abort) begin
			for (kcr = 0; kcr < NPHYS; kcr = kcr + 1)
				c_rep[kcr] <= 2'd0;
			st <= HEAD;
			q <= {QW{1'b0}};
			c <= 2'd0;
			qm <= {NQ{1'b0}};
			vlanes <= {NPHYS{1'b0}};
			lanes <= {NPHYS{1'b0}};
		end else begin
			if (head_take_a) begin
				{warp, grp, rd, sbe} <= f_data[RW-1 : 2 + NQ + 2*NPHYS];
			end
			if (head_take_b) begin
				{last, sz, qm, vlanes, lanes} <= f_data[2 + NQ + 2*NPHYS - 1 : 0];
			end
			case (st)
`ifdef SYNTH_KINTEX7
			HEAD: if (f_valid) begin
				q <= {QW{1'b0}};
				c <= 2'd0;
				for (kcr = 0; kcr < NPHYS; kcr = kcr + 1)
					c_rep[kcr] <= 2'd0;
				st <= f_data[2*NPHYS +: NQ] == {NQ{1'b0}} ? BEAT : GATHER;
			end
			GATHER: if (gather_q_adv) begin
				q <= q_next;
				if (q_end)
					st <= BEAT;
			end
			BEAT: if (l_ready) begin
				c <= c_next;
				for (kcr = 0; kcr < NPHYS; kcr = kcr + 1)
					c_rep[kcr] <= c_next;
				if (sz || c == 2'd3)
					st <= HEAD;
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			HEAD: if (f_valid) begin
				q <= {QW{1'b0}};
				c <= 2'd0;
				for (kcr = 0; kcr < NPHYS; kcr = kcr + 1)
					c_rep[kcr] <= 2'd0;
				st <= f_data[2*NPHYS +: NQ] == {NQ{1'b0}} ? BEAT : GATHER;
			end
			GATHER: if (gather_q_adv) begin
				q <= q_next;
				if (q_end)
					st <= BEAT;
			end
			BEAT: if (l_ready) begin
				c <= c_next;
				for (kcr = 0; kcr < NPHYS; kcr = kcr + 1)
					c_rep[kcr] <= c_next;
				if (sz || c == 2'd3)
					st <= HEAD;
			end
`else
			HEAD: if (f_valid) begin
				q <= {QW{1'b0}};
				st <= f_data[2*NPHYS +: NQ] == {NQ{1'b0}} ? BEAT : GATHER;
			end
			GATHER: if (gather_q_adv) begin
				q <= q_next;
				if (q_end)
					st <= BEAT;
			end
			BEAT: if (beat_adv_g0) begin
				if (sz || c == 2'd3)
					st <= HEAD;
			end
`endif
			default: st <= HEAD;
			endcase
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			if (head_go_g0)
				c <= 2'd0;
			else if (beat_adv_g0)
				c <= c_next;
			for (kcr = 0; kcr < NPHYS; kcr = kcr + 1) begin
				if ((kcr < 4 ? head_go_g1 : head_go_g2))
					c_rep[kcr] <= 2'd0;
				else if ((kcr < 4 ? beat_adv_g1 : beat_adv_g2))
					c_rep[kcr] <= c_next;
			end
`endif
		end
	end

	wire unused_ok = &{1'b0, f_count};
endmodule

`default_nettype wire
