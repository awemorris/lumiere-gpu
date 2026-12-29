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
	output wire [68*WARP_W-1:0] d_warp_rep,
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

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	wire rst_p = !rst_n;

	reg [NWARPS-1:0] frag, ended;
	reg [NWARPS*16-1:0] seq;
	reg [1:0] st;
	reg vx_v;	/* a vertex/compute warp's release, this cycle */
	reg [WARP_W-1:0] vx_w;

	/* Pre-latched in S_FIRST for the draining warp (valid throughout S_DRAIN) */
	reg [7:0] rtw_r;
	reg [2:0] low_rtw_r;
	reg       nocol_r;
	reg [7:1] q_nz_r;
	reg       d_lastb_r;
	reg qlast_r;

	/* 4-copy timing replicas for d_warp and d_q fanout groups */
	reg [4*WARP_W-1:0] d_warp_rep4;
	reg [4*3-1:0]      d_q_rep4;
	genvar grep;
	generate
		for (grep = 0; grep < 68; grep = grep + 1) begin : g_dwrep_map
			assign d_warp_rep[grep*WARP_W +: WARP_W] = d_warp_rep4[(grep % 4)*WARP_W +: WARP_W];
		end
		for (grep = 0; grep < 172; grep = grep + 1) begin : g_dqrep_map
			assign d_q_rep[grep*3 +: 3] = d_q_rep4[(grep % 4)*3 +: 3];
		end
	endgenerate

	/* the attachments above and below the beat's (using registered rtw_r) */
	reg [7:0] above_m, below_m;
	integer ab;
	always @(*)
		for (ab = 0; ab < 8; ab = ab + 1) begin
			above_m[ab] = ab > d_rt;
			below_m[ab] = ab < d_rt;
		end
	wire [7:0] above = rtw_r & above_m;
	wire [7:0] below = rtw_r & below_m;
	wire [2:0] dq1 = {d_q[2] ^ (&d_q[1:0]), d_q[1] ^ d_q[0], ~d_q[0]};

	wire [7:1] q_nz = {
		|d_cov[31:28], |d_cov[27:24], |d_cov[23:20], |d_cov[19:16],
		|d_cov[15:12], |d_cov[11:8],  |d_cov[7:4]
	};
	wire qlast_lo = (dq1[1:0] == 2'd0) ? !q_nz_r[1] :
	                                    (dq1[1:0] == 2'd1) ? !q_nz_r[2] :
	                                    (dq1[1:0] == 2'd2) ? !q_nz_r[3] : !q_nz_r[4];
	wire qlast_hi = (dq1[1:0] == 2'd0) ? !q_nz_r[5] :
	                                    (dq1[1:0] == 2'd1) ? !q_nz_r[6] :
	                                    (dq1[1:0] == 2'd2) ? !q_nz_r[7] : 1'b1;
	wire qlast_next = dq1[2] ? qlast_hi : qlast_lo;
	wire qlast = qlast_r;

	wire above_lo_nz = |above[3:1];
	wire d_lastb_w   = d_lastb_r;

	wire [2:0] low_above = {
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

	assign ex_valid = !sess_abort && (st == S_DRAIN);
	assign ex_seq = seq[d_warp_rep4[3*WARP_W +: WARP_W]*16 +: 16];
	assign ex_last = d_lastb_w && qlast;
	assign xr_valid = !sess_abort && (vx_v || st == S_RET);
	assign xr_warp = vx_v ? vx_w : d_warp;

	wire warp_ce = (st == S_IDLE) && cand_v;
	wire q_ce    = (st == S_DRAIN) && ex_ready && d_lastb_w && !qlast;

	integer sqi, wri;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			frag <= {NWARPS{1'b0}};
			ended <= {NWARPS{1'b0}};
			seq <= {(NWARPS*16){1'b0}};
			seq_eq_r <= {NWARPS{1'b0}};
			st <= S_IDLE;
			vx_v <= 1'b0;
			vx_w <= {WARP_W{1'b0}};
			d_warp <= {WARP_W{1'b0}};
			d_warp_rep4 <= {(4*WARP_W){1'b0}};
			d_q <= 3'd0;
			d_q_rep4 <= 12'd0;
			qlast_r <= 1'b1;
			d_rt <= 3'd0;
			rtw_r <= 8'd0;
			low_rtw_r <= 3'd0;
			nocol_r <= 1'b1;
			q_nz_r <= 7'd0;
			d_lastb_r <= 1'b1;
		end else if (sess_abort) begin
			frag <= {NWARPS{1'b0}};
			ended <= {NWARPS{1'b0}};
			seq_eq_r <= {NWARPS{1'b0}};
			st <= S_IDLE;
			vx_v <= 1'b0;
		end else begin
			for (sqi = 0; sqi < NWARPS; sqi = sqi + 1)
				seq_eq_r[sqi] <= (st == S_IDLE || st == S_RET) && (seq[sqi*16 +: 16] == ex_next);
			vx_v <= wc_end && !frag[wc_warp];
			vx_w <= wc_warp;
			if (wc_end && frag[wc_warp])
				ended[wc_warp] <= 1'b1;
			if (fl_go) begin
				frag[fl_slot] <= 1'b1;
				ended[fl_slot] <= 1'b0;
				seq[fl_slot*16 +: 16] <= fl_seq;
			end
			if (st == S_FIRST) begin
				rtw_r <= d_rtw;
				low_rtw_r <= d_rtw_fl;
				nocol_r <= (d_rtw == 8'd0);
				q_nz_r <= q_nz;
				d_rt <= d_rtw_fl;
				d_lastb_r <= d_rtw_amo;
				qlast_r <= !q_nz[1];
			end
			case (st)
			S_IDLE: begin
				if (warp_ce) begin
					d_warp <= cand;
					d_q <= 3'd0;
					st <= S_FIRST;
				end
			end
			S_FIRST: begin
				st <= S_DRAIN;
			end
			S_DRAIN:
				if (ex_ready) begin
					if (!d_lastb_w) begin
						d_rt <= low_above;
						d_lastb_r <= at_most_one_8(above);
					end else if (qlast) begin
						st <= S_RET;
					end else begin
						d_q <= dq1;
						qlast_r <= qlast_next;
						d_rt <= low_rtw_r;
						d_lastb_r <= at_most_one_8(rtw_r);
					end
				end
			default:	/* S_RET: the release (after a vertex warp's of this cycle) */
				if (!vx_v) begin
					frag[d_warp] <= 1'b0;
					ended[d_warp] <= 1'b0;
					st <= S_IDLE;
				end
			endcase
			for (wri = 0; wri < 4; wri = wri + 1) begin
				if (warp_ce) begin
					d_warp_rep4[wri*WARP_W +: WARP_W] <= cand;
					d_q_rep4[wri*3 +: 3] <= 3'd0;
				end else if (q_ce) begin
					d_q_rep4[wri*3 +: 3] <= dq1;
				end
			end
		end
	end
endmodule

`default_nettype wire
