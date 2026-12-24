/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_order: ROP ordering (design §3.8): retires fragment quads in
 * sequence-number order from SU 0's exports and the RX's direct quads;
 * tells the SU which sequence it waits for.  The SU's quads come as beats
 * (one per colour attachment, CAPS[30]); a warp's beats pass in order and
 * its number retires with ex_last.
 *
 * Two counters (spec/gpu/rop/atg_rop_order.md).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop_order (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* Fragment output of SU 0 (atg_su ex_*) */
	input wire ex_valid,
	output wire ex_ready,
	input wire [15:0] ex_seq,
	input wire [31:0] ex_xy,
	input wire [3:0] ex_mask,
	input wire [511:0] ex_color,
	input wire [511:0] ex_color1,
	input wire [127:0] ex_depth,
	input wire ex_last,
	output wire [15:0] ex_next,
	input wire [166:0] ex_aux,	/* {layer[11:0], rt[2:0], qlast, qfirst, nocol, front, d_s, zexp, smask} */
	/* Direct fragments to the ROP (no SU: DEBUG_COLOR) */
	input wire dx_valid,
	output wire dx_ready,
	input wire [15:0] dx_seq,
	input wire [31:0] dx_xy,
	input wire [3:0] dx_mask,
	input wire [127:0] dx_depth,
	input wire dx_last,
	/* Issued sequence numbers (atg_rx ord_*) */
	input wire ord_valid,
	input wire [15:0] ord_seq,
	/* To atg_rop_ds */
	output wire q_valid,
	input wire q_ready,
	output wire [31:0] q_xy,
	output wire [3:0] q_mask,
	output wire [511:0] q_color,
	output wire [511:0] q_color1,
	output wire [127:0] q_depth,
	output wire q_dbg,
	output wire [166:0] q_aux,
	output wire busy
);
	/* spec/gpu/rop/atg_rop_order.md */
	reg [15:0] next;	/* the oldest unretired number */
	reg [15:0] issued;	/* numbers issued so far */

	/* Pure-LUT 16-bit equality (3 bits per LUT6 -> 6 slices -> 1 LUT6 combine, 0 CARRY4s) */
	(* keep = "true" *) wire [5:0] ex_eq3;
	assign ex_eq3[0] = (ex_seq[2:0]   == next[2:0]);
	assign ex_eq3[1] = (ex_seq[5:3]   == next[5:3]);
	assign ex_eq3[2] = (ex_seq[8:6]   == next[8:6]);
	assign ex_eq3[3] = (ex_seq[11:9]  == next[11:9]);
	assign ex_eq3[4] = (ex_seq[14:12] == next[14:12]);
	assign ex_eq3[5] = (ex_seq[15]    == next[15]) && ex_valid;
	(* keep = "true" *) wire ex_ok = &ex_eq3;

	(* keep = "true" *) wire [5:0] dx_eq3;
	assign dx_eq3[0] = (dx_seq[2:0]   == next[2:0]);
	assign dx_eq3[1] = (dx_seq[5:3]   == next[5:3]);
	assign dx_eq3[2] = (dx_seq[8:6]   == next[8:6]);
	assign dx_eq3[3] = (dx_seq[11:9]  == next[11:9]);
	assign dx_eq3[4] = (dx_seq[14:12] == next[14:12]);
	assign dx_eq3[5] = (dx_seq[15]    == next[15]) && dx_valid;
	(* keep = "true" *) wire dx_ok = &dx_eq3;

	(* keep = "true" *) wire [3:0] busy_eq4;
	assign busy_eq4[0] = (issued[3:0]   == next[3:0]);
	assign busy_eq4[1] = (issued[7:4]   == next[7:4]);
	assign busy_eq4[2] = (issued[11:8]  == next[11:8]);
	assign busy_eq4[3] = (issued[15:12] == next[15:12]);

	/* 2-level registered sess_abort tree (0 feedthrough, every net FO <= 10) */
	(* keep = "true", dont_touch = "true" *) reg [3:0] r_sa_l1;
	(* keep = "true", dont_touch = "true" *) reg r_sa_qout, r_sa_ex_rdy, r_sa_dx_rdy, r_sa_skid;
	(* keep = "true", dont_touch = "true" *) reg [1:0] r_sa_next, r_sa_iss;
	(* keep = "true", dont_touch = "true" *) reg r_sa_ctl, r_sa_grp_e, r_sa_grp_d;
	(* keep = "true", dont_touch = "true" *) reg [5:0] r_sa_ok;
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_sa_col;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_sa_l1     <= 4'd0;
			r_sa_qout   <= 1'b0;
			r_sa_ex_rdy <= 1'b0;
			r_sa_dx_rdy <= 1'b0;
			r_sa_skid   <= 1'b0;
			r_sa_next   <= 2'd0;
			r_sa_iss    <= 2'd0;
			r_sa_ctl    <= 1'b0;
			r_sa_grp_e  <= 1'b0;
			r_sa_grp_d  <= 1'b0;
			r_sa_ok     <= 6'd0;
			r_sa_col    <= 8'd0;
		end else begin
			r_sa_l1     <= {4{sess_abort}};
			r_sa_qout   <= sess_abort || r_sa_l1[0];
			r_sa_ex_rdy <= sess_abort || r_sa_l1[0];
			r_sa_dx_rdy <= sess_abort || r_sa_l1[0];
			r_sa_skid   <= sess_abort || r_sa_l1[0];
			r_sa_next   <= {2{r_sa_l1[0]}};
			r_sa_iss    <= {2{r_sa_l1[0]}};
			r_sa_ctl    <= r_sa_l1[1];
			r_sa_grp_e  <= r_sa_l1[1];
			r_sa_grp_d  <= r_sa_l1[1];
			r_sa_ok     <= {6{r_sa_l1[2]}};
			r_sa_col    <= {8{r_sa_l1[3]}};
		end
	end

	wire q_skid_out_valid;
	assign q_valid = q_skid_out_valid && !r_sa_qout;
	assign busy = !(&busy_eq4) || q_skid_out_valid;

	assign ex_next = next;

	reg r_ex_ready, r_dx_ready;
	(* keep = "true", dont_touch = "true" *) reg r_ex_ready_port;
	(* keep = "true", dont_touch = "true" *) reg [8:0] next0_rep;
	(* keep = "true", dont_touch = "true" *) reg [8:0] r_ex_ready_grp, r_dx_ready_grp;
	(* keep = "true", dont_touch = "true" *) reg [41:0] r_ex_ready_ok;
	(* keep = "true", dont_touch = "true" *) reg [63:0] r_ex_ready_col;
	assign ex_ready = r_ex_ready_port && !r_sa_ex_rdy;
	wire [8:0] ex_ok_rep;
	genvar go_g;
	generate
	for (go_g = 0; go_g < 9; go_g = go_g + 1) begin : g_ex_ok_rep
		assign ex_ok_rep[go_g] = (&ex_eq3[5:1]) && (ex_seq[2:0] == {next[2:1], next0_rep[go_g]});
	end
	endgenerate
	assign dx_ready = r_dx_ready && !r_sa_dx_rdy;

	wire ex_take = r_ex_ready && !r_sa_ex_rdy && ex_valid;
	wire dx_take = r_dx_ready && !r_sa_dx_rdy && dx_valid;
	wire q_in_valid = (ex_take || dx_take) && !r_sa_skid;
	wire q_skid_in_ready;
	wire [31:0] q_in_xy;
	wire [3:0] q_in_mask;
	wire [511:0] q_in_color, q_in_color1;
	wire [127:0] q_in_depth;
	wire q_in_dbg;
	wire [166:0] q_in_aux;
	genvar g_qc;
	generate
	for (g_qc = 0; g_qc < 32; g_qc = g_qc + 1) begin : g_qcol_asic
		assign q_in_color[16 * g_qc +: 16]  = r_ex_ready_col[g_qc]      ? ex_color[16 * g_qc +: 16]  : 16'd0;
		assign q_in_color1[16 * g_qc +: 16] = r_ex_ready_col[32 + g_qc] ? ex_color1[16 * g_qc +: 16] : 16'd0;
	end
	for (g_qc = 0; g_qc < 4; g_qc = g_qc + 1) begin : g_qxy_asic
		assign q_in_xy[8 * g_qc +: 8] = r_ex_ready_ok[g_qc] ? ex_xy[8 * g_qc +: 8] : dx_xy[8 * g_qc +: 8];
	end
	for (g_qc = 0; g_qc < 16; g_qc = g_qc + 1) begin : g_qdep_asic
		assign q_in_depth[8 * g_qc +: 8] = r_ex_ready_ok[4 + g_qc] ? ex_depth[8 * g_qc +: 8] : dx_depth[8 * g_qc +: 8];
	end
	endgenerate
	assign q_in_mask = r_ex_ready_ok[20] ? ex_mask : dx_mask;
	assign q_in_dbg  = !r_ex_ready_ok[20];
	wire [166:0] dx_aux_val = {12'd0, 3'd0, 1'b1, 1'b1, 1'b0, 1'b1, 128'd0, 4'hF, {4{dx_mask[3]}},
		{4{dx_mask[2]}}, {4{dx_mask[1]}}, {4{dx_mask[0]}}};
	generate
	for (g_qc = 0; g_qc < 20; g_qc = g_qc + 1) begin : g_qaux_asic
		assign q_in_aux[8 * g_qc +: 8] = r_ex_ready_ok[21 + g_qc] ? ex_aux[8 * g_qc +: 8] : dx_aux_val[8 * g_qc +: 8];
	end
	endgenerate
	assign q_in_aux[166:160] = r_ex_ready_ok[41] ? ex_aux[166:160] : dx_aux_val[166:160];

	localparam integer Q_SKID_W = 32 + 4 + 512 + 512 + 128 + 1 + 167;
	atg_rop_skid #(.W(Q_SKID_W)) u_q_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(q_in_valid),
		.in_ready(q_skid_in_ready),
		.in_data({q_in_xy, q_in_mask, q_in_color, q_in_color1, q_in_depth, q_in_dbg, q_in_aux}),
		.out_valid(q_skid_out_valid),
		.out_ready(q_ready || r_sa_skid),
		.out_data({q_xy, q_mask, q_color, q_color1, q_depth, q_dbg, q_aux})
	);

	/* Fanout-balanced group ready enables (q_skid_in_ready FO = 9; each go_rdy_e[k] FO <= 14) */
	(* keep = "true" *) wire [8:0] go_rdy_e;
	generate
	for (go_g = 0; go_g < 9; go_g = go_g + 1) begin : g_go_rdy
		assign go_rdy_e[go_g] = !r_ex_ready_grp[go_g] && !r_dx_ready_grp[go_g] && q_skid_in_ready;
	end
	endgenerate
	wire unused_ex_ok = ex_ok;

	wire [15:0] seq1;	/* ord_seq + 1 */
	wire s1_co_unused;
	am_add #(.W(16)) u_seq1 (.a(ord_seq), .b(16'd0), .ci(1'b1), .s(seq1), .co(s1_co_unused));

	/* Shallow 4-bit-group prefix +1 for next (<= 6 cmos3 vs 10 cmos3 Kogge-Stone) */
	wire [2:0] n_grp_ff = {&next[11:8], &next[7:4], &next[3:0]};
	wire [3:0] n_c4 = {n_grp_ff[2] & n_grp_ff[1] & n_grp_ff[0], n_grp_ff[1] & n_grp_ff[0], n_grp_ff[0], 1'b1};
	wire [15:0] next1;
	genvar gnx;
	generate
	for (gnx = 0; gnx < 16; gnx = gnx + 1) begin : g_next1
		localparam integer NI = gnx / 4;
		localparam integer NB = gnx % 4;
		if (NB == 0) begin : g_b0
			assign next1[gnx] = next[gnx] ^ n_c4[NI];
		end else begin : g_bn
			assign next1[gnx] = next[gnx] ^ (n_c4[NI] & (&next[4*NI +: NB]));
		end
	end
	endgenerate
	wire n1_co_unused = 1'b0;

	wire ret_go = (ex_take && ex_last) || (dx_take && dx_last);
	wire en_next_lo = r_sa_next[0] || ret_go;
	wire en_next_hi = r_sa_next[1] || ret_go;
	wire en_iss_lo  = r_sa_iss[0]  || ord_valid;
	wire en_iss_hi  = r_sa_iss[1]  || ord_valid;

	integer go_k;
	always @(posedge clk or negedge rst_n)
		if (!rst_n)
			next[7:0] <= 8'd0;
		else if (en_next_lo)
			next[7:0] <= r_sa_next[0] ? 8'd0 : next1[7:0];

	always @(posedge clk or negedge rst_n)
		if (!rst_n)
			next[15:8] <= 8'd0;
		else if (en_next_hi)
			next[15:8] <= r_sa_next[1] ? 8'd0 : next1[15:8];

	always @(posedge clk or negedge rst_n)
		if (!rst_n)
			issued[7:0] <= 8'd0;
		else if (en_iss_lo)
			issued[7:0] <= r_sa_iss[0] ? 8'd0 : seq1[7:0];

	always @(posedge clk or negedge rst_n)
		if (!rst_n)
			issued[15:8] <= 8'd0;
		else if (en_iss_hi)
			issued[15:8] <= r_sa_iss[1] ? 8'd0 : seq1[15:8];

	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			r_ex_ready      <= 1'b0;
			r_ex_ready_port <= 1'b0;
			r_dx_ready      <= 1'b0;
		end else if (r_sa_ctl) begin
			r_ex_ready      <= 1'b0;
			r_ex_ready_port <= 1'b0;
			r_dx_ready      <= 1'b0;
		end else begin
			r_ex_ready      <= go_rdy_e[8] && ex_ok_rep[8];
			r_ex_ready_port <= go_rdy_e[8] && ex_ok_rep[8];
			r_dx_ready      <= go_rdy_e[8] && !ex_ok_rep[8] && dx_ok;
		end

	wire en_next0_rep = r_sa_ctl || ret_go;
	always @(posedge clk or negedge rst_n)
		if (!rst_n)
			next0_rep <= 9'd0;
		else if (en_next0_rep)
			next0_rep <= r_sa_ctl ? 9'd0 : {9{next1[0]}};

	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			r_ex_ready_grp <= 9'd0;
		end else if (r_sa_grp_e) begin
			r_ex_ready_grp <= 9'd0;
		end else begin
			for (go_k = 0; go_k < 9; go_k = go_k + 1)
				r_ex_ready_grp[go_k] <= go_rdy_e[go_k] && ex_ok_rep[go_k];
		end

	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			r_dx_ready_grp <= 9'd0;
		end else if (r_sa_grp_d) begin
			r_dx_ready_grp <= 9'd0;
		end else begin
			for (go_k = 0; go_k < 9; go_k = go_k + 1)
				r_dx_ready_grp[go_k] <= go_rdy_e[go_k] && !ex_ok_rep[go_k] && dx_ok;
		end

	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			r_ex_ready_ok <= 42'd0;
		end else begin
			for (go_k = 0; go_k < 42; go_k = go_k + 1)
				r_ex_ready_ok[go_k] <= !r_sa_ok[go_k / 7] && go_rdy_e[go_k / 5] && ex_ok_rep[go_k / 5];
		end

	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			r_ex_ready_col <= 64'd0;
		end else begin
			for (go_k = 0; go_k < 64; go_k = go_k + 1)
				r_ex_ready_col[go_k] <= !r_sa_col[go_k / 8] && go_rdy_e[go_k / 8] && ex_ok_rep[go_k / 8];
		end
endmodule

`default_nettype wire
