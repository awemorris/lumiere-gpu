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
	wire [5:0] ex_eq3;
assign ex_eq3[0] = (ex_seq[2:0]   == next[2:0]);
assign ex_eq3[1] = (ex_seq[5:3]   == next[5:3]);
assign ex_eq3[2] = (ex_seq[8:6]   == next[8:6]);
assign ex_eq3[3] = (ex_seq[11:9]  == next[11:9]);
assign ex_eq3[4] = (ex_seq[14:12] == next[14:12]);
assign ex_eq3[5] = (ex_seq[15]    == next[15]) && ex_valid;
	wire ex_ok = &ex_eq3;

	wire [5:0] dx_eq3;
assign dx_eq3[0] = (dx_seq[2:0]   == next[2:0]);
assign dx_eq3[1] = (dx_seq[5:3]   == next[5:3]);
assign dx_eq3[2] = (dx_seq[8:6]   == next[8:6]);
assign dx_eq3[3] = (dx_seq[11:9]  == next[11:9]);
assign dx_eq3[4] = (dx_seq[14:12] == next[14:12]);
assign dx_eq3[5] = (dx_seq[15]    == next[15]) && dx_valid;
	wire dx_ok = &dx_eq3;

	wire [3:0] busy_eq4;
assign busy_eq4[0] = (issued[3:0]   == next[3:0]);
assign busy_eq4[1] = (issued[7:4]   == next[7:4]);
assign busy_eq4[2] = (issued[11:8]  == next[11:8]);
assign busy_eq4[3] = (issued[15:12] == next[15:12]);
	wire q_skid_out_valid;
	assign q_valid = q_skid_out_valid && !sess_abort;
	assign busy = !(&busy_eq4) || q_skid_out_valid;

assign ex_next = next;

reg r_ex_ready, r_dx_ready;
	reg r_ex_ready_port;
	assign ex_ready = r_ex_ready_port && !sess_abort;
	assign dx_ready = r_dx_ready && !sess_abort;

	wire ex_take = r_ex_ready && !sess_abort && ex_valid;
	wire dx_take = r_dx_ready && !sess_abort && dx_valid;
	wire q_in_valid = (ex_take || dx_take) && !sess_abort;
wire q_skid_in_ready;
wire [31:0] q_in_xy;
wire [3:0] q_in_mask;
wire [511:0] q_in_color, q_in_color1;
wire [127:0] q_in_depth;
wire q_in_dbg;
	wire [166:0] q_in_aux;
wire [3:0] ex_ok_mid;
	wire [41:0] ex_ok_buf;
wire [127:0] ex_v_buf;
wire [7:0] ex_v_mid;
	genvar g_ev_m, g_ev_b, g_qc;
	generate
	for (g_ev_m = 0; g_ev_m < 4; g_ev_m = g_ev_m + 1) begin : g_ok_mid
		assign ex_ok_mid[g_ev_m] = r_ex_ready;
	end
	for (g_ev_b = 0; g_ev_b < 42; g_ev_b = g_ev_b + 1) begin : g_ok_leaf
		assign ex_ok_buf[g_ev_b] = ex_ok_mid[g_ev_b / 11];
	end
	for (g_ev_m = 0; g_ev_m < 8; g_ev_m = g_ev_m + 1) begin : g_ev_mid
		assign ex_v_mid[g_ev_m] = ex_take;
	end
	for (g_ev_b = 0; g_ev_b < 128; g_ev_b = g_ev_b + 1) begin : g_ev_leaf
		assign ex_v_buf[g_ev_b] = ex_v_mid[g_ev_b / 16];
	end
	for (g_qc = 0; g_qc < 64; g_qc = g_qc + 1) begin : g_qcol
	assign q_in_color[8 * g_qc +: 8] = ex_v_buf[g_qc] ? ex_color[8 * g_qc +: 8] : 8'd0;
	assign q_in_color1[8 * g_qc +: 8] = ex_v_buf[64 + g_qc] ? ex_color1[8 * g_qc +: 8] : 8'd0;
	end
	for (g_qc = 0; g_qc < 4; g_qc = g_qc + 1) begin : g_qxy
	assign q_in_xy[8 * g_qc +: 8] = ex_ok_buf[g_qc] ? ex_xy[8 * g_qc +: 8] : dx_xy[8 * g_qc +: 8];
	end
	for (g_qc = 0; g_qc < 16; g_qc = g_qc + 1) begin : g_qdep
	assign q_in_depth[8 * g_qc +: 8] = ex_ok_buf[4 + g_qc] ? ex_depth[8 * g_qc +: 8] : dx_depth[8 * g_qc +: 8];
	end
	endgenerate
assign q_in_mask = ex_ok_buf[20] ? ex_mask : dx_mask;
assign q_in_dbg = !ex_ok_buf[20];
	wire [166:0] dx_aux_val = {12'd0, 3'd0, 1'b1, 1'b1, 1'b0, 1'b1, 128'd0, 4'hF, {4{dx_mask[3]}},
		{4{dx_mask[2]}}, {4{dx_mask[1]}}, {4{dx_mask[0]}}};
	generate
	for (g_qc = 0; g_qc < 20; g_qc = g_qc + 1) begin : g_qaux
	assign q_in_aux[8 * g_qc +: 8] = ex_ok_buf[21 + g_qc] ? ex_aux[8 * g_qc +: 8] : dx_aux_val[8 * g_qc +: 8];
	end
	endgenerate
	assign q_in_aux[166:160] = ex_ok_buf[41] ? ex_aux[166:160] : dx_aux_val[166:160];

	localparam integer Q_SKID_W = 32 + 4 + 512 + 512 + 128 + 1 + 167;
	atg_rop_skid #(.W(Q_SKID_W)) u_q_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(q_in_valid),
		.in_ready(q_skid_in_ready),
		.in_data({q_in_xy, q_in_mask, q_in_color, q_in_color1, q_in_depth, q_in_dbg, q_in_aux}),
		.out_valid(q_skid_out_valid),
		.out_ready(q_ready || sess_abort),
		.out_data({q_xy, q_mask, q_color, q_color1, q_depth, q_dbg, q_aux})
	);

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

	integer go_k;
	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			next <= 16'd0;
			issued <= 16'd0;
			r_ex_ready <= 1'b0;
			r_ex_ready_port <= 1'b0;
			r_dx_ready <= 1'b0;
		end else if (sess_abort) begin
			next <= 16'd0;
			issued <= 16'd0;
			r_ex_ready <= 1'b0;
			r_ex_ready_port <= 1'b0;
			r_dx_ready <= 1'b0;
		end else begin
			r_ex_ready <= !r_ex_ready && !r_dx_ready && q_skid_in_ready && ex_ok;
			r_ex_ready_port <= !r_ex_ready && !r_dx_ready && q_skid_in_ready && ex_ok;
			r_dx_ready <= !r_ex_ready && !r_dx_ready && q_skid_in_ready && !ex_ok && dx_ok;
			if (ord_valid)
				issued <= seq1;
			if ((ex_take && ex_last) || (dx_take && dx_last))
				next <= next1;
		end
endmodule

`default_nettype wire
