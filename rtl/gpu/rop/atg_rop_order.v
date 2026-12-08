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

(* keep_hierarchy = "yes" *)
module atg_rop_order (
	input wire clk,
	input wire rst_n,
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
	input wire [154:0] ex_aux,	/* {rt[2:0], qlast, qfirst, nocol, front, d_s, zexp, smask} */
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
	output wire [154:0] q_aux,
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
	assign busy = !(&busy_eq4) || q_valid;

	assign ex_next = next;

	reg r_ex_ready, r_dx_ready;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) reg r_ex_ready_port;
	assign ex_ready = r_ex_ready_port;
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) reg r_ex_ready_port;
	assign ex_ready = r_ex_ready_port;
`else
	(* keep = "true", dont_touch = "true" *) reg r_ex_ready_port;
	(* keep = "true", dont_touch = "true" *) reg [8:0] next0_rep;
	(* keep = "true", dont_touch = "true" *) reg [8:0] r_ex_ready_grp, r_dx_ready_grp;
	(* keep = "true", dont_touch = "true" *) reg [40:0] r_ex_ready_ok;
	(* keep = "true", dont_touch = "true" *) reg [63:0] r_ex_ready_col;
	assign ex_ready = r_ex_ready_port;
	wire [8:0] ex_ok_rep;
	genvar go_g;
	generate
	for (go_g = 0; go_g < 9; go_g = go_g + 1) begin : g_ex_ok_rep
		assign ex_ok_rep[go_g] = (&ex_eq3[5:1]) && (ex_seq[2:0] == {next[2:1], next0_rep[go_g]});
	end
	endgenerate
`endif
	assign dx_ready = r_dx_ready;

	wire ex_take = r_ex_ready && ex_valid;
	wire dx_take = r_dx_ready && dx_valid;
	wire q_in_valid = ex_take || dx_take;
	wire q_skid_in_ready;
	wire [31:0] q_in_xy;
	wire [3:0] q_in_mask;
	wire [511:0] q_in_color, q_in_color1;
	wire [127:0] q_in_depth;
	wire q_in_dbg;
	wire [154:0] q_in_aux;
`ifdef SYNTH_KINTEX7
	wire [3:0] ex_ok_mid;
	wire [40:0] ex_ok_buf;
	wire [127:0] ex_v_buf;
	wire [7:0] ex_v_mid;
	genvar g_ev_m, g_ev_b, g_qc;
	generate
	for (g_ev_m = 0; g_ev_m < 4; g_ev_m = g_ev_m + 1) begin : g_ok_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_okm (
			.I0(r_ex_ready), .O(ex_ok_mid[g_ev_m])
		);
	end
	for (g_ev_b = 0; g_ev_b < 41; g_ev_b = g_ev_b + 1) begin : g_ok_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_okl (
			.I0(ex_ok_mid[g_ev_b / 11]), .O(ex_ok_buf[g_ev_b])
		);
	end
	for (g_ev_m = 0; g_ev_m < 8; g_ev_m = g_ev_m + 1) begin : g_ev_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_mid (
			.I0(ex_take), .O(ex_v_mid[g_ev_m])
		);
	end
	for (g_ev_b = 0; g_ev_b < 128; g_ev_b = g_ev_b + 1) begin : g_ev_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_leaf (
			.I0(ex_v_mid[g_ev_b / 16]), .O(ex_v_buf[g_ev_b])
		);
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
	wire [154:0] dx_aux_val = {3'd0, 1'b1, 1'b1, 1'b0, 1'b1, 128'd0, 4'hF, {4{dx_mask[3]}},
		{4{dx_mask[2]}}, {4{dx_mask[1]}}, {4{dx_mask[0]}}};
	generate
	for (g_qc = 0; g_qc < 19; g_qc = g_qc + 1) begin : g_qaux
		assign q_in_aux[8 * g_qc +: 8] = ex_ok_buf[21 + g_qc] ? ex_aux[8 * g_qc +: 8] : dx_aux_val[8 * g_qc +: 8];
	end
	endgenerate
	assign q_in_aux[154:152] = ex_ok_buf[40] ? ex_aux[154:152] : dx_aux_val[154:152];
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [3:0] ex_ok_mid;
	wire [40:0] ex_ok_buf;
	wire [127:0] ex_v_buf;
	wire [7:0] ex_v_mid;
	genvar g_ev_m, g_ev_b, g_qc;
	generate
	for (g_ev_m = 0; g_ev_m < 4; g_ev_m = g_ev_m + 1) begin : g_ok_mid
		assign ex_ok_mid[g_ev_m] = r_ex_ready;
	end
	for (g_ev_b = 0; g_ev_b < 41; g_ev_b = g_ev_b + 1) begin : g_ok_leaf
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
	wire [154:0] dx_aux_val = {3'd0, 1'b1, 1'b1, 1'b0, 1'b1, 128'd0, 4'hF, {4{dx_mask[3]}},
		{4{dx_mask[2]}}, {4{dx_mask[1]}}, {4{dx_mask[0]}}};
	generate
	for (g_qc = 0; g_qc < 19; g_qc = g_qc + 1) begin : g_qaux
		assign q_in_aux[8 * g_qc +: 8] = ex_ok_buf[21 + g_qc] ? ex_aux[8 * g_qc +: 8] : dx_aux_val[8 * g_qc +: 8];
	end
	endgenerate
	assign q_in_aux[154:152] = ex_ok_buf[40] ? ex_aux[154:152] : dx_aux_val[154:152];
`else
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
	wire [154:0] dx_aux_val = {3'd0, 1'b1, 1'b1, 1'b0, 1'b1, 128'd0, 4'hF, {4{dx_mask[3]}},
		{4{dx_mask[2]}}, {4{dx_mask[1]}}, {4{dx_mask[0]}}};
	generate
	for (g_qc = 0; g_qc < 19; g_qc = g_qc + 1) begin : g_qaux_asic
		assign q_in_aux[8 * g_qc +: 8] = r_ex_ready_ok[21 + g_qc] ? ex_aux[8 * g_qc +: 8] : dx_aux_val[8 * g_qc +: 8];
	end
	endgenerate
	assign q_in_aux[154:152] = r_ex_ready_ok[40] ? ex_aux[154:152] : dx_aux_val[154:152];
`endif

	localparam integer Q_SKID_W = 32 + 4 + 512 + 512 + 128 + 1 + 155;
	atg_rop_skid #(.W(Q_SKID_W)) u_q_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(q_in_valid),
		.in_ready(q_skid_in_ready),
		.in_data({q_in_xy, q_in_mask, q_in_color, q_in_color1, q_in_depth, q_in_dbg, q_in_aux}),
		.out_valid(q_valid),
		.out_ready(q_ready),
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

`ifdef SYNTH_KINTEX7
	wire rst_inv_ord0, rst_inv_ord1, rst_inv_ord2;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rio0 (.I0(rst_n), .O(rst_inv_ord0));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rio1 (.I0(rst_n), .O(rst_inv_ord1));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rio2 (.I0(rst_n), .O(rst_inv_ord2));
`else
	wire rst_inv_ord0 = !rst_n;
	wire rst_inv_ord1 = !rst_n;
	wire rst_inv_ord2 = !rst_n;
`endif
	integer go_k;
	always @(posedge clk or posedge rst_inv_ord0)
		if (rst_inv_ord0)
			next <= 16'd0;
		else if ((ex_take && ex_last) || (dx_take && dx_last)) begin
			next[7:0]  <= next1[7:0];
			next[15:8] <= next1[15:8];
		end

	always @(posedge clk or posedge rst_inv_ord1)
		if (rst_inv_ord1)
			issued <= 16'd0;
		else if (ord_valid)
			issued <= seq1;

	always @(posedge clk or posedge rst_inv_ord2)
		if (rst_inv_ord2) begin
			r_ex_ready <= 1'b0;
`ifdef SYNTH_KINTEX7
			r_ex_ready_port <= 1'b0;
`elsif SYNTH_KINTEX_ULTRASCALE
			r_ex_ready_port <= 1'b0;
`else
			r_ex_ready_port <= 1'b0;
			next0_rep       <= 9'd0;
			r_ex_ready_grp  <= 9'd0;
			r_dx_ready_grp  <= 9'd0;
			r_ex_ready_ok   <= 41'd0;
			r_ex_ready_col  <= 64'd0;
`endif
			r_dx_ready <= 1'b0;
		end else begin
			r_ex_ready <= !r_ex_ready && !r_dx_ready && q_skid_in_ready && ex_ok;
`ifdef SYNTH_KINTEX7
			r_ex_ready_port <= !r_ex_ready && !r_dx_ready && q_skid_in_ready && ex_ok;
`elsif SYNTH_KINTEX_ULTRASCALE
			r_ex_ready_port <= !r_ex_ready && !r_dx_ready && q_skid_in_ready && ex_ok;
`else
			r_ex_ready_port <= !r_ex_ready_grp[0] && !r_dx_ready_grp[0] && q_skid_in_ready && ex_ok_rep[0];
			for (go_k = 0; go_k < 9; go_k = go_k + 1) begin
				r_ex_ready_grp[go_k] <= !r_ex_ready_grp[go_k] && !r_dx_ready_grp[go_k] && q_skid_in_ready && ex_ok_rep[go_k];
				r_dx_ready_grp[go_k] <= !r_ex_ready_grp[go_k] && !r_dx_ready_grp[go_k] && q_skid_in_ready && !ex_ok_rep[go_k] && dx_ok;
			end
			for (go_k = 0; go_k < 41; go_k = go_k + 1) begin
				r_ex_ready_ok[go_k] <= !r_ex_ready_grp[go_k / 5] && !r_dx_ready_grp[go_k / 5] && q_skid_in_ready && ex_ok_rep[go_k / 5];
			end
			for (go_k = 0; go_k < 64; go_k = go_k + 1) begin
				r_ex_ready_col[go_k] <= !r_ex_ready_grp[go_k / 8] && !r_dx_ready_grp[go_k / 8] && q_skid_in_ready && ex_ok_rep[go_k / 8];
			end
			if ((ex_take && ex_last) || (dx_take && dx_last))
				next0_rep <= {9{next1[0]}};
`endif
			r_dx_ready <= !r_ex_ready && !r_dx_ready && q_skid_in_ready && !ex_ok && dx_ok;
		end
endmodule

`default_nettype wire
