/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_atom_rt: K-way pipelined atomic request router & response distributor.
 *
 * Aggregates K child atomic interfaces (from SUs or lower atg_atom_rt stages)
 * up to one parent port (ultimately spine atg_mc_atom) with strict
 * flop-to-flop boundaries (am_skid on all inputs and request output).
 * A small FIFO tracks child ownership of in-flight atomic requests in order,
 * broadcasting the parent's single-cycle at_rsp_valid pulse back only to the
 * originating child.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_atom_rt #(
	parameter K = 4,
	parameter ATOM_AW = 30
) (
	input wire clk,
	input wire rst_n,

	/* Child atomic ports (packed, child 0 in low bits) */
	input wire [K-1:0] c_at_valid,
	output wire [K-1:0] c_at_ready,
	input wire [K*4-1:0] c_at_op,
	input wire [K*ATOM_AW-1:0] c_at_addr,
	input wire [K*32-1:0] c_at_a,
	input wire [K*32-1:0] c_at_b,
	input wire [K*2-1:0] c_at_stage,
	output reg [K-1:0] c_at_rsp_valid,
	output reg [31:0] c_at_old,
	output reg c_at_error,

	/* Parent atomic port (toward spine atg_mc_atom) */
	output wire p_at_valid,
	input wire p_at_ready,
	output wire [3:0] p_at_op,
	output wire [ATOM_AW-1:0] p_at_addr,
	output wire [31:0] p_at_a,
	output wire [31:0] p_at_b,
	output wire [1:0] p_at_stage,
	input wire p_at_rsp_valid,
	input wire [31:0] p_at_old,
	input wire p_at_error
);
	localparam KW = (K > 2) ? 2 : 1;
	localparam REQ_W = 4 + ATOM_AW + 32 + 32 + 2;
	localparam W_Q = REQ_W / 4;
	localparam W_Q3 = REQ_W - 3 * W_Q;

	wire [K-1:0] sk_v0, sk_v1, sk_v2, sk_v3;
	wire [K-1:0] sk_r0, sk_r1, sk_r2, sk_r3;
	wire [K-1:0] unused_rdy1, unused_rdy2, unused_rdy3;
	wire [K*REQ_W-1:0] sk_d_flat;

	genvar gk;
	generate
		for (gk = 0; gk < K; gk = gk + 1) begin : g_csk
			wire [REQ_W-1:0] c_in = {
				c_at_op[gk*4 +: 4],
				c_at_addr[gk*ATOM_AW +: ATOM_AW],
				c_at_a[gk*32 +: 32],
				c_at_b[gk*32 +: 32],
				c_at_stage[gk*2 +: 2]
			};
			am_skid #(.WIDTH(W_Q), .RST_DATA(0)) u_skid0 (
				.clk(clk), .rst_n(rst_n),
				.in_valid(c_at_valid[gk]), .in_ready(c_at_ready[gk]),
				.in_data(c_in[0 +: W_Q]),
				.out_valid(sk_v0[gk]), .out_ready(sk_r0[gk]),
				.out_data(sk_d_flat[gk*REQ_W + 0 +: W_Q])
			);
			am_skid #(.WIDTH(W_Q), .RST_DATA(0)) u_skid1 (
				.clk(clk), .rst_n(rst_n),
				.in_valid(c_at_valid[gk]), .in_ready(unused_rdy1[gk]),
				.in_data(c_in[W_Q +: W_Q]),
				.out_valid(sk_v1[gk]), .out_ready(sk_r1[gk]),
				.out_data(sk_d_flat[gk*REQ_W + W_Q +: W_Q])
			);
			am_skid #(.WIDTH(W_Q), .RST_DATA(0)) u_skid2 (
				.clk(clk), .rst_n(rst_n),
				.in_valid(c_at_valid[gk]), .in_ready(unused_rdy2[gk]),
				.in_data(c_in[2*W_Q +: W_Q]),
				.out_valid(sk_v2[gk]), .out_ready(sk_r2[gk]),
				.out_data(sk_d_flat[gk*REQ_W + 2*W_Q +: W_Q])
			);
			am_skid #(.WIDTH(W_Q3), .RST_DATA(0)) u_skid3 (
				.clk(clk), .rst_n(rst_n),
				.in_valid(c_at_valid[gk]), .in_ready(unused_rdy3[gk]),
				.in_data(c_in[3*W_Q +: W_Q3]),
				.out_valid(sk_v3[gk]), .out_ready(sk_r3[gk]),
				.out_data(sk_d_flat[gk*REQ_W + 3*W_Q +: W_Q3])
			);
		end
	endgenerate

	localparam N_AGRP = 8;
	localparam SL_W = (REQ_W + N_AGRP - 1) / N_AGRP;

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [KW-1:0] last_won_g [0:N_AGRP-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [KW-1:0] last_won_skr0 [0:K-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [KW-1:0] last_won_skr1 [0:K-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [KW-1:0] last_won_skr2 [0:K-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [KW-1:0] last_won_skr3 [0:K-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [KW-1:0] last_won_fa, last_won_fb, last_won_fc, last_won_fd;
	reg [KW-1:0] last_won;
	reg [KW-1:0] pick0, pick1, pick2, pick3;
	wire         pick_valid0 = |sk_v0;
	wire         pick_valid1 = |sk_v1;

	/* Parallel 1-hot round-robin arbitration + quarter-skid fanout (<= 13 cmos3, FO <= 12) */
	wire [N_AGRP*K-1:0] pick_1h_g;
	genvar gg_a, gi_a, gs_a;
	generate
		for (gg_a = 0; gg_a < N_AGRP; gg_a = gg_a + 1) begin : g_arb_grp
			wire [K-1:0] sv_grp = (gg_a < 2) ? sk_v0 : ((gg_a < 4) ? sk_v1 : ((gg_a < 6) ? sk_v2 : sk_v3));
			wire [K-1:0] p1h_l;
			for (gi_a = 0; gi_a < K; gi_a = gi_a + 1) begin : g_p1h
				wire [K-1:0] win_by_lw;
				for (gs_a = 0; gs_a < K; gs_a = gs_a + 1) begin : g_lw
					localparam integer DIST = (gi_a + K - ((gs_a + 1) % K)) % K;
					wire [K-1:0] pri_higher;
					genvar gd_a;
					for (gd_a = 0; gd_a < K; gd_a = gd_a + 1) begin : g_mask
						assign pri_higher[gd_a] = (gd_a < DIST) ? sv_grp[(gs_a + 1 + gd_a) % K] : 1'b0;
					end
					assign win_by_lw[gs_a] = (last_won_g[gg_a] == gs_a[KW-1:0]) && sv_grp[gi_a] && !(|pri_higher);
				end
				assign p1h_l[gi_a] = |win_by_lw;
			end
			assign pick_1h_g[gg_a*K +: K] = p1h_l;
		end
	endgenerate

	integer pi_a;
	always @(*) begin
		pick0 = {KW{1'b0}}; pick1 = {KW{1'b0}}; pick2 = {KW{1'b0}}; pick3 = {KW{1'b0}};
		for (pi_a = 0; pi_a < K; pi_a = pi_a + 1) begin
			if (pick_1h_g[0*K + pi_a]) pick0 = pi_a[KW-1:0];
			if (pick_1h_g[3*K + pi_a]) pick1 = pi_a[KW-1:0];
			if (pick_1h_g[5*K + pi_a]) pick2 = pi_a[KW-1:0];
			if (pick_1h_g[7*K + pi_a]) pick3 = pi_a[KW-1:0];
		end
	end

	wire out_in_ready;
	wire fifo_in_ready;
	wire fifo_out_valid;
	wire [KW-1:0] fifo_out_owner;

	/* Independent per-skid ready gates so no single gate/FF exceeds FO 12 */
	generate
		for (gk = 0; gk < K; gk = gk + 1) begin : g_skr
			wire [K-1:0] w0, w1, w2, w3;
			for (gs_a = 0; gs_a < K; gs_a = gs_a + 1) begin : g_sk_lw
				localparam integer DIST = (gk + K - ((gs_a + 1) % K)) % K;
				wire [K-1:0] m0, m1, m2, m3;
				genvar gd_a;
				for (gd_a = 0; gd_a < K; gd_a = gd_a + 1) begin : g_sk_m
					assign m0[gd_a] = (gd_a < DIST) ? sk_v0[(gs_a + 1 + gd_a) % K] : 1'b0;
					assign m1[gd_a] = (gd_a < DIST) ? sk_v1[(gs_a + 1 + gd_a) % K] : 1'b0;
					assign m2[gd_a] = (gd_a < DIST) ? sk_v2[(gs_a + 1 + gd_a) % K] : 1'b0;
					assign m3[gd_a] = (gd_a < DIST) ? sk_v3[(gs_a + 1 + gd_a) % K] : 1'b0;
				end
				assign w0[gs_a] = (last_won_skr0[gk] == gs_a[KW-1:0]) && sk_v0[gk] && !(|m0);
				assign w1[gs_a] = (last_won_skr1[gk] == gs_a[KW-1:0]) && sk_v1[gk] && !(|m1);
				assign w2[gs_a] = (last_won_skr2[gk] == gs_a[KW-1:0]) && sk_v2[gk] && !(|m2);
				assign w3[gs_a] = (last_won_skr3[gk] == gs_a[KW-1:0]) && sk_v3[gk] && !(|m3);
			end
			assign sk_r0[gk] = out_in_ready && fifo_in_ready && (|w0);
			assign sk_r1[gk] = out_in_ready && fifo_in_ready && (|w1);
			assign sk_r2[gk] = out_in_ready && fifo_in_ready && (|w2);
			assign sk_r3[gk] = out_in_ready && fifo_in_ready && (|w3);
		end
	endgenerate

	wire [REQ_W-1:0] mux_req;
	generate
		for (gg_a = 0; gg_a < N_AGRP; gg_a = gg_a + 1) begin : g_mux_grp
			localparam integer B0 = gg_a * SL_W;
			localparam integer BW = (B0 + SL_W <= REQ_W) ? SL_W : (REQ_W - B0);
			if (B0 < REQ_W) begin : g_act
				wire [K-1:0] p1h_l = pick_1h_g[gg_a*K +: K];
				reg [BW-1:0] sl_mux;
				integer mi_a;
				always @(*) begin
					sl_mux = {BW{1'b0}};
					for (mi_a = 0; mi_a < K; mi_a = mi_a + 1) begin
						if (p1h_l[mi_a])
							sl_mux = sl_mux | sk_d_flat[mi_a*REQ_W + B0 +: BW];
					end
				end
				assign mux_req[B0 +: BW] = sl_mux;
			end
		end
	endgenerate

	wire fire_f0a = (|sk_v0) && out_in_ready && fifo_in_ready && (last_won_fa == last_won_fa);
	wire fire_f0b = (|sk_v0) && out_in_ready && fifo_in_ready && (last_won_fb == last_won_fb);
	wire fire_f1a = (|sk_v1) && out_in_ready && fifo_in_ready && (last_won_fc == last_won_fc);
	wire fire_f1b = (|sk_v1) && out_in_ready && fifo_in_ready && (last_won_fd == last_won_fd);
	wire fire_f2  = (|sk_v2) && out_in_ready && fifo_in_ready && (last_won == last_won);
	wire fire_f3  = (|sk_v3) && out_in_ready && fifo_in_ready && (last_won_skr3[0] == last_won_skr3[0]);

	integer li_a;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			last_won    <= {KW{1'b0}};
			last_won_fa <= {KW{1'b0}};
			last_won_fb <= {KW{1'b0}};
			last_won_fc <= {KW{1'b0}};
			last_won_fd <= {KW{1'b0}};
			for (li_a = 0; li_a < N_AGRP; li_a = li_a + 1)
				last_won_g[li_a] <= {KW{1'b0}};
			for (li_a = 0; li_a < K; li_a = li_a + 1) begin
				last_won_skr0[li_a] <= {KW{1'b0}};
				last_won_skr1[li_a] <= {KW{1'b0}};
				last_won_skr2[li_a] <= {KW{1'b0}};
				last_won_skr3[li_a] <= {KW{1'b0}};
			end
		end else begin
			if (fire_f0a) begin
				last_won_fa <= pick0;
				for (li_a = 0; li_a < 4; li_a = li_a + 1)
					last_won_g[li_a] <= pick0;
			end
			if (fire_f0b) begin
				last_won_fb <= pick0;
				for (li_a = 0; li_a < K; li_a = li_a + 1)
					last_won_skr0[li_a] <= pick0;
			end
			if (fire_f1a) begin
				last_won_fc <= pick1;
				for (li_a = 4; li_a < N_AGRP; li_a = li_a + 1)
					last_won_g[li_a] <= pick1;
			end
			if (fire_f1b) begin
				last_won_fd <= pick1;
				for (li_a = 0; li_a < K; li_a = li_a + 1)
					last_won_skr1[li_a] <= pick1;
			end
			if (fire_f2) begin
				last_won <= pick2;
				for (li_a = 0; li_a < K; li_a = li_a + 1)
					last_won_skr2[li_a] <= pick2;
			end
			if (fire_f3) begin
				for (li_a = 0; li_a < K; li_a = li_a + 1)
					last_won_skr3[li_a] <= pick3;
			end
		end
	end

	am_skid #(.WIDTH(REQ_W), .RST_DATA(0)) u_out_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(pick_valid0 && fifo_in_ready), .in_ready(out_in_ready),
		.in_data(mux_req),
		.out_valid(p_at_valid), .out_ready(p_at_ready),
		.out_data({p_at_op, p_at_addr, p_at_a, p_at_b, p_at_stage})
	);

	wire [3:0] fifo_cnt;
	am_fifo #(.W(KW), .DEPTH_LOG2(3)) u_own_fifo (
		.clk(clk), .rst_n(rst_n),
		.in_valid(pick_valid1 && out_in_ready), .in_ready(fifo_in_ready), .in_data(pick3),
		.out_valid(fifo_out_valid), .out_ready(p_at_rsp_valid), .out_data(fifo_out_owner),
		.count(fifo_cnt)
	);
	wire unused_ok = &{1'b0, fifo_cnt, unused_rdy1, unused_rdy2, unused_rdy3};

	/* Registered 1-cycle response fanout back to originating child (unconditional data) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			c_at_rsp_valid <= {K{1'b0}};
			c_at_old       <= 32'd0;
			c_at_error     <= 1'b0;
		end else begin
			c_at_rsp_valid <= {K{1'b0}};
			c_at_old       <= p_at_old;
			c_at_error     <= p_at_error;
			if (p_at_rsp_valid && fifo_out_valid)
				c_at_rsp_valid[fifo_out_owner] <= 1'b1;
		end
	end
endmodule

`default_nettype wire
