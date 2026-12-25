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
	input wire sess_abort,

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

	/* 2-level registered reset tree (FO <= 16 on rst_n and every tree node) */
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [3:0]  rst_s0_q;
	(* keep = "true", equivalent_register_removal = "no" *)
	reg [23:0] rst_s1_q;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_s0_q <= 4'd0;
		else
			rst_s0_q <= 4'hF;
	end

	genvar gr_ar;
	generate
		for (gr_ar = 0; gr_ar < 24; gr_ar = gr_ar + 1) begin : g_rst_s1
			wire rst_s0_w = rst_s0_q[gr_ar / 6];
			always @(posedge clk or negedge rst_s0_w) begin
				if (!rst_s0_w)
					rst_s1_q[gr_ar] <= 1'b0;
				else
					rst_s1_q[gr_ar] <= 1'b1;
			end
		end
	endgenerate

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
			atg_atom_rt_skid #(.WIDTH(W_Q)) u_skid0 (
				.clk(clk), .rst_n(rst_s1_q[gk * 3 + 0]), .flush(sess_abort),
				.in_valid(c_at_valid[gk]), .in_ready(c_at_ready[gk]),
				.in_data(c_in[0 +: W_Q]),
				.out_valid(sk_v0[gk]), .out_ready(sk_r0[gk]),
				.out_data(sk_d_flat[gk*REQ_W + 0 +: W_Q])
			);
			atg_atom_rt_skid #(.WIDTH(W_Q)) u_skid1 (
				.clk(clk), .rst_n(rst_s1_q[gk * 3 + 1]), .flush(sess_abort),
				.in_valid(c_at_valid[gk]), .in_ready(unused_rdy1[gk]),
				.in_data(c_in[W_Q +: W_Q]),
				.out_valid(sk_v1[gk]), .out_ready(sk_r1[gk]),
				.out_data(sk_d_flat[gk*REQ_W + W_Q +: W_Q])
			);
			atg_atom_rt_skid #(.WIDTH(W_Q)) u_skid2 (
				.clk(clk), .rst_n(rst_s1_q[gk * 3 + 2]), .flush(sess_abort),
				.in_valid(c_at_valid[gk]), .in_ready(unused_rdy2[gk]),
				.in_data(c_in[2*W_Q +: W_Q]),
				.out_valid(sk_v2[gk]), .out_ready(sk_r2[gk]),
				.out_data(sk_d_flat[gk*REQ_W + 2*W_Q +: W_Q])
			);
			atg_atom_rt_skid #(.WIDTH(W_Q3)) u_skid3 (
				.clk(clk), .rst_n(rst_s1_q[12 + (gk / 2)]), .flush(sess_abort),
				.in_valid(c_at_valid[gk]), .in_ready(unused_rdy3[gk]),
				.in_data(c_in[3*W_Q +: W_Q3]),
				.out_valid(sk_v3[gk]), .out_ready(sk_r3[gk]),
				.out_data(sk_d_flat[gk*REQ_W + 3*W_Q +: W_Q3])
			);
		end
	endgenerate

	localparam N_AGRP = 8;
	localparam SL_W = (REQ_W + N_AGRP - 1) / N_AGRP;

	(* keep = "true", dont_touch = "true" *)
	reg [KW-1:0] last_won_g [0:N_AGRP-1];
	(* keep = "true", dont_touch = "true" *)
	reg [KW-1:0] last_won_skr0 [0:K-1];
	(* keep = "true", dont_touch = "true" *)
	reg [KW-1:0] last_won_skr1 [0:K-1];
	(* keep = "true", dont_touch = "true" *)
	reg [KW-1:0] last_won_skr2 [0:K-1];
	(* keep = "true", dont_touch = "true" *)
	reg [KW-1:0] last_won_skr3 [0:K-1];
	(* keep = "true", dont_touch = "true" *)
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
				assign w0[gs_a] = (last_won_skr0[gk] == gs_a[KW-1:0]) && !(|m0);
				assign w1[gs_a] = (last_won_skr1[gk] == gs_a[KW-1:0]) && !(|m1);
				assign w2[gs_a] = (last_won_skr2[gk] == gs_a[KW-1:0]) && !(|m2);
				assign w3[gs_a] = (last_won_skr3[gk] == gs_a[KW-1:0]) && !(|m3);
			end
			wire rdy_both = out_in_ready && fifo_in_ready;
			assign sk_r0[gk] = rdy_both && sk_v0[gk] && (|w0);
			assign sk_r1[gk] = rdy_both && sk_v1[gk] && (|w1);
			assign sk_r2[gk] = rdy_both && sk_v2[gk] && (|w2);
			assign sk_r3[gk] = rdy_both && sk_v3[gk] && (|w3);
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

	wire rst_lw0 = rst_s1_q[14];
	wire rst_lw1 = rst_s1_q[18];
	wire rst_lw2 = rst_s1_q[19];
	wire rst_lw3 = rst_s1_q[20];
	integer li_a;
	always @(posedge clk or negedge rst_lw0) begin
		if (!rst_lw0) begin
			last_won    <= {KW{1'b0}};
			last_won_fa <= {KW{1'b0}};
			last_won_fb <= {KW{1'b0}};
			last_won_fc <= {KW{1'b0}};
			last_won_fd <= {KW{1'b0}};
		end else if (sess_abort) begin
			last_won    <= {KW{1'b0}};
			last_won_fa <= {KW{1'b0}};
			last_won_fb <= {KW{1'b0}};
			last_won_fc <= {KW{1'b0}};
			last_won_fd <= {KW{1'b0}};
		end else begin
			if (fire_f0a) last_won_fa <= pick0;
			if (fire_f0b) last_won_fb <= pick0;
			if (fire_f1a) last_won_fc <= pick1;
			if (fire_f1b) last_won_fd <= pick1;
			if (fire_f2)  last_won    <= pick2;
		end
	end

	always @(posedge clk or negedge rst_lw1) begin
		if (!rst_lw1) begin
			for (li_a = 0; li_a < N_AGRP; li_a = li_a + 1)
				last_won_g[li_a] <= {KW{1'b0}};
		end else if (sess_abort) begin
			for (li_a = 0; li_a < N_AGRP; li_a = li_a + 1)
				last_won_g[li_a] <= {KW{1'b0}};
		end else begin
			if (fire_f0a) begin
				for (li_a = 0; li_a < 4; li_a = li_a + 1)
					last_won_g[li_a] <= pick0;
			end
			if (fire_f1a) begin
				for (li_a = 4; li_a < N_AGRP; li_a = li_a + 1)
					last_won_g[li_a] <= pick1;
			end
		end
	end

	always @(posedge clk or negedge rst_lw2) begin
		if (!rst_lw2) begin
			for (li_a = 0; li_a < K; li_a = li_a + 1) begin
				last_won_skr0[li_a] <= {KW{1'b0}};
				last_won_skr1[li_a] <= {KW{1'b0}};
			end
		end else if (sess_abort) begin
			for (li_a = 0; li_a < K; li_a = li_a + 1) begin
				last_won_skr0[li_a] <= {KW{1'b0}};
				last_won_skr1[li_a] <= {KW{1'b0}};
			end
		end else begin
			if (fire_f0b) begin
				for (li_a = 0; li_a < K; li_a = li_a + 1)
					last_won_skr0[li_a] <= pick0;
			end
			if (fire_f1b) begin
				for (li_a = 0; li_a < K; li_a = li_a + 1)
					last_won_skr1[li_a] <= pick1;
			end
		end
	end

	always @(posedge clk or negedge rst_lw3) begin
		if (!rst_lw3) begin
			for (li_a = 0; li_a < K; li_a = li_a + 1) begin
				last_won_skr2[li_a] <= {KW{1'b0}};
				last_won_skr3[li_a] <= {KW{1'b0}};
			end
		end else if (sess_abort) begin
			for (li_a = 0; li_a < K; li_a = li_a + 1) begin
				last_won_skr2[li_a] <= {KW{1'b0}};
				last_won_skr3[li_a] <= {KW{1'b0}};
			end
		end else begin
			if (fire_f2) begin
				for (li_a = 0; li_a < K; li_a = li_a + 1)
					last_won_skr2[li_a] <= pick2;
			end
			if (fire_f3) begin
				for (li_a = 0; li_a < K; li_a = li_a + 1)
					last_won_skr3[li_a] <= pick3;
			end
		end
	end

	wire rst_out0 = rst_s1_q[15];
	wire rst_out1 = rst_s1_q[21];
	wire rst_out2 = rst_s1_q[22];
	wire rst_out3 = rst_s1_q[23];
	wire rst_fifo = rst_s1_q[16];
	wire rst_rsp  = rst_s1_q[17];
	wire out_in_v = pick_valid0 && fifo_in_ready;
	wire [REQ_W-1:0] out_req_d;
	wire out_rdy1_unused, out_rdy2_unused, out_rdy3_unused;
	wire out_v1_unused, out_v2_unused, out_v3_unused;
	atg_atom_rt_skid #(.WIDTH(W_Q)) u_out_skid0 (
		.clk(clk), .rst_n(rst_out0), .flush(sess_abort),
		.in_valid(out_in_v), .in_ready(out_in_ready),
		.in_data(mux_req[0 +: W_Q]),
		.out_valid(p_at_valid), .out_ready(p_at_ready),
		.out_data(out_req_d[0 +: W_Q])
	);
	atg_atom_rt_skid #(.WIDTH(W_Q)) u_out_skid1 (
		.clk(clk), .rst_n(rst_out1), .flush(sess_abort),
		.in_valid(out_in_v), .in_ready(out_rdy1_unused),
		.in_data(mux_req[W_Q +: W_Q]),
		.out_valid(out_v1_unused), .out_ready(p_at_ready),
		.out_data(out_req_d[W_Q +: W_Q])
	);
	atg_atom_rt_skid #(.WIDTH(W_Q)) u_out_skid2 (
		.clk(clk), .rst_n(rst_out2), .flush(sess_abort),
		.in_valid(out_in_v), .in_ready(out_rdy2_unused),
		.in_data(mux_req[2*W_Q +: W_Q]),
		.out_valid(out_v2_unused), .out_ready(p_at_ready),
		.out_data(out_req_d[2*W_Q +: W_Q])
	);
	atg_atom_rt_skid #(.WIDTH(W_Q3)) u_out_skid3 (
		.clk(clk), .rst_n(rst_out3), .flush(sess_abort),
		.in_valid(out_in_v), .in_ready(out_rdy3_unused),
		.in_data(mux_req[3*W_Q +: W_Q3]),
		.out_valid(out_v3_unused), .out_ready(p_at_ready),
		.out_data(out_req_d[3*W_Q +: W_Q3])
	);
	assign {p_at_op, p_at_addr, p_at_a, p_at_b, p_at_stage} = out_req_d;

	/* 8-entry FF-based ownership FIFO (zero $mem_v2, zero MemRd/MemIn, <= 6 cmos3) */
	reg [8*KW-1:0] own_mem_v;
	reg [2:0]      own_wp, own_rp, own_rp_b;
	reg [8:0]      own_occ;
	reg [3:0]      fifo_cnt;
	always @(*) begin
		case (own_occ)
			9'b000000001: fifo_cnt = 4'd0;
			9'b000000010: fifo_cnt = 4'd1;
			9'b000000100: fifo_cnt = 4'd2;
			9'b000001000: fifo_cnt = 4'd3;
			9'b000010000: fifo_cnt = 4'd4;
			9'b000100000: fifo_cnt = 4'd5;
			9'b001000000: fifo_cnt = 4'd6;
			9'b010000000: fifo_cnt = 4'd7;
			default:      fifo_cnt = 4'd8;
		endcase
	end
	wire [2:0]     own_wp_n = {own_wp[2] ^ (own_wp[1] & own_wp[0]), own_wp[1] ^ own_wp[0], ~own_wp[0]};
	wire [2:0]     own_rp_n = {own_rp[2] ^ (own_rp[1] & own_rp[0]), own_rp[1] ^ own_rp[0], ~own_rp[0]};
	assign fifo_in_ready  = !own_occ[8];
	assign fifo_out_valid = !own_occ[0];
	assign fifo_out_owner = own_mem_v[own_rp_b*KW +: KW];

	wire own_push   = pick_valid1 && out_in_ready && fifo_in_ready;
	(* keep = "true" *) wire own_push_m = pick_valid1 && out_in_ready && fifo_in_ready;
	wire own_pop    = p_at_rsp_valid && fifo_out_valid;

	always @(posedge clk or negedge rst_fifo) begin
		if (!rst_fifo) begin
			own_wp   <= 3'd0;
			own_rp   <= 3'd0;
			own_rp_b <= 3'd0;
			own_occ  <= 9'b000000001;
		end else if (sess_abort) begin
			own_wp   <= 3'd0;
			own_rp   <= 3'd0;
			own_rp_b <= 3'd0;
			own_occ  <= 9'b000000001;
		end else begin
			if (own_push) own_wp   <= own_wp_n;
			if (own_pop)  own_rp   <= own_rp_n;
			if (own_pop)  own_rp_b <= own_rp_n;
			if (own_push && !own_pop)
				own_occ <= {own_occ[7:0], 1'b0};
			else if (!own_push && own_pop)
				own_occ <= {1'b0, own_occ[8:1]};
		end
	end
	integer omi;
	always @(posedge clk) begin
		for (omi = 0; omi < 8; omi = omi + 1) begin
			if (own_push_m && (own_wp == omi[2:0]))
				own_mem_v[omi*KW +: KW] <= pick3;
		end
	end
	wire unused_ok = &{1'b0, unused_rdy1, unused_rdy2, unused_rdy3,
		out_rdy1_unused, out_rdy2_unused, out_rdy3_unused,
		out_v1_unused, out_v2_unused, out_v3_unused, fifo_cnt};

	/* Registered 1-cycle response fanout back to originating child (unconditional data) */
	always @(posedge clk or negedge rst_rsp) begin
		if (!rst_rsp) begin
			c_at_rsp_valid <= {K{1'b0}};
			c_at_error     <= 1'b0;
		end else if (sess_abort) begin
			c_at_rsp_valid <= {K{1'b0}};
			c_at_error     <= 1'b0;
		end else begin
			c_at_rsp_valid <= {K{1'b0}};
			c_at_error     <= p_at_error;
			if (p_at_rsp_valid && fifo_out_valid)
				c_at_rsp_valid[fifo_out_owner] <= 1'b1;
		end
	end
	always @(posedge clk) begin
		c_at_old <= p_at_old;
	end
endmodule

/* Fanout-bounded 2-entry skid buffer with 0-cycle synchronous flush. */
module atg_atom_rt_skid #(
	parameter WIDTH = 25,
	parameter SL_W  = 8
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire in_valid,
	output wire in_ready,
	input wire [WIDTH-1:0] in_data,
	output wire out_valid,
	input wire out_ready,
	output wire [WIDTH-1:0] out_data
);
	localparam integer N_SL = (WIDTH + SL_W - 1) / SL_W;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_SL-1:0] skid_valid_sl, out_valid_sl, in_ready_sl;
	(* shreg_extract = "no" *) reg [WIDTH-1:0] out_d_r, skid_d_r;

	genvar gs;
	generate
		for (gs = 0; gs < N_SL; gs = gs + 1) begin : g_sl
			localparam integer B0 = gs * SL_W;
			localparam integer BW = (B0 + SL_W <= WIDTH) ? SL_W : (WIDTH - B0);
			wire skid_rdy  = skid_valid_sl[gs] && out_ready;
			wire pass_ok   = out_ready || !out_valid_sl[gs];
			wire in_fire   = in_valid && in_ready_sl[gs];
			wire load_out  = !flush && (skid_rdy || (!skid_valid_sl[gs] && in_fire && pass_ok));
			wire load_skid = !flush && (!skid_valid_sl[gs] && in_fire && !pass_ok);
			always @(posedge clk) begin
				if (load_out)
					out_d_r[B0 +: BW] <= skid_valid_sl[gs] ? skid_d_r[B0 +: BW] : in_data[B0 +: BW];
				if (load_skid)
					skid_d_r[B0 +: BW] <= in_data[B0 +: BW];
			end
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_sl[gs] <= 1'b0;
					out_valid_sl[gs]  <= 1'b0;
					in_ready_sl[gs]   <= 1'b1;
				end else if (flush) begin
					skid_valid_sl[gs] <= 1'b0;
					out_valid_sl[gs]  <= 1'b0;
					in_ready_sl[gs]   <= 1'b1;
				end else begin
					if (skid_rdy) begin
						out_valid_sl[gs]  <= 1'b1;
						skid_valid_sl[gs] <= 1'b0;
						in_ready_sl[gs]   <= 1'b1;
					end else if (!skid_valid_sl[gs] && pass_ok) begin
						out_valid_sl[gs] <= in_valid;
					end else if (!skid_valid_sl[gs] && in_fire) begin
						skid_valid_sl[gs] <= 1'b1;
						in_ready_sl[gs]   <= 1'b0;
					end
				end
			end
		end
	endgenerate
	assign out_valid = out_valid_sl[0];
	assign in_ready  = in_ready_sl[0];
	assign out_data  = out_d_r;
endmodule

`default_nettype wire
