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
 * flop-to-flop boundaries (am_skid_usp on all inputs and request output).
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
				.clk(clk), .rst_n(rst_n), .flush(sess_abort),
				.in_valid(c_at_valid[gk]), .in_ready(c_at_ready[gk]),
				.in_data(c_in[0 +: W_Q]),
				.out_valid(sk_v0[gk]), .out_ready(sk_r0[gk]),
				.out_data(sk_d_flat[gk*REQ_W + 0 +: W_Q])
			);
			atg_atom_rt_skid #(.WIDTH(W_Q)) u_skid1 (
				.clk(clk), .rst_n(rst_n), .flush(sess_abort),
				.in_valid(c_at_valid[gk]), .in_ready(unused_rdy1[gk]),
				.in_data(c_in[W_Q +: W_Q]),
				.out_valid(sk_v1[gk]), .out_ready(sk_r1[gk]),
				.out_data(sk_d_flat[gk*REQ_W + W_Q +: W_Q])
			);
			atg_atom_rt_skid #(.WIDTH(W_Q)) u_skid2 (
				.clk(clk), .rst_n(rst_n), .flush(sess_abort),
				.in_valid(c_at_valid[gk]), .in_ready(unused_rdy2[gk]),
				.in_data(c_in[2*W_Q +: W_Q]),
				.out_valid(sk_v2[gk]), .out_ready(sk_r2[gk]),
				.out_data(sk_d_flat[gk*REQ_W + 2*W_Q +: W_Q])
			);
			atg_atom_rt_skid #(.WIDTH(W_Q3)) u_skid3 (
				.clk(clk), .rst_n(rst_n), .flush(sess_abort),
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
	
`endif
	reg [KW-1:0] last_won_g [0:N_AGRP-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [KW-1:0] last_won_skr0 [0:K-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [KW-1:0] last_won_skr1 [0:K-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [KW-1:0] last_won_skr2 [0:K-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [KW-1:0] last_won_skr3 [0:K-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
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

	wire fire_f0a = !sess_abort && (|sk_v0) && out_in_ready && fifo_in_ready && (last_won_fa == last_won_fa);
	wire fire_f0b = !sess_abort && (|sk_v0) && out_in_ready && fifo_in_ready && (last_won_fb == last_won_fb);
	wire fire_f1a = !sess_abort && (|sk_v1) && out_in_ready && fifo_in_ready && (last_won_fc == last_won_fc);
	wire fire_f1b = !sess_abort && (|sk_v1) && out_in_ready && fifo_in_ready && (last_won_fd == last_won_fd);
	wire fire_f2  = !sess_abort && (|sk_v2) && out_in_ready && fifo_in_ready && (last_won == last_won);
	wire fire_f3  = !sess_abort && (|sk_v3) && out_in_ready && fifo_in_ready && (last_won_skr3[0] == last_won_skr3[0]);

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
		end else if (sess_abort) begin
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

	atg_atom_rt_skid #(.WIDTH(REQ_W)) u_out_skid (
		.clk(clk), .rst_n(rst_n), .flush(sess_abort),
		.in_valid(pick_valid0 && fifo_in_ready && !sess_abort), .in_ready(out_in_ready),
		.in_data(mux_req),
		.out_valid(p_at_valid), .out_ready(p_at_ready),
		.out_data({p_at_op, p_at_addr, p_at_a, p_at_b, p_at_stage})
	);

	/* 8-entry FF-based ownership FIFO with synchronous sess_abort clear */
	reg [8*KW-1:0] own_mem_v;
	reg [2:0]      own_wp, own_rp;
	reg [8:0]      own_occ;
	wire [2:0]     own_wp_n = {own_wp[2] ^ (own_wp[1] & own_wp[0]), own_wp[1] ^ own_wp[0], ~own_wp[0]};
	wire [2:0]     own_rp_n = {own_rp[2] ^ (own_rp[1] & own_rp[0]), own_rp[1] ^ own_rp[0], ~own_rp[0]};
	assign fifo_in_ready  = !own_occ[8];
	assign fifo_out_valid = !own_occ[0];
	assign fifo_out_owner = own_mem_v[own_rp*KW +: KW];

	wire own_push = !sess_abort && pick_valid1 && out_in_ready && fifo_in_ready;
	wire own_pop  = !sess_abort && p_at_rsp_valid && fifo_out_valid;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			own_wp  <= 3'd0;
			own_rp  <= 3'd0;
			own_occ <= 9'b000000001;
		end else if (sess_abort) begin
			own_wp  <= 3'd0;
			own_rp  <= 3'd0;
			own_occ <= 9'b000000001;
		end else begin
			if (own_push) own_wp <= own_wp_n;
			if (own_pop)  own_rp <= own_rp_n;
			if (own_push && !own_pop)
				own_occ <= {own_occ[7:0], 1'b0};
			else if (!own_push && own_pop)
				own_occ <= {1'b0, own_occ[8:1]};
		end
	end
	integer omi;
	always @(posedge clk) begin
		for (omi = 0; omi < 8; omi = omi + 1) begin
			if (own_push && (own_wp == omi[2:0]))
				own_mem_v[omi*KW +: KW] <= pick3;
		end
	end
	reg [3:0] fifo_cnt;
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
	wire unused_ok = &{1'b0, fifo_cnt, unused_rdy1, unused_rdy2, unused_rdy3};

	/* Registered 1-cycle response fanout back to originating child (unconditional data) */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			c_at_rsp_valid <= {K{1'b0}};
			c_at_old       <= 32'd0;
			c_at_error     <= 1'b0;
		end else if (sess_abort) begin
			c_at_rsp_valid <= {K{1'b0}};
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

/* 2-entry registered skid buffer with 0-cycle synchronous flush. */
module atg_atom_rt_skid #(
	parameter WIDTH = 32
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire in_valid,
	output reg in_ready,
	input wire [WIDTH-1:0] in_data,
	output reg out_valid,
	input wire out_ready,
	output reg [WIDTH-1:0] out_data
);
	reg [WIDTH-1:0] skid_data;
	reg skid_valid;

	wire load_out  = skid_valid ? out_ready : (in_valid && (out_ready || !out_valid));
	wire load_skid = !skid_valid && !(out_ready || !out_valid) && in_valid && in_ready;
	wire [WIDTH-1:0] next_out = skid_valid ? skid_data : in_data;

	always @(posedge clk) begin
		if (load_out)
			out_data <= next_out;
		if (load_skid)
			skid_data <= in_data;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			in_ready   <= 1'b1;
			out_valid  <= 1'b0;
			skid_valid <= 1'b0;
		end else if (flush) begin
			in_ready   <= 1'b1;
			out_valid  <= 1'b0;
			skid_valid <= 1'b0;
		end else begin
			if (skid_valid) begin
				if (out_ready) begin
					out_valid  <= 1'b1;
					skid_valid <= 1'b0;
					in_ready   <= 1'b1;
				end
			end else begin
				if (out_ready || !out_valid) begin
					out_valid <= in_valid;
				end else if (in_valid && in_ready) begin
					skid_valid <= 1'b1;
					in_ready   <= 1'b0;
				end
			end
		end
	end
endmodule

`default_nettype wire
