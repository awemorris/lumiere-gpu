/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_afifo: an asynchronous first-word-fall-through FIFO of 2^DEPTH_LOG2
 * entries of W bits between two clock domains (gclk and mclk when they
 * differ, the PCIe and JTAG clocks).  The pointers cross in Gray code
 * through two flops each; the storage is distributed RAM written in the
 * write domain and read asynchronously in the read domain (the entry being
 * read is stable: the write pointer that made it visible passed the
 * synchroniser after the write).
 *
 * Each side has its own synchronous active-low reset.  Both resets must be
 * asserted together for at least three cycles of the slower clock and the
 * FIFO must be idle on both sides meanwhile; resetting one side alone
 * loses the FIFO's contents.  w_ready is "not full" and r_valid "not
 * empty", both seen with the other side's pointer up to three cycles late,
 * so they are conservative.  DEPTH_LOG2 is at least 2.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_afifo #(
	parameter W = 8,
	parameter DEPTH_LOG2 = 3
) (
	input wire w_clk,
	input wire w_rst_n,
	input wire w_valid,
	output wire w_ready,
	input wire [W-1:0] w_data,

	input wire r_clk,
	input wire r_rst_n,
	output wire r_valid,
	input wire r_ready,
	output wire [W-1:0] r_data
);
	localparam P = DEPTH_LOG2 + 1;

`ifdef SYNTH_ASIC
	localparam integer SL_W = 4;
	localparam integer N_SL = (W + SL_W - 1) / SL_W;
	localparam integer GRP_SZ = 1;
	localparam integer N_GRP = (N_SL + GRP_SZ - 1) / GRP_SZ;
	localparam integer Q_SZ = 1;
	localparam integer N_QUAD = (N_GRP + Q_SZ - 1) / Q_SZ;

	/* Write side: binary and Gray pointers split so w_push_bin / w_push_gr <= 16 loads. */
	reg [P-1:0] w_bin, w_bin_p1;
	reg [P-1:0] w_gray, w_gray_p1;
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_gray_b, w_rgray2_b;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray2;

	/* Read side. */
	reg [P-1:0] r_bin, r_bin_p1;
	reg [P-1:0] r_gray, r_gray_p1;
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_gray_b, r_wgray2_b;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray2;

	wire [P-1:0] full_gray   = {~w_rgray2[P-1:P-2],   w_rgray2[P-3:0]};
	wire [P-1:0] full_gray_b = {~w_rgray2_b[P-1:P-2], w_rgray2_b[P-3:0]};
	assign w_ready = (w_gray != full_gray);
	wire w_push_gr  = w_valid && w_ready;
	wire w_push_bin = w_valid && (w_gray_b != full_gray_b);

	wire [P-1:0] w_bin_p2;
	wire unused_w_co;
	am_add #(.W(P)) u_w_bin (
		.a(w_bin_p1), .b({P{1'b0}}), .ci(1'b1), .s(w_bin_p2), .co(unused_w_co)
	);
	wire [P-1:0] w_gray_p2 = w_bin_p2 ^ (w_bin_p2 >> 1);

	always @(posedge w_clk) begin
		if (!w_rst_n) begin
			w_bin      <= {P{1'b0}};
			w_bin_p1   <= {{(P-1){1'b0}}, 1'b1};
			w_gray     <= {P{1'b0}};
			w_gray_p1  <= {{(P-1){1'b0}}, 1'b1};
			w_gray_b   <= {P{1'b0}};
			w_rgray1   <= {P{1'b0}};
			w_rgray2   <= {P{1'b0}};
			w_rgray2_b <= {P{1'b0}};
		end else begin
			if (w_push_bin) begin
				w_bin    <= w_bin_p1;
				w_bin_p1 <= w_bin_p2;
				w_gray_b <= w_gray_p1;
			end
			if (w_push_gr) begin
				w_gray    <= w_gray_p1;
				w_gray_p1 <= w_gray_p2;
			end
			w_rgray1   <= r_gray;
			w_rgray2   <= w_rgray1;
			w_rgray2_b <= w_rgray1;
		end
	end

	assign r_valid = (r_gray != r_wgray2);
	wire r_pop_gr  = r_valid && r_ready;
	wire r_pop_bin = (r_gray_b != r_wgray2_b) && r_ready;

	wire [P-1:0] r_bin_p2;
	wire unused_r_co;
	am_add #(.W(P)) u_r_bin (
		.a(r_bin_p1), .b({P{1'b0}}), .ci(1'b1), .s(r_bin_p2), .co(unused_r_co)
	);
	wire [P-1:0] r_gray_p2 = r_bin_p2 ^ (r_bin_p2 >> 1);

	always @(posedge r_clk) begin
		if (!r_rst_n) begin
			r_bin      <= {P{1'b0}};
			r_bin_p1   <= {{(P-1){1'b0}}, 1'b1};
			r_gray     <= {P{1'b0}};
			r_gray_p1  <= {{(P-1){1'b0}}, 1'b1};
			r_gray_b   <= {P{1'b0}};
			r_wgray1   <= {P{1'b0}};
			r_wgray2   <= {P{1'b0}};
			r_wgray2_b <= {P{1'b0}};
		end else begin
			if (r_pop_bin) begin
				r_bin    <= r_bin_p1;
				r_bin_p1 <= r_bin_p2;
				r_gray_b <= r_gray_p1;
			end
			if (r_pop_gr) begin
				r_gray    <= r_gray_p1;
				r_gray_p1 <= r_gray_p2;
			end
			r_wgray1   <= w_gray;
			r_wgray2   <= r_wgray1;
			r_wgray2_b <= r_wgray1;
		end
	end

	/* Tree-replicated datapath slices (mem_sl isolated from root w_push / r_pop). */
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_gray_q    [0:N_QUAD-1];
	(* ASYNC_REG = "TRUE", keep = "true", dont_touch = "true" *) reg [P-1:0] w_rgray1_q [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_rgray2_q  [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_gray_p1_q [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_bin_p1_q  [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_gray_q    [0:N_QUAD-1];
	(* ASYNC_REG = "TRUE", keep = "true", dont_touch = "true" *) reg [P-1:0] r_wgray1_q [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_wgray2_q  [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_gray_p1_q [0:N_QUAD-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_bin_p1_q  [0:N_QUAD-1];

	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_gray_g    [0:N_GRP-1];
	(* ASYNC_REG = "TRUE", keep = "true", dont_touch = "true" *) reg [P-1:0] w_rgray1_g [0:N_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_rgray2_g  [0:N_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_gray_p1_g [0:N_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2-1:0] w_bin_p1_g [0:N_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_gray_g    [0:N_GRP-1];
	(* ASYNC_REG = "TRUE", keep = "true", dont_touch = "true" *) reg [P-1:0] r_wgray1_g [0:N_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_wgray2_g  [0:N_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_gray_p1_g [0:N_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2-1:0] r_bin_p1_g [0:N_GRP-1];

	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_gray_sl   [0:N_SL-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] w_rgray2_sl [0:N_SL-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_gray_sl   [0:N_SL-1];
	(* keep = "true", dont_touch = "true" *) reg [P-1:0] r_wgray2_sl [0:N_SL-1];
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2-1:0] w_bin_sl [0:N_SL-1];
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2-1:0] r_bin_sl [0:N_SL-1];

	wire [N_QUAD-1:0] q_w_push, q_r_pop;
	wire [P-1:0]      w_bin_p2_q [0:N_QUAD-1];
	wire [P-1:0]      w_gray_p2_q [0:N_QUAD-1];
	wire [P-1:0]      r_bin_p2_q [0:N_QUAD-1];
	wire [P-1:0]      r_gray_p2_q [0:N_QUAD-1];
	wire [N_GRP-1:0]  g_w_push, g_r_pop;
	wire [N_SL-1:0]   sl_w_push, sl_r_pop;

	genvar gq, gg, gsl;
	generate
		for (gq = 0; gq < N_QUAD; gq = gq + 1) begin : g_quad
			wire [P-1:0] fg_q = {~w_rgray2_q[gq][P-1:P-2], w_rgray2_q[gq][P-3:0]};
			wire unused_wq_co, unused_rq_co;
			am_add #(.W(P)) u_wq_bin (
				.a(w_bin_p1_q[gq]), .b({P{1'b0}}), .ci(1'b1), .s(w_bin_p2_q[gq]), .co(unused_wq_co)
			);
			am_add #(.W(P)) u_rq_bin (
				.a(r_bin_p1_q[gq]), .b({P{1'b0}}), .ci(1'b1), .s(r_bin_p2_q[gq]), .co(unused_rq_co)
			);
			assign w_gray_p2_q[gq] = w_bin_p2_q[gq] ^ (w_bin_p2_q[gq] >> 1);
			assign r_gray_p2_q[gq] = r_bin_p2_q[gq] ^ (r_bin_p2_q[gq] >> 1);
			assign q_w_push[gq] = w_valid && (w_gray_q[gq] != fg_q);
			assign q_r_pop[gq]  = r_ready && (r_gray_q[gq] != r_wgray2_q[gq]);
			always @(posedge w_clk) begin
				if (!w_rst_n) begin
					w_gray_q[gq]    <= {P{1'b0}};
					w_rgray1_q[gq]  <= {P{1'b0}};
					w_rgray2_q[gq]  <= {P{1'b0}};
					w_gray_p1_q[gq] <= {{(P-1){1'b0}}, 1'b1};
					w_bin_p1_q[gq]  <= {{(P-1){1'b0}}, 1'b1};
				end else begin
					if (q_w_push[gq]) begin
						w_gray_q[gq]    <= w_gray_p1_q[gq];
						w_gray_p1_q[gq] <= w_gray_p2_q[gq];
						w_bin_p1_q[gq]  <= w_bin_p2_q[gq];
					end
					w_rgray1_q[gq] <= r_gray_q[gq];
					w_rgray2_q[gq] <= w_rgray1_q[gq];
				end
			end
			always @(posedge r_clk) begin
				if (!r_rst_n) begin
					r_gray_q[gq]    <= {P{1'b0}};
					r_wgray1_q[gq]  <= {P{1'b0}};
					r_wgray2_q[gq]  <= {P{1'b0}};
					r_gray_p1_q[gq] <= {{(P-1){1'b0}}, 1'b1};
					r_bin_p1_q[gq]  <= {{(P-1){1'b0}}, 1'b1};
				end else begin
					if (q_r_pop[gq]) begin
						r_gray_q[gq]    <= r_gray_p1_q[gq];
						r_gray_p1_q[gq] <= r_gray_p2_q[gq];
						r_bin_p1_q[gq]  <= r_bin_p2_q[gq];
					end
					r_wgray1_q[gq] <= w_gray_q[gq];
					r_wgray2_q[gq] <= r_wgray1_q[gq];
				end
			end
		end

		for (gg = 0; gg < N_GRP; gg = gg + 1) begin : g_grp
			localparam integer QIDX = gg / Q_SZ;
			wire [P-1:0] fg_g = {~w_rgray2_g[gg][P-1:P-2], w_rgray2_g[gg][P-3:0]};
			assign g_w_push[gg] = q_w_push[QIDX] && (w_gray_g[gg] != fg_g);
			assign g_r_pop[gg]  = q_r_pop[QIDX]  && (r_gray_g[gg] != r_wgray2_g[gg]);
			always @(posedge w_clk) begin
				if (!w_rst_n) begin
					w_gray_g[gg]    <= {P{1'b0}};
					w_rgray1_g[gg]  <= {P{1'b0}};
					w_rgray2_g[gg]  <= {P{1'b0}};
					w_gray_p1_g[gg] <= {{(P-1){1'b0}}, 1'b1};
					w_bin_p1_g[gg]  <= {{(DEPTH_LOG2-1){1'b0}}, 1'b1};
				end else begin
					if (g_w_push[gg]) begin
						w_gray_g[gg]    <= w_gray_p1_g[gg];
						w_gray_p1_g[gg] <= w_gray_p2_q[QIDX];
						w_bin_p1_g[gg]  <= w_bin_p2_q[QIDX][DEPTH_LOG2-1:0];
					end
					w_rgray1_g[gg] <= r_gray_g[gg];
					w_rgray2_g[gg] <= w_rgray1_g[gg];
				end
			end
			always @(posedge r_clk) begin
				if (!r_rst_n) begin
					r_gray_g[gg]    <= {P{1'b0}};
					r_wgray1_g[gg]  <= {P{1'b0}};
					r_wgray2_g[gg]  <= {P{1'b0}};
					r_gray_p1_g[gg] <= {{(P-1){1'b0}}, 1'b1};
					r_bin_p1_g[gg]  <= {{(DEPTH_LOG2-1){1'b0}}, 1'b1};
				end else begin
					if (g_r_pop[gg]) begin
						r_gray_g[gg]    <= r_gray_p1_g[gg];
						r_gray_p1_g[gg] <= r_gray_p2_q[QIDX];
						r_bin_p1_g[gg]  <= r_bin_p2_q[QIDX][DEPTH_LOG2-1:0];
					end
					r_wgray1_g[gg] <= w_gray_g[gg];
					r_wgray2_g[gg] <= r_wgray1_g[gg];
				end
			end
		end

		for (gsl = 0; gsl < N_SL; gsl = gsl + 1) begin : g_sl
			localparam integer GIDX = gsl / GRP_SZ;
			localparam integer QIDX = GIDX / Q_SZ;
			localparam integer LO = gsl * SL_W;
			localparam integer HI = ((gsl + 1) * SL_W > W) ? (W - 1) : ((gsl + 1) * SL_W - 1);
			localparam integer SW = HI - LO + 1;
			reg [SW-1:0] mem_sl [0:(1 << DEPTH_LOG2) - 1];
			wire [P-1:0] fg_sl = {~w_rgray2_sl[gsl][P-1:P-2], w_rgray2_sl[gsl][P-3:0]};
			assign sl_w_push[gsl] = g_w_push[GIDX] && (w_gray_sl[gsl] != fg_sl);
			assign sl_r_pop[gsl]  = q_r_pop[QIDX]  && (r_gray_sl[gsl] != r_wgray2_sl[gsl]);
			always @(posedge w_clk) begin
				if (!w_rst_n) begin
					w_gray_sl[gsl]   <= {P{1'b0}};
					w_rgray2_sl[gsl] <= {P{1'b0}};
					w_bin_sl[gsl]    <= {DEPTH_LOG2{1'b0}};
				end else begin
					if (sl_w_push[gsl]) begin
						w_gray_sl[gsl] <= w_gray_p1_g[GIDX];
						w_bin_sl[gsl]  <= w_bin_p1_g[GIDX];
					end
					w_rgray2_sl[gsl] <= w_rgray1_g[GIDX];
				end
			end
			always @(posedge w_clk) begin
				if (sl_w_push[gsl])
					mem_sl[w_bin_sl[gsl]] <= w_data[LO +: SW];
			end
			always @(posedge r_clk) begin
				if (!r_rst_n) begin
					r_gray_sl[gsl]   <= {P{1'b0}};
					r_wgray2_sl[gsl] <= {P{1'b0}};
					r_bin_sl[gsl]    <= {DEPTH_LOG2{1'b0}};
				end else begin
					if (sl_r_pop[gsl]) begin
						r_gray_sl[gsl] <= r_gray_p1_g[GIDX];
						r_bin_sl[gsl]  <= r_bin_p1_g[GIDX];
					end
					r_wgray2_sl[gsl] <= r_wgray1_g[GIDX];
				end
			end
			assign r_data[LO +: SW] = mem_sl[r_bin_sl[gsl]];
		end
	endgenerate
`else
	reg [W-1:0] mem [0:(1 << DEPTH_LOG2) - 1];

	/* Write side: binary and Gray pointers, the read pointer synchronised. */
	reg [P-1:0] w_bin;
	reg [P-1:0] w_gray;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray2;

	/* Read side. */
	reg [P-1:0] r_bin;
	reg [P-1:0] r_gray;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray2;

	wire w_push = w_valid && w_ready;
	wire [P-1:0] w_bin_next;
	wire unused_w_co;
	am_add #(.W(P)) u_w_bin (
		.a(w_bin), .b({P{1'b0}}), .ci(w_push), .s(w_bin_next), .co(unused_w_co)
	);
	wire [P-1:0] w_gray_next = w_bin_next ^ (w_bin_next >> 1);

	/* Full: the Gray write pointer equals the read pointer with the two
	 * top bits inverted. */
	wire [P-1:0] full_gray = {~w_rgray2[P-1:P-2], w_rgray2[P-3:0]};

	assign w_ready = w_gray != full_gray;

	always @(posedge w_clk) begin
		if (w_push)
			mem[w_bin[DEPTH_LOG2-1:0]] <= w_data;
	end

	always @(posedge w_clk) begin
		if (!w_rst_n) begin
			w_bin <= {P{1'b0}};
			w_gray <= {P{1'b0}};
			w_rgray1 <= {P{1'b0}};
			w_rgray2 <= {P{1'b0}};
		end else begin
			w_bin <= w_bin_next;
			w_gray <= w_gray_next;
			w_rgray1 <= r_gray;
			w_rgray2 <= w_rgray1;
		end
	end

	wire r_pop = r_valid && r_ready;
	wire [P-1:0] r_bin_next;
	wire unused_r_co;
	am_add #(.W(P)) u_r_bin (
		.a(r_bin), .b({P{1'b0}}), .ci(r_pop), .s(r_bin_next), .co(unused_r_co)
	);
	wire [P-1:0] r_gray_next = r_bin_next ^ (r_bin_next >> 1);

	assign r_valid = r_gray != r_wgray2;
	assign r_data = mem[r_bin[DEPTH_LOG2-1:0]];

	always @(posedge r_clk) begin
		if (!r_rst_n) begin
			r_bin <= {P{1'b0}};
			r_gray <= {P{1'b0}};
			r_wgray1 <= {P{1'b0}};
			r_wgray2 <= {P{1'b0}};
		end else begin
			r_bin <= r_bin_next;
			r_gray <= r_gray_next;
			r_wgray1 <= w_gray;
			r_wgray2 <= r_wgray1;
		end
	end
`endif
endmodule

`default_nettype wire
