/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fifo_key: am_fifo (first-word-fall-through, 2^DEPTH_LOG2 entries of
 * W bits) whose entries also keep a KEY_W-bit key, and that tells whether
 * an entry with a given key is in it: has = some entry now in the FIFO was
 * pushed with in_key == key (combinational, from the entries and key; an
 * entry popped in this cycle still counts, one pushed in this cycle does
 * not yet).  am_axi_master keeps the order keys of its outstanding bursts
 * in it.  A push and a pop in the same cycle are allowed when both are
 * possible.  count is the number of entries.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fifo_key #(
	parameter W = 8,
	parameter KEY_W = 8,
	parameter DEPTH_LOG2 = 2
) (
	input wire clk,
	input wire rst_n,
	input wire in_valid,
	output wire in_ready,
	input wire [W-1:0] in_data,
	input wire [KEY_W-1:0] in_key,
	output wire out_valid,
	input wire out_ready,
	output wire [W-1:0] out_data,
	output wire [DEPTH_LOG2:0] count,
	input wire [KEY_W-1:0] key,
	output wire has
);
	localparam D = 1 << DEPTH_LOG2;
	localparam [DEPTH_LOG2:0] DEPTH = D;

	reg [W-1:0] mem [0:D-1];
	reg [D*KEY_W-1:0] keys;	/* slot i's key at i * KEY_W */
	reg [D-1:0] full;	/* slot i holds an entry */
	reg [DEPTH_LOG2:0] wp;
	reg [DEPTH_LOG2:0] rp;

	wire [DEPTH_LOG2:0] used;
	wire unused_used_bo;
	am_sub #(.W(DEPTH_LOG2 + 1)) u_used (
		.a(wp), .b(rp), .bi(1'b0), .d(used), .bo(unused_used_bo)
	);
	reg not_full_r, not_empty_r;
	wire push = in_valid && not_full_r;
	wire pop = out_valid && out_ready;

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

	wire [DEPTH_LOG2:0] wp_xor_rp = wp_next ^ rp;
	wire next_full_on_push = wp_xor_rp[DEPTH_LOG2] && (wp_xor_rp[DEPTH_LOG2-1:0] == {DEPTH_LOG2{1'b0}});
	wire next_empty_on_pop = (rp_next == wp);

	assign count = used;
	assign in_ready = not_full_r;
	assign out_valid = not_empty_r;

	reg match;
	integer i;
	always @(*) begin
		match = 1'b0;
		for (i = 0; i < D; i = i + 1)
			if (full[i] && keys[i*KEY_W +: KEY_W] == key)
				match = 1'b1;
	end
	assign has = match;
`ifdef SYNTH_ASIC
	localparam integer GRP_SZ = 2;
	localparam integer N_GRP  = (D + GRP_SZ - 1) / GRP_SZ;
	localparam integer TOP_SZ = 4;
	localparam integer N_TOP  = (N_GRP + TOP_SZ - 1) / TOP_SZ;
	localparam integer M_SLW  = 4;
	localparam integer M_NSL  = (W + M_SLW - 1) / M_SLW;

	(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0] not_full_r_t, not_empty_r_t;
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2:0] wp_t [0:N_TOP-1];
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2:0] rp_t [0:N_TOP-1];
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] not_full_r_g;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] not_empty_r_g;
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2:0] wp_g [0:N_GRP-1];
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2:0] rp_g [0:N_GRP-1];

	(* keep = "true", dont_touch = "true" *) reg [M_NSL-1:0] not_full_r_msl, not_full_r_mslw, not_full_r_wp, not_empty_r_msl;
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2-1:0] wp_msl [0:M_NSL-1];
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2-1:0] rp_msl [0:M_NSL-1];

	(* keep = "true", dont_touch = "true" *) reg [D-1:0] not_full_r_k;
	(* keep = "true", dont_touch = "true" *) reg [D-1:0] not_empty_r_k;
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2-1:0] wp_k [0:D-1];
	(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2-1:0] rp_k [0:D-1];

	genvar gms;
	generate
		if (M_NSL == 1) begin : g_mem_single
			(* keep = "true", dont_touch = "true" *) reg not_full_r_m;
			wire push_m = in_valid && not_full_r_m;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					not_full_r_m <= 1'b1;
				else if (push && !pop)
					not_full_r_m <= !next_full_on_push;
				else if (!push && pop)
					not_full_r_m <= 1'b1;
			end
			always @(posedge clk) begin
				if (push_m)
					mem[wp[DEPTH_LOG2-1:0]] <= in_data;
			end
			assign out_data = mem[rp[DEPTH_LOG2-1:0]];
		end else begin : g_mem_sl
			wire [W-1:0] mem_out_w;
			for (gms = 0; gms < M_NSL; gms = gms + 1) begin : g_msl
				localparam integer LO = gms * M_SLW;
				localparam integer HI = ((gms + 1) * M_SLW > W) ? (W - 1) : ((gms + 1) * M_SLW - 1);
				localparam integer SW = HI - LO + 1;
				reg [SW-1:0] mem_sl [0:D-1];
				wire push_msl  = in_valid  && not_full_r_msl[gms];
				wire push_mslw = in_valid  && not_full_r_mslw[gms];
				wire push_wp   = in_valid  && not_full_r_wp[gms];
				wire pop_msl   = out_ready && not_empty_r_msl[gms];
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						not_full_r_msl[gms]  <= 1'b1;
						not_full_r_mslw[gms] <= 1'b1;
						not_full_r_wp[gms]   <= 1'b1;
						not_empty_r_msl[gms] <= 1'b0;
						wp_msl[gms] <= {DEPTH_LOG2{1'b0}};
						rp_msl[gms] <= {DEPTH_LOG2{1'b0}};
					end else begin
						if (push_wp)
							wp_msl[gms] <= wp_next[DEPTH_LOG2-1:0];
						if (pop_msl)
							rp_msl[gms] <= rp_next[DEPTH_LOG2-1:0];
						if (push_mslw && !pop_msl) begin
							not_full_r_msl[gms]  <= !next_full_on_push;
							not_full_r_mslw[gms] <= !next_full_on_push;
							not_full_r_wp[gms]   <= !next_full_on_push;
							not_empty_r_msl[gms] <= 1'b1;
						end else if (!push_mslw && pop_msl) begin
							not_full_r_msl[gms]  <= 1'b1;
							not_full_r_mslw[gms] <= 1'b1;
							not_full_r_wp[gms]   <= 1'b1;
							not_empty_r_msl[gms] <= !next_empty_on_pop;
						end
					end
				end
				always @(posedge clk) begin
					if (push_msl)
						mem_sl[wp_msl[gms]] <= in_data[LO +: SW];
				end
				assign mem_out_w[LO +: SW] = mem_sl[rp_msl[gms]];
			end
			assign out_data = mem_out_w;
		end
	endgenerate

	wire [DEPTH_LOG2:0] wp_next_t [0:N_TOP-1];
	wire [DEPTH_LOG2:0] rp_next_t [0:N_TOP-1];
	wire [N_TOP-1:0] next_full_t, next_empty_t, push_t, pop_t;
	wire [DEPTH_LOG2:0] wp_next_g [0:N_GRP-1];
	wire [DEPTH_LOG2:0] rp_next_g [0:N_GRP-1];
	wire [N_GRP-1:0] next_full_g;
	wire [N_GRP-1:0] next_empty_g;
	wire [N_GRP-1:0] push_g;
	wire [N_GRP-1:0] pop_g;

	genvar gt, gg, gk;
	generate
		for (gt = 0; gt < N_TOP; gt = gt + 1) begin : g_top
			wire unused_wpt_co, unused_rpt_co;
			am_add #(.W(DEPTH_LOG2 + 1)) u_wp_t (
				.a(wp_t[gt]), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1),
				.s(wp_next_t[gt]), .co(unused_wpt_co)
			);
			am_add #(.W(DEPTH_LOG2 + 1)) u_rp_t (
				.a(rp_t[gt]), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1),
				.s(rp_next_t[gt]), .co(unused_rpt_co)
			);
			wire [DEPTH_LOG2:0] x_t = wp_next_t[gt] ^ rp_t[gt];
			assign next_full_t[gt]  = x_t[DEPTH_LOG2] && (x_t[DEPTH_LOG2-1:0] == {DEPTH_LOG2{1'b0}});
			assign next_empty_t[gt] = (rp_next_t[gt] == wp_t[gt]);
			assign push_t[gt] = in_valid  && not_full_r_t[gt];
			assign pop_t[gt]  = out_ready && not_empty_r_t[gt];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					not_full_r_t[gt]  <= 1'b1;
					not_empty_r_t[gt] <= 1'b0;
					wp_t[gt]          <= {(DEPTH_LOG2 + 1){1'b0}};
					rp_t[gt]          <= {(DEPTH_LOG2 + 1){1'b0}};
				end else begin
					if (push_t[gt]) wp_t[gt] <= wp_next_t[gt];
					if (pop_t[gt])  rp_t[gt] <= rp_next_t[gt];
					if (push_t[gt] && !pop_t[gt]) begin
						not_full_r_t[gt]  <= !next_full_t[gt];
						not_empty_r_t[gt] <= 1'b1;
					end else if (!push_t[gt] && pop_t[gt]) begin
						not_full_r_t[gt]  <= 1'b1;
						not_empty_r_t[gt] <= !next_empty_t[gt];
					end
				end
			end
		end
		for (gg = 0; gg < N_GRP; gg = gg + 1) begin : g_grp
			localparam integer TIDX = gg / TOP_SZ;
			wire unused_wpg_co, unused_rpg_co;
			am_add #(.W(DEPTH_LOG2 + 1)) u_wp_g (
				.a(wp_g[gg]), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1),
				.s(wp_next_g[gg]), .co(unused_wpg_co)
			);
			am_add #(.W(DEPTH_LOG2 + 1)) u_rp_g (
				.a(rp_g[gg]), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1),
				.s(rp_next_g[gg]), .co(unused_rpg_co)
			);
			wire [DEPTH_LOG2:0] x_g = wp_next_g[gg] ^ rp_g[gg];
			assign next_full_g[gg]  = x_g[DEPTH_LOG2] && (x_g[DEPTH_LOG2-1:0] == {DEPTH_LOG2{1'b0}});
			assign next_empty_g[gg] = (rp_next_g[gg] == wp_g[gg]);
			assign push_g[gg] = push_t[TIDX] && not_full_r_g[gg];
			assign pop_g[gg]  = pop_t[TIDX]  && not_empty_r_g[gg];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					not_full_r_g[gg]  <= 1'b1;
					not_empty_r_g[gg] <= 1'b0;
					wp_g[gg]          <= {(DEPTH_LOG2 + 1){1'b0}};
					rp_g[gg]          <= {(DEPTH_LOG2 + 1){1'b0}};
				end else begin
					if (push_g[gg])
						wp_g[gg] <= wp_next_g[gg];
					if (pop_g[gg])
						rp_g[gg] <= rp_next_g[gg];
					if (push_g[gg] && !pop_g[gg]) begin
						not_full_r_g[gg]  <= !next_full_g[gg];
						not_empty_r_g[gg] <= 1'b1;
					end else if (!push_g[gg] && pop_g[gg]) begin
						not_full_r_g[gg]  <= 1'b1;
						not_empty_r_g[gg] <= !next_empty_g[gg];
					end
				end
			end
		end

		for (gk = 0; gk < D; gk = gk + 1) begin : g_slot
			localparam integer GIDX = gk / GRP_SZ;
			wire push_k = push_g[GIDX] && not_full_r_k[gk];
			wire pop_k  = pop_g[GIDX]  && not_empty_r_k[gk];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					not_full_r_k[gk]  <= 1'b1;
					not_empty_r_k[gk] <= 1'b0;
					wp_k[gk]          <= {DEPTH_LOG2{1'b0}};
					rp_k[gk]          <= {DEPTH_LOG2{1'b0}};
					full[gk]          <= 1'b0;
					keys[gk*KEY_W +: KEY_W] <= {KEY_W{1'b0}};
				end else begin
					if (push_k)
						wp_k[gk] <= wp_next_g[GIDX][DEPTH_LOG2-1:0];
					if (pop_k)
						rp_k[gk] <= rp_next_g[GIDX][DEPTH_LOG2-1:0];
					if (push_k && !pop_k) begin
						not_full_r_k[gk]  <= !next_full_g[GIDX];
						not_empty_r_k[gk] <= 1'b1;
					end else if (!push_k && pop_k) begin
						not_full_r_k[gk]  <= 1'b1;
						not_empty_r_k[gk] <= !next_empty_g[GIDX];
					end
					if (pop_k && rp_k[gk] == gk[DEPTH_LOG2-1:0])
						full[gk] <= 1'b0;
					if (push_k && wp_k[gk] == gk[DEPTH_LOG2-1:0]) begin
						full[gk] <= 1'b1;
						keys[gk*KEY_W +: KEY_W] <= in_key;
					end
				end
			end
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wp <= {(DEPTH_LOG2 + 1){1'b0}};
			rp <= {(DEPTH_LOG2 + 1){1'b0}};
			not_full_r <= 1'b1;
			not_empty_r <= 1'b0;
		end else begin
			if (push)
				wp <= wp_next;
			if (pop)
				rp <= rp_next;
			if (push && !pop) begin
				not_full_r <= !next_full_on_push;
				not_empty_r <= 1'b1;
			end else if (!push && pop) begin
				not_full_r <= 1'b1;
				not_empty_r <= (rp_next != wp);
			end
		end
	end
`else
	assign out_data = mem[rp[DEPTH_LOG2-1:0]];

	always @(posedge clk) begin
		if (push)
			mem[wp[DEPTH_LOG2-1:0]] <= in_data;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wp <= {(DEPTH_LOG2 + 1){1'b0}};
			rp <= {(DEPTH_LOG2 + 1){1'b0}};
			full <= {D{1'b0}};
			keys <= {(D * KEY_W){1'b0}};
			not_full_r <= 1'b1;
			not_empty_r <= 1'b0;
		end else begin
			if (push)
				wp <= wp_next;
			if (pop)
				rp <= rp_next;
			if (push && !pop) begin
				not_full_r <= !next_full_on_push;
				not_empty_r <= 1'b1;
			end else if (!push && pop) begin
				not_full_r <= 1'b1;
				not_empty_r <= (rp_next != wp);
			end
			for (i = 0; i < D; i = i + 1) begin
				if (pop && rp[DEPTH_LOG2-1:0] == i[DEPTH_LOG2-1:0])
					full[i] <= 1'b0;
				if (push && wp[DEPTH_LOG2-1:0] == i[DEPTH_LOG2-1:0]) begin
					full[i] <= 1'b1;
					keys[i*KEY_W +: KEY_W] <= in_key;
				end
			end
		end
	end
`endif
endmodule

`default_nettype wire
