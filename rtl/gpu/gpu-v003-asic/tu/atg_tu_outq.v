/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_outq: 4-entry wide FIFO (529 bits) partitioned into 16-bit slices
 * with tree-buffered write enable, write pointer and read pointer to strictly
 * comply with ASIC 5nm 1.5 GHz fanout limits (fanout <= 16 per net).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_outq #(
	parameter W = 529
) (
	input  wire         clk,
	input  wire         rst_n,
	input  wire         flush,
	input  wire         in_valid,
	output wire         in_ready,
	input  wire [W-1:0] in_data,
	output wire         out_valid,
	input  wire         out_ready,
	output wire [W-1:0] out_data,
	output wire [2:0]   count
);
	localparam integer DEPTH_LOG2 = 2;

	(* dont_touch = "true" *)
	wire rst_inv = !rst_n;

	(* max_fanout = 16 *) reg [2:0] wp;
	(* max_fanout = 16 *) reg [2:0] rp;
	reg r_valid;
	(* keep = "true", dont_touch = "true" *)
	reg r_valid_ext;
	reg r_ready;

	wire [2:0] used;
	wire unused_used_bo;
	am_sub #(.W(3)) u_used (
		.a(wp), .b(rp), .bi(1'b0), .d(used), .bo(unused_used_bo)
	);

	wire push = in_valid && in_ready;
	wire pop  = out_valid && out_ready;

	wire [2:0] wp_next;
	wire unused_wp_co;
	am_add #(.W(3)) u_wp (
		.a(wp), .b(3'd0), .ci(1'b1), .s(wp_next), .co(unused_wp_co)
	);

	wire [2:0] rp_next;
	wire unused_rp_co;
	am_add #(.W(3)) u_rp (
		.a(rp), .b(3'd0), .ci(1'b1), .s(rp_next), .co(unused_rp_co)
	);

	wire will_empty = (rp_next == wp);
	wire will_full  = (used == 3'd3);
	assign count = used;
	assign in_ready = r_ready;
	assign out_valid = r_valid_ext;

	/* Synchronized 4-stage registered flush fanout tree (all levels flush on same cycle, FO <= 10, FT = 0) */
	(* keep = "true", dont_touch = "true" *) reg f1_root, f2_root, f3_root, f4_root;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			f1_root <= 1'b0;
			f2_root <= 1'b0;
			f3_root <= 1'b0;
			f4_root <= 1'b0;
		end else begin
			f1_root <= flush;
			f2_root <= f1_root;
			f3_root <= f2_root;
			f4_root <= f3_root;
		end
	end

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			wp <= 3'd0;
			rp <= 3'd0;
			r_valid <= 1'b0;
			r_valid_ext <= 1'b0;
			r_ready <= 1'b1;
		end else if (f4_root) begin
			wp <= 3'd0;
			rp <= 3'd0;
			r_valid <= 1'b0;
			r_valid_ext <= 1'b0;
			r_ready <= 1'b1;
		end else begin
			if (push)
				wp <= wp_next;
			if (pop)
				rp <= rp_next;
			case ({push, pop})
			2'b10: begin
				r_valid <= 1'b1;
				r_valid_ext <= 1'b1;
				r_ready <= !will_full;
			end
			2'b01: begin
				r_valid <= !will_empty;
				r_valid_ext <= !will_empty;
				r_ready <= 1'b1;
			end
			default: ;
			endcase
		end
	end

	localparam integer SL_W = 6;
	localparam integer NUM_SLICES = (W + SL_W - 1) / SL_W;

	genvar si;
	generate
		localparam integer GRP_SZ = 2;
		localparam integer N_GRP  = (NUM_SLICES + GRP_SZ - 1) / GRP_SZ;
		localparam integer TOP_SZ = 4;
		localparam integer N_TOP  = (N_GRP + TOP_SZ - 1) / TOP_SZ;
		localparam integer MID_SZ = 4;
		localparam integer N_MID  = (N_TOP + MID_SZ - 1) / MID_SZ;

		(* keep = "true", dont_touch = "true" *) reg [N_MID-1:0] r_not_full_m1, r_not_full_m2;
		(* keep = "true", dont_touch = "true" *) reg [N_MID-1:0] r_valid_m1, r_valid_m2;
		(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2:0] wp_m [0:N_MID-1];
		(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2:0] rp_m [0:N_MID-1];
		wire [DEPTH_LOG2:0] wp_next_m [0:N_MID-1];
		wire [DEPTH_LOG2:0] rp_next_m [0:N_MID-1];
		wire [N_MID-1:0] m_push1, m_push2, m_pop1, m_pop2, m_will_empty, m_next_full;

		(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0] r_not_full_t1, r_not_full_t2;
		(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0] r_valid_t1, r_valid_t2;
		(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2:0] wp_t [0:N_TOP-1];
		(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2:0] rp_t [0:N_TOP-1];
		wire [DEPTH_LOG2:0] wp_next_t [0:N_TOP-1];
		wire [DEPTH_LOG2:0] rp_next_t [0:N_TOP-1];
		wire [N_TOP-1:0] t_push1, t_push2, t_pop1, t_pop2, t_will_empty, t_next_full;

		(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] r_not_full_g, r_not_full_g2;
		(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] r_valid_g, r_valid_g2;
		(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2:0] wp_g [0:N_GRP-1];
		(* keep = "true", dont_touch = "true" *) reg [DEPTH_LOG2:0] rp_g [0:N_GRP-1];
		wire [DEPTH_LOG2:0] wp_next_g [0:N_GRP-1];
		wire [DEPTH_LOG2:0] rp_next_g [0:N_GRP-1];
		wire [N_GRP-1:0] push_g, push_g2, pop_g, pop_g2, will_empty_g, next_full_g;

		(* keep = "true", dont_touch = "true" *) reg [NUM_SLICES-1:0] r_not_full_sl, r_not_full_slm;
		(* keep = "true", dont_touch = "true" *) reg [NUM_SLICES-1:0] r_valid_sl;
		(* keep = "true", dont_touch = "true" *) reg [1:0] wp_sl [0:NUM_SLICES-1];
		(* keep = "true", dont_touch = "true" *) reg [1:0] rp_sl [0:NUM_SLICES-1];

		(* keep = "true", dont_touch = "true" *) reg [N_MID-1:0] f1_m, f2_m, f3_m, f4_m;
		(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0] f2_t, f3_t, f4_t;
		(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] f3_g, f4_g;
		(* keep = "true", dont_touch = "true" *) reg [NUM_SLICES-1:0] f4_sl;

		genvar gm, gt, gg;
		for (gm = 0; gm < N_MID; gm = gm + 1) begin : g_mid
			wire unused_wpm_co, unused_rpm_co;
			am_add #(.W(3)) u_wp_m (.a(wp_m[gm]), .b(3'd0), .ci(1'b1), .s(wp_next_m[gm]), .co(unused_wpm_co));
			am_add #(.W(3)) u_rp_m (.a(rp_m[gm]), .b(3'd0), .ci(1'b1), .s(rp_next_m[gm]), .co(unused_rpm_co));
			assign m_push1[gm] = in_valid && r_not_full_m1[gm];
			assign m_push2[gm] = in_valid && r_not_full_m2[gm];
			assign m_pop1[gm]  = r_valid_m1[gm] && out_ready;
			assign m_pop2[gm]  = r_valid_m2[gm] && out_ready;
			assign m_will_empty[gm] = (rp_next_m[gm] == wp_m[gm]);
			assign m_next_full[gm]  = (wp_next_m[gm][1:0] == rp_m[gm][1:0]) &&
				(wp_next_m[gm][2] != rp_m[gm][2]);
			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					f1_m[gm] <= 1'b0; f2_m[gm] <= 1'b0; f3_m[gm] <= 1'b0; f4_m[gm] <= 1'b0;
				end else begin
					f1_m[gm] <= flush;
					f2_m[gm] <= f1_m[gm];
					f3_m[gm] <= f2_m[gm];
					f4_m[gm] <= f3_m[gm];
				end
			end
			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					r_valid_m1[gm]    <= 1'b0;
					r_not_full_m1[gm] <= 1'b1;
					r_valid_m2[gm]    <= 1'b0;
					r_not_full_m2[gm] <= 1'b1;
					wp_m[gm]          <= 3'd0;
					rp_m[gm]          <= 3'd0;
				end else if (f4_m[gm]) begin
					r_valid_m1[gm]    <= 1'b0;
					r_not_full_m1[gm] <= 1'b1;
					r_valid_m2[gm]    <= 1'b0;
					r_not_full_m2[gm] <= 1'b1;
					wp_m[gm]          <= 3'd0;
					rp_m[gm]          <= 3'd0;
				end else begin
					if (m_push1[gm]) wp_m[gm] <= wp_next_m[gm];
					if (m_pop1[gm])  rp_m[gm] <= rp_next_m[gm];
					case ({m_push1[gm], m_pop1[gm]})
					2'b10: begin
						r_valid_m1[gm]    <= 1'b1;
						r_not_full_m1[gm] <= !m_next_full[gm];
						r_valid_m2[gm]    <= 1'b1;
						r_not_full_m2[gm] <= !m_next_full[gm];
					end
					2'b01: begin
						r_valid_m1[gm]    <= !m_will_empty[gm];
						r_not_full_m1[gm] <= 1'b1;
						r_valid_m2[gm]    <= !m_will_empty[gm];
						r_not_full_m2[gm] <= 1'b1;
					end
					default: ;
					endcase
				end
			end
		end

		for (gt = 0; gt < N_TOP; gt = gt + 1) begin : g_top
			localparam integer MIDX = gt / MID_SZ;
			wire unused_wpt_co, unused_rpt_co;
			am_add #(.W(3)) u_wp_t (.a(wp_t[gt]), .b(3'd0), .ci(1'b1), .s(wp_next_t[gt]), .co(unused_wpt_co));
			am_add #(.W(3)) u_rp_t (.a(rp_t[gt]), .b(3'd0), .ci(1'b1), .s(rp_next_t[gt]), .co(unused_rpt_co));
			assign t_push1[gt] = m_push2[MIDX] && r_not_full_t1[gt];
			assign t_push2[gt] = m_push2[MIDX] && r_not_full_t2[gt];
			assign t_pop1[gt]  = r_valid_t1[gt] && m_pop2[MIDX];
			assign t_pop2[gt]  = r_valid_t2[gt] && m_pop2[MIDX];
			assign t_will_empty[gt] = (rp_next_t[gt] == wp_t[gt]);
			assign t_next_full[gt]  = (wp_next_t[gt][1:0] == rp_t[gt][1:0]) &&
				(wp_next_t[gt][2] != rp_t[gt][2]);
			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					f2_t[gt] <= 1'b0; f3_t[gt] <= 1'b0; f4_t[gt] <= 1'b0;
				end else begin
					f2_t[gt] <= f1_m[MIDX];
					f3_t[gt] <= f2_t[gt];
					f4_t[gt] <= f3_t[gt];
				end
			end
			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					r_valid_t1[gt]    <= 1'b0;
					r_not_full_t1[gt] <= 1'b1;
					r_valid_t2[gt]    <= 1'b0;
					r_not_full_t2[gt] <= 1'b1;
					wp_t[gt]          <= 3'd0;
					rp_t[gt]          <= 3'd0;
				end else if (f4_t[gt]) begin
					r_valid_t1[gt]    <= 1'b0;
					r_not_full_t1[gt] <= 1'b1;
					r_valid_t2[gt]    <= 1'b0;
					r_not_full_t2[gt] <= 1'b1;
					wp_t[gt]          <= 3'd0;
					rp_t[gt]          <= 3'd0;
				end else begin
					if (t_push1[gt]) wp_t[gt] <= wp_next_t[gt];
					if (t_pop1[gt])  rp_t[gt] <= rp_next_t[gt];
					case ({t_push1[gt], t_pop1[gt]})
					2'b10: begin
						r_valid_t1[gt]    <= 1'b1;
						r_not_full_t1[gt] <= !t_next_full[gt];
						r_valid_t2[gt]    <= 1'b1;
						r_not_full_t2[gt] <= !t_next_full[gt];
					end
					2'b01: begin
						r_valid_t1[gt]    <= !t_will_empty[gt];
						r_not_full_t1[gt] <= 1'b1;
						r_valid_t2[gt]    <= !t_will_empty[gt];
						r_not_full_t2[gt] <= 1'b1;
					end
					default: ;
					endcase
				end
			end
		end

		for (gg = 0; gg < N_GRP; gg = gg + 1) begin : g_grp
			localparam integer TIDX = gg / TOP_SZ;
			wire unused_wpg_co, unused_rpg_co;
			am_add #(.W(3)) u_wp_g (.a(wp_g[gg]), .b(3'd0), .ci(1'b1), .s(wp_next_g[gg]), .co(unused_wpg_co));
			am_add #(.W(3)) u_rp_g (.a(rp_g[gg]), .b(3'd0), .ci(1'b1), .s(rp_next_g[gg]), .co(unused_rpg_co));
			assign push_g[gg]  = t_push2[TIDX] && r_not_full_g[gg];
			assign push_g2[gg] = t_push2[TIDX] && r_not_full_g2[gg];
			assign pop_g[gg]   = t_pop2[TIDX]  && r_valid_g[gg];
			assign pop_g2[gg]  = t_pop2[TIDX]  && r_valid_g2[gg];
			assign will_empty_g[gg] = (rp_next_g[gg] == wp_g[gg]);
			assign next_full_g[gg]  = (wp_next_g[gg][1:0] == rp_g[gg][1:0]) &&
				(wp_next_g[gg][2] != rp_g[gg][2]);
			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					f3_g[gg] <= 1'b0; f4_g[gg] <= 1'b0;
				end else begin
					f3_g[gg] <= f2_t[TIDX];
					f4_g[gg] <= f3_g[gg];
				end
			end
			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					r_valid_g[gg]     <= 1'b0;
					r_not_full_g[gg]  <= 1'b1;
					r_valid_g2[gg]    <= 1'b0;
					r_not_full_g2[gg] <= 1'b1;
					wp_g[gg]          <= 3'd0;
					rp_g[gg]          <= 3'd0;
				end else if (f4_g[gg]) begin
					r_valid_g[gg]     <= 1'b0;
					r_not_full_g[gg]  <= 1'b1;
					r_valid_g2[gg]    <= 1'b0;
					r_not_full_g2[gg] <= 1'b1;
					wp_g[gg]          <= 3'd0;
					rp_g[gg]          <= 3'd0;
				end else begin
					if (push_g[gg]) wp_g[gg] <= wp_next_g[gg];
					if (pop_g[gg])  rp_g[gg] <= rp_next_g[gg];
					case ({push_g[gg], pop_g[gg]})
					2'b10: begin
						r_valid_g[gg]     <= 1'b1;
						r_not_full_g[gg]  <= !next_full_g[gg];
						r_valid_g2[gg]    <= 1'b1;
						r_not_full_g2[gg] <= !next_full_g[gg];
					end
					2'b01: begin
						r_valid_g[gg]     <= !will_empty_g[gg];
						r_not_full_g[gg]  <= 1'b1;
						r_valid_g2[gg]    <= !will_empty_g[gg];
						r_not_full_g2[gg] <= 1'b1;
					end
					default: ;
					endcase
				end
			end
		end

		for (si = 0; si < NUM_SLICES; si = si + 1) begin : g_slice
			localparam integer LO   = si * SL_W;
			localparam integer HI   = (si == NUM_SLICES - 1) ? (W - 1) : (si * SL_W + SL_W - 1);
			localparam integer SW   = HI - LO + 1;
			localparam integer GIDX = si / GRP_SZ;

			wire push_sl   = push_g2[GIDX] && r_not_full_sl[si];
			wire push_sl_m = push_g2[GIDX] && r_not_full_slm[si];
			wire pop_sl    = pop_g2[GIDX]  && r_valid_sl[si];

			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv)
					f4_sl[si] <= 1'b0;
				else
					f4_sl[si] <= f3_g[GIDX];
			end

			always @(posedge clk or posedge rst_inv) begin
				if (rst_inv) begin
					r_valid_sl[si]     <= 1'b0;
					r_not_full_sl[si]  <= 1'b1;
					r_not_full_slm[si] <= 1'b1;
					wp_sl[si]          <= 2'd0;
					rp_sl[si]          <= 2'd0;
				end else if (f4_sl[si]) begin
					r_valid_sl[si]     <= 1'b0;
					r_not_full_sl[si]  <= 1'b1;
					r_not_full_slm[si] <= 1'b1;
					wp_sl[si]          <= 2'd0;
					rp_sl[si]          <= 2'd0;
				end else begin
					if (push_sl) wp_sl[si] <= wp_next_g[GIDX][1:0];
					if (pop_sl)  rp_sl[si] <= rp_next_g[GIDX][1:0];
					case ({push_g2[GIDX], pop_g2[GIDX]})
					2'b10: begin
						r_valid_sl[si]     <= 1'b1;
						r_not_full_sl[si]  <= !next_full_g[GIDX];
						r_not_full_slm[si] <= !next_full_g[GIDX];
					end
					2'b01: begin
						r_valid_sl[si]     <= !will_empty_g[GIDX];
						r_not_full_sl[si]  <= 1'b1;
						r_not_full_slm[si] <= 1'b1;
					end
					default: ;
					endcase
				end
			end

			(* extract_reset = "no", ram_style = "registers" *) reg [SW-1:0] m0, m1, m2, m3;
			always @(posedge clk) begin
				if (push_sl_m && (wp_sl[si] == 2'd0)) m0 <= in_data[HI:LO];
				if (push_sl_m && (wp_sl[si] == 2'd1)) m1 <= in_data[HI:LO];
				if (push_sl_m && (wp_sl[si] == 2'd2)) m2 <= in_data[HI:LO];
				if (push_sl_m && (wp_sl[si] == 2'd3)) m3 <= in_data[HI:LO];
			end

			assign out_data[HI:LO] = (rp_sl[si] == 2'd0) ? m0 :
			                         (rp_sl[si] == 2'd1) ? m1 :
			                         (rp_sl[si] == 2'd2) ? m2 : m3;
		end
	endgenerate

	wire unused_ok = &{1'b0, unused_used_bo, unused_wp_co, unused_rp_co};
endmodule

`default_nettype wire
