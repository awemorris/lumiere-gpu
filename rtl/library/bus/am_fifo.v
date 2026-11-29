/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fifo: a synchronous first-word-fall-through FIFO of 2^DEPTH_LOG2
 * entries of W bits, in distributed RAM.  in_ready is "not full",
 * out_valid "not empty"; out_data is the oldest entry while out_valid.
 * A push and a pop in the same cycle are allowed when both are possible.
 * count is the number of entries.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fifo #(
	parameter W = 8,
	parameter DEPTH_LOG2 = 2
) (
	input wire clk,
	input wire rst_n,
	input wire in_valid,
	output wire in_ready,
	input wire [W-1:0] in_data,
	output wire out_valid,
	input wire out_ready,
	output wire [W-1:0] out_data,
	output wire [DEPTH_LOG2:0] count
);
	localparam [DEPTH_LOG2:0] DEPTH = 1 << DEPTH_LOG2;

	reg [DEPTH_LOG2:0] wp;
	reg [DEPTH_LOG2:0] rp;

	wire [DEPTH_LOG2:0] used;
	wire unused_used_bo;
	am_sub #(.W(DEPTH_LOG2 + 1)) u_used (
		.a(wp), .b(rp), .bi(1'b0), .d(used), .bo(unused_used_bo)
	);
	wire push = in_valid && in_ready;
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

	reg r_valid;
	reg r_not_full;
	wire will_empty = (rp_next == wp);
	assign count = used;
	assign in_ready = r_not_full;
	assign out_valid = r_valid;

`ifdef SYNTH_ASIC
	localparam integer SL_W = 6;
	localparam integer N_SL = (W + SL_W - 1) / SL_W;
`else
	localparam integer SL_W = 16;
	localparam integer N_SL = (W > 16) ? ((W + 15) / 16) : 1;
`endif
	genvar gsl;
	generate
		if (N_SL == 1) begin : g_single
			reg [W-1:0] mem [0:(1 << DEPTH_LOG2) - 1];
`ifdef SYNTH_ASIC
			(* keep = "true", dont_touch = "true" *) reg r_not_full_m;
			wire push_m = in_valid && r_not_full_m;
			wire next_full_m = (wp_next[DEPTH_LOG2-1:0] == rp[DEPTH_LOG2-1:0]) &&
				(wp_next[DEPTH_LOG2] != rp[DEPTH_LOG2]);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_not_full_m <= 1'b1;
				else if (push && !pop)
					r_not_full_m <= !next_full_m;
				else if (!push && pop)
					r_not_full_m <= 1'b1;
			end
			always @(posedge clk) begin
				if (push_m)
					mem[wp[DEPTH_LOG2-1:0]] <= in_data;
			end
`else
			always @(posedge clk) begin
				if (push)
					mem[wp[DEPTH_LOG2-1:0]] <= in_data;
			end
`endif
			assign out_data = mem[rp[DEPTH_LOG2-1:0]];
		end else begin : g_sliced
			(* equivalent_register_removal = "no" *) reg [DEPTH_LOG2-1:0] wp_sl [0:N_SL-1];
			(* equivalent_register_removal = "no" *) reg [DEPTH_LOG2-1:0] rp_sl [0:N_SL-1];
`ifdef SYNTH_ASIC
			(* keep = "true", dont_touch = "true" *) reg [N_SL-1:0] r_not_full_sl, r_not_full_slm;
			(* keep = "true", dont_touch = "true" *) reg [N_SL-1:0] r_valid_sl;
			localparam integer GRP_SZ = 2;
			localparam integer N_GRP  = (N_SL + GRP_SZ - 1) / GRP_SZ;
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
			wire [N_GRP-1:0] push_g, push_g2;
			wire [N_GRP-1:0] pop_g, pop_g2;
			wire [N_GRP-1:0] will_empty_g;
			wire [N_GRP-1:0] next_full_g;
			genvar gm, gt, gg;
			for (gm = 0; gm < N_MID; gm = gm + 1) begin : g_mid
				wire unused_wpm_co, unused_rpm_co;
				am_add #(.W(DEPTH_LOG2 + 1)) u_wp_m (
					.a(wp_m[gm]), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1),
					.s(wp_next_m[gm]), .co(unused_wpm_co)
				);
				am_add #(.W(DEPTH_LOG2 + 1)) u_rp_m (
					.a(rp_m[gm]), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1),
					.s(rp_next_m[gm]), .co(unused_rpm_co)
				);
				assign m_push1[gm] = in_valid && r_not_full_m1[gm];
				assign m_push2[gm] = in_valid && r_not_full_m2[gm];
				assign m_pop1[gm]  = r_valid_m1[gm] && out_ready;
				assign m_pop2[gm]  = r_valid_m2[gm] && out_ready;
				assign m_will_empty[gm] = (rp_next_m[gm] == wp_m[gm]);
				assign m_next_full[gm]  = (wp_next_m[gm][DEPTH_LOG2-1:0] == rp_m[gm][DEPTH_LOG2-1:0]) &&
					(wp_next_m[gm][DEPTH_LOG2] != rp_m[gm][DEPTH_LOG2]);
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						r_valid_m1[gm]    <= 1'b0;
						r_not_full_m1[gm] <= 1'b1;
						r_valid_m2[gm]    <= 1'b0;
						r_not_full_m2[gm] <= 1'b1;
						wp_m[gm]          <= {(DEPTH_LOG2 + 1){1'b0}};
						rp_m[gm]          <= {(DEPTH_LOG2 + 1){1'b0}};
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
				am_add #(.W(DEPTH_LOG2 + 1)) u_wp_t (
					.a(wp_t[gt]), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1),
					.s(wp_next_t[gt]), .co(unused_wpt_co)
				);
				am_add #(.W(DEPTH_LOG2 + 1)) u_rp_t (
					.a(rp_t[gt]), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1),
					.s(rp_next_t[gt]), .co(unused_rpt_co)
				);
				assign t_push1[gt] = m_push2[MIDX] && r_not_full_t1[gt];
				assign t_push2[gt] = m_push2[MIDX] && r_not_full_t2[gt];
				assign t_pop1[gt]  = r_valid_t1[gt] && m_pop2[MIDX];
				assign t_pop2[gt]  = r_valid_t2[gt] && m_pop2[MIDX];
				assign t_will_empty[gt] = (rp_next_t[gt] == wp_t[gt]);
				assign t_next_full[gt]  = (wp_next_t[gt][DEPTH_LOG2-1:0] == rp_t[gt][DEPTH_LOG2-1:0]) &&
					(wp_next_t[gt][DEPTH_LOG2] != rp_t[gt][DEPTH_LOG2]);
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						r_valid_t1[gt]    <= 1'b0;
						r_not_full_t1[gt] <= 1'b1;
						r_valid_t2[gt]    <= 1'b0;
						r_not_full_t2[gt] <= 1'b1;
						wp_t[gt]          <= {(DEPTH_LOG2 + 1){1'b0}};
						rp_t[gt]          <= {(DEPTH_LOG2 + 1){1'b0}};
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
				am_add #(.W(DEPTH_LOG2 + 1)) u_wp_g (
					.a(wp_g[gg]), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1),
					.s(wp_next_g[gg]), .co(unused_wpg_co)
				);
				am_add #(.W(DEPTH_LOG2 + 1)) u_rp_g (
					.a(rp_g[gg]), .b({(DEPTH_LOG2 + 1){1'b0}}), .ci(1'b1),
					.s(rp_next_g[gg]), .co(unused_rpg_co)
				);
				assign push_g[gg]  = t_push2[TIDX] && r_not_full_g[gg];
				assign push_g2[gg] = t_push2[TIDX] && r_not_full_g2[gg];
				assign pop_g[gg]   = t_pop2[TIDX]  && r_valid_g[gg];
				assign pop_g2[gg]  = t_pop2[TIDX]  && r_valid_g2[gg];
				assign will_empty_g[gg] = (rp_next_g[gg] == wp_g[gg]);
				assign next_full_g[gg]  = (wp_next_g[gg][DEPTH_LOG2-1:0] == rp_g[gg][DEPTH_LOG2-1:0]) &&
					(wp_next_g[gg][DEPTH_LOG2] != rp_g[gg][DEPTH_LOG2]);
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						r_valid_g[gg]     <= 1'b0;
						r_not_full_g[gg]  <= 1'b1;
						r_valid_g2[gg]    <= 1'b0;
						r_not_full_g2[gg] <= 1'b1;
						wp_g[gg]          <= {(DEPTH_LOG2 + 1){1'b0}};
						rp_g[gg]          <= {(DEPTH_LOG2 + 1){1'b0}};
					end else begin
						if (push_g[gg])
							wp_g[gg] <= wp_next_g[gg];
						if (pop_g[gg])
							rp_g[gg] <= rp_next_g[gg];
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
`endif
			wire push_sl [0:N_SL-1];
			wire pop_sl  [0:N_SL-1];
			for (gsl = 0; gsl < N_SL; gsl = gsl + 1) begin : g_sl
				localparam integer LO = gsl * SL_W;
				localparam integer HI = ((gsl + 1) * SL_W > W) ? (W - 1) : ((gsl + 1) * SL_W - 1);
				localparam integer SW = HI - LO + 1;
				(* ram_style = "distributed" *) reg [SW-1:0] sl_mem [0:(1 << DEPTH_LOG2) - 1];
`ifdef SYNTH_KINTEX7
				(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_psl (.I0(in_valid), .I1(r_not_full), .O(push_sl[gsl]));
				(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_ppl (.I0(r_valid), .I1(out_ready), .O(pop_sl[gsl]));
`elsif SYNTH_KINTEX_ULTRASCALE
				(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_psl (.I0(in_valid), .I1(r_not_full), .O(push_sl[gsl]));
				(* dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_ppl (.I0(r_valid), .I1(out_ready), .O(pop_sl[gsl]));
`elsif SYNTH_ASIC
				localparam integer GIDX = gsl / GRP_SZ;
				wire push_sl_m = push_g2[GIDX] && r_not_full_slm[gsl];
				assign push_sl[gsl] = push_g2[GIDX] && r_not_full_sl[gsl];
				assign pop_sl[gsl]  = pop_g2[GIDX]  && r_valid_sl[gsl];
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						r_valid_sl[gsl]     <= 1'b0;
						r_not_full_sl[gsl]  <= 1'b1;
						r_not_full_slm[gsl] <= 1'b1;
					end else begin
						case ({push_g2[GIDX], pop_g2[GIDX]})
						2'b10: begin
							r_valid_sl[gsl]     <= 1'b1;
							r_not_full_sl[gsl]  <= !next_full_g[GIDX];
							r_not_full_slm[gsl] <= !next_full_g[GIDX];
						end
						2'b01: begin
							r_valid_sl[gsl]     <= !will_empty_g[GIDX];
							r_not_full_sl[gsl]  <= 1'b1;
							r_not_full_slm[gsl] <= 1'b1;
						end
						default: ;
						endcase
					end
				end
`else
				assign push_sl[gsl] = in_valid && r_not_full;
				assign pop_sl[gsl]  = r_valid && out_ready;
`endif
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						wp_sl[gsl] <= {DEPTH_LOG2{1'b0}};
						rp_sl[gsl] <= {DEPTH_LOG2{1'b0}};
					end else begin
`ifdef SYNTH_ASIC
						if (push_sl[gsl])
							wp_sl[gsl] <= wp_next_g[GIDX][DEPTH_LOG2-1:0];
						if (pop_sl[gsl])
							rp_sl[gsl] <= rp_next_g[GIDX][DEPTH_LOG2-1:0];
`else
						if (push_sl[gsl])
							wp_sl[gsl] <= wp_next[DEPTH_LOG2-1:0];
						if (pop_sl[gsl])
							rp_sl[gsl] <= rp_next[DEPTH_LOG2-1:0];
`endif
					end
				end
				always @(posedge clk) begin
`ifdef SYNTH_ASIC
					if (push_sl_m)
`else
					if (push_sl[gsl])
`endif
						sl_mem[wp_sl[gsl]] <= in_data[LO +: SW];
				end
				assign out_data[LO +: SW] = sl_mem[rp_sl[gsl]];
			end
		end
	endgenerate

	wire next_full_on_push = (wp_next[DEPTH_LOG2-1:0] == rp[DEPTH_LOG2-1:0]) && (wp_next[DEPTH_LOG2] != rp[DEPTH_LOG2]);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wp <= {(DEPTH_LOG2 + 1){1'b0}};
			rp <= {(DEPTH_LOG2 + 1){1'b0}};
			r_valid <= 1'b0;
			r_not_full <= 1'b1;
		end else begin
			if (push)
				wp <= wp_next;
			if (pop)
				rp <= rp_next;
			case ({push, pop})
			2'b10: begin
				r_valid <= 1'b1;
				r_not_full <= !next_full_on_push;
			end
			2'b01: begin
				r_valid <= !will_empty;
				r_not_full <= 1'b1;
			end
			default: ;
			endcase
		end
	end
endmodule

`default_nettype wire
