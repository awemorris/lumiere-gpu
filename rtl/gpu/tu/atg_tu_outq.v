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
	input  wire         in_valid,
	output wire         in_ready,
	input  wire [W-1:0] in_data,
	output wire         out_valid,
	input  wire         out_ready,
	output wire [W-1:0] out_data,
	output wire [2:0]   count
);
	localparam integer DEPTH_LOG2 = 2;

	(* dont_touch = "true" *) wire rst_inv = !rst_n;

	(* max_fanout = 16 *) reg [2:0] wp;
	(* max_fanout = 16 *) reg [2:0] rp;
	reg r_valid;
	(* keep = "true", dont_touch = "true" *) reg r_valid_ext;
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

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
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

`ifdef SYNTH_ASIC
	localparam integer SL_W = 6;
`else
	localparam integer SL_W = 16;
`endif
	localparam integer NUM_SLICES = (W + SL_W - 1) / SL_W;

	genvar si;
	generate
`ifdef SYNTH_ASIC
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
				if (rst_inv) begin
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
`else
	localparam integer NUM_GRPS   = (NUM_SLICES + 1) / 2;
	localparam integer NUM_VBUFS  = NUM_GRPS;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [NUM_GRPS-1:0] r_ready_g, r_ready_g_b, r_ready_g_c, r_ready_g_d;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [1:0] wp_g_r [0:NUM_GRPS-1];
	wire rst_inv_rg, rst_inv_w0a, rst_inv_w0b, rst_inv_w1a, rst_inv_w1b;
	wire push_rg, push_w0a, push_w0b, push_w1a, push_w1b;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_rir   (.I0(rst_n), .O(rst_inv_rg));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_riw0a (.I0(rst_n), .O(rst_inv_w0a));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_riw0b (.I0(rst_n), .O(rst_inv_w0b));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_riw1a (.I0(rst_n), .O(rst_inv_w1a));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_riw1b (.I0(rst_n), .O(rst_inv_w1b));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_prg   (.I0(push),  .O(push_rg));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pw0a  (.I0(push),  .O(push_w0a));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pw0b  (.I0(push),  .O(push_w0b));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pw1a  (.I0(push),  .O(push_w1a));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_pw1b  (.I0(push),  .O(push_w1b));
`else
	assign rst_inv_rg  = !rst_n;
	assign rst_inv_w0a = !rst_n;
	assign rst_inv_w0b = !rst_n;
	assign rst_inv_w1a = !rst_n;
	assign rst_inv_w1b = !rst_n;
	assign push_rg  = push;
	assign push_w0a = push;
	assign push_w0b = push;
	assign push_w1a = push;
	assign push_w1b = push;
`endif
	(* keep = "true", dont_touch = "true" *) wire push_rg_a = push_rg;
	(* keep = "true", dont_touch = "true" *) wire push_rg_b = push_rg;
	(* keep = "true", dont_touch = "true" *) wire will_full_a = will_full;
	(* keep = "true", dont_touch = "true" *) wire will_full_b = will_full;
	integer gw;
	always @(posedge clk or posedge rst_inv_rg) begin
		if (rst_inv_rg) begin
			r_ready_g[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){1'b1}};
			r_ready_g_b[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){1'b0}};
			r_ready_g_c[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){1'b1}};
			r_ready_g_d[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){1'b0}};
		end else case ({push_rg_a, pop})
			2'b10: begin
				r_ready_g[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){!will_full_a}};
				r_ready_g_b[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){will_full_a}};
				r_ready_g_c[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){!will_full_a}};
				r_ready_g_d[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){will_full_a}};
			end
			2'b01: begin
				r_ready_g[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){1'b1}};
				r_ready_g_b[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){1'b0}};
				r_ready_g_c[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){1'b1}};
				r_ready_g_d[NUM_GRPS/2-1:0] <= {(NUM_GRPS/2){1'b0}};
			end
			default: ;
		endcase
	end
	always @(posedge clk or posedge rst_inv_rg) begin
		if (rst_inv_rg) begin
			r_ready_g[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){1'b1}};
			r_ready_g_b[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){1'b0}};
			r_ready_g_c[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){1'b1}};
			r_ready_g_d[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){1'b0}};
		end else case ({push_rg_b, pop})
			2'b10: begin
				r_ready_g[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){!will_full_b}};
				r_ready_g_b[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){will_full_b}};
				r_ready_g_c[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){!will_full_b}};
				r_ready_g_d[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){will_full_b}};
			end
			2'b01: begin
				r_ready_g[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){1'b1}};
				r_ready_g_b[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){1'b0}};
				r_ready_g_c[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){1'b1}};
				r_ready_g_d[NUM_GRPS-1:NUM_GRPS/2] <= {(NUM_GRPS - NUM_GRPS/2){1'b0}};
			end
			default: ;
		endcase
	end
	(* keep = "true", dont_touch = "true" *) wire [1:0] wp_next_a = wp_next[1:0];
	(* keep = "true", dont_touch = "true" *) wire [1:0] wp_next_b = wp_next[1:0];
	always @(posedge clk or posedge rst_inv_w0a) begin
		if (rst_inv_w0a) begin
			for (gw = 0; gw < NUM_GRPS / 4; gw = gw + 1)
				wp_g_r[gw] <= 2'd0;
		end else if (push_w0a) begin
			for (gw = 0; gw < NUM_GRPS / 4; gw = gw + 1)
				wp_g_r[gw] <= wp_next_a;
		end
	end
	always @(posedge clk or posedge rst_inv_w0b) begin
		if (rst_inv_w0b) begin
			for (gw = NUM_GRPS / 4; gw < NUM_GRPS / 2; gw = gw + 1)
				wp_g_r[gw] <= 2'd0;
		end else if (push_w0b) begin
			for (gw = NUM_GRPS / 4; gw < NUM_GRPS / 2; gw = gw + 1)
				wp_g_r[gw] <= wp_next_b;
		end
	end
	always @(posedge clk or posedge rst_inv_w1a) begin
		if (rst_inv_w1a) begin
			for (gw = NUM_GRPS / 2; gw < (NUM_GRPS * 3) / 4; gw = gw + 1)
				wp_g_r[gw] <= 2'd0;
		end else if (push_w1a) begin
			for (gw = NUM_GRPS / 2; gw < (NUM_GRPS * 3) / 4; gw = gw + 1)
				wp_g_r[gw] <= wp_next_a;
		end
	end
	always @(posedge clk or posedge rst_inv_w1b) begin
		if (rst_inv_w1b) begin
			for (gw = (NUM_GRPS * 3) / 4; gw < NUM_GRPS; gw = gw + 1)
				wp_g_r[gw] <= 2'd0;
		end else if (push_w1b) begin
			for (gw = (NUM_GRPS * 3) / 4; gw < NUM_GRPS; gw = gw + 1)
				wp_g_r[gw] <= wp_next_b;
		end
	end

	genvar gi;
	wire [NUM_VBUFS-1:0] in_vld_b;
	(* keep = "true" *) wire [1:0] rp_g [0:NUM_GRPS-1];
	for (gi = 0; gi < NUM_VBUFS; gi = gi + 1) begin : g_vbuf
`ifdef SYNTH_KINTEX7
		(* keep = "true", dont_touch = "true" *)
		LUT1 #(.INIT(2'b10)) u_vbuf (.I0(in_valid), .O(in_vld_b[gi]));
`else
		assign in_vld_b[gi] = in_valid;
`endif
	end
	for (gi = 0; gi < NUM_GRPS; gi = gi + 1) begin : g_grp
		assign rp_g[gi] = rp[1:0];
	end

	for (si = 0; si < NUM_SLICES; si = si + 1) begin : g_slice
		localparam LO = si * 16;
		localparam HI = (si == NUM_SLICES - 1) ? (W - 1) : (si * 16 + 15);
		localparam SW = HI - LO + 1;
		localparam SW_LO = (SW > 8) ? 8 : SW;
		localparam G  = si / 2;
		localparam VB = G;

`ifdef SYNTH_KINTEX7
		wire rg_sl_lo = (si % 2 == 0) ? r_ready_g[G] : r_ready_g_b[G];
		wire rg_sl_hi = (si % 2 == 0) ? r_ready_g_c[G] : r_ready_g_d[G];
		localparam [15:0] W0_INIT = (si % 2 == 0) ? 16'h1000 : 16'h0100;
		localparam [15:0] W1_INIT = (si % 2 == 0) ? 16'h2000 : 16'h0200;
		localparam [15:0] W2_INIT = (si % 2 == 0) ? 16'h4000 : 16'h0400;
		localparam [15:0] W3_INIT = (si % 2 == 0) ? 16'h8000 : 16'h0800;
		wire we0_lo, we1_lo, we2_lo, we3_lo;
		wire we0_hi, we1_hi, we2_hi, we3_hi;
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(W0_INIT)) u_w0l (.I0(wp_g_r[G][0]), .I1(wp_g_r[G][1]), .I2(rg_sl_lo), .I3(in_vld_b[VB]), .O(we0_lo));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(W1_INIT)) u_w1l (.I0(wp_g_r[G][0]), .I1(wp_g_r[G][1]), .I2(rg_sl_lo), .I3(in_vld_b[VB]), .O(we1_lo));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(W2_INIT)) u_w2l (.I0(wp_g_r[G][0]), .I1(wp_g_r[G][1]), .I2(rg_sl_lo), .I3(in_vld_b[VB]), .O(we2_lo));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(W3_INIT)) u_w3l (.I0(wp_g_r[G][0]), .I1(wp_g_r[G][1]), .I2(rg_sl_lo), .I3(in_vld_b[VB]), .O(we3_lo));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(W0_INIT)) u_w0h (.I0(wp_g_r[G][0]), .I1(wp_g_r[G][1]), .I2(rg_sl_hi), .I3(in_vld_b[VB]), .O(we0_hi));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(W1_INIT)) u_w1h (.I0(wp_g_r[G][0]), .I1(wp_g_r[G][1]), .I2(rg_sl_hi), .I3(in_vld_b[VB]), .O(we1_hi));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(W2_INIT)) u_w2h (.I0(wp_g_r[G][0]), .I1(wp_g_r[G][1]), .I2(rg_sl_hi), .I3(in_vld_b[VB]), .O(we2_hi));
		(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(W3_INIT)) u_w3h (.I0(wp_g_r[G][0]), .I1(wp_g_r[G][1]), .I2(rg_sl_hi), .I3(in_vld_b[VB]), .O(we3_hi));
`else
		(* keep = "true", dont_touch = "true" *) wire we0_lo = in_vld_b[VB] && r_ready_g[G] && (wp_g_r[G] == 2'd0);
		(* keep = "true", dont_touch = "true" *) wire we1_lo = in_vld_b[VB] && r_ready_g[G] && (wp_g_r[G] == 2'd1);
		(* keep = "true", dont_touch = "true" *) wire we2_lo = in_vld_b[VB] && r_ready_g[G] && (wp_g_r[G] == 2'd2);
		(* keep = "true", dont_touch = "true" *) wire we3_lo = in_vld_b[VB] && r_ready_g[G] && (wp_g_r[G] == 2'd3);
		(* keep = "true", dont_touch = "true" *) wire we0_hi = in_vld_b[VB] && r_ready_g[G] && (wp_g_r[G] == 2'd0);
		(* keep = "true", dont_touch = "true" *) wire we1_hi = in_vld_b[VB] && r_ready_g[G] && (wp_g_r[G] == 2'd1);
		(* keep = "true", dont_touch = "true" *) wire we2_hi = in_vld_b[VB] && r_ready_g[G] && (wp_g_r[G] == 2'd2);
		(* keep = "true", dont_touch = "true" *) wire we3_hi = in_vld_b[VB] && r_ready_g[G] && (wp_g_r[G] == 2'd3);
`endif
		(* keep = "true", dont_touch = "true" *) wire [1:0] rp_b_lo = rp_g[G];
		(* keep = "true", dont_touch = "true" *) wire [1:0] rp_b_hi = rp_g[G];

		(* extract_reset = "no", ram_style = "registers" *) reg [SW-1:0] m0, m1, m2, m3;

		always @(posedge clk) begin
			if (we0_lo) m0[SW_LO-1:0] <= in_data[LO + SW_LO - 1 : LO];
			if (we1_lo) m1[SW_LO-1:0] <= in_data[LO + SW_LO - 1 : LO];
			if (we2_lo) m2[SW_LO-1:0] <= in_data[LO + SW_LO - 1 : LO];
			if (we3_lo) m3[SW_LO-1:0] <= in_data[LO + SW_LO - 1 : LO];
			if (SW > 8) begin
				if (we0_hi) m0[SW-1:SW_LO] <= in_data[HI : LO + SW_LO];
				if (we1_hi) m1[SW-1:SW_LO] <= in_data[HI : LO + SW_LO];
				if (we2_hi) m2[SW-1:SW_LO] <= in_data[HI : LO + SW_LO];
				if (we3_hi) m3[SW-1:SW_LO] <= in_data[HI : LO + SW_LO];
			end
		end

		assign out_data[LO + SW_LO - 1 : LO] = (rp_b_lo == 2'd0) ? m0[SW_LO-1:0] :
		                                       (rp_b_lo == 2'd1) ? m1[SW_LO-1:0] :
		                                       (rp_b_lo == 2'd2) ? m2[SW_LO-1:0] : m3[SW_LO-1:0];
		if (SW > 8) begin : g_hi
			assign out_data[HI : LO + SW_LO] = (rp_b_hi == 2'd0) ? m0[SW-1:SW_LO] :
			                                   (rp_b_hi == 2'd1) ? m1[SW-1:SW_LO] :
			                                   (rp_b_hi == 2'd2) ? m2[SW-1:SW_LO] : m3[SW-1:SW_LO];
		end
	end
`endif
	endgenerate

	wire unused_ok = &{1'b0, unused_used_bo, unused_wp_co, unused_rp_co};
endmodule

`default_nettype wire
