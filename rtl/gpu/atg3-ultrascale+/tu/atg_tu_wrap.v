/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_wrap: an integer texel coordinate into the level: {border texel,
 * index} by the address mode (0 repeat, 1 mirrored repeat, 2 clamp to
 * edge, 3 clamp to border).  The former functions tu_wrap and tu_mod of
 * include/atg_tu_fn.vh (the reference model tumodel wrap_idx); i mod p for i in
 * [−9, p + 7]: one correction for p >= 16, a 5-bit remainder (a table of
 * constants) for p < 16.  Combinational.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_wrap #(
	parameter LAT = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire signed [23:0] i,
	input wire [15:0] n,
	input wire [2:0] mode,
	output wire [16:0] w
);
	atg_tu_wrap_core #(.LAT(LAT), .USE_EXT_ROM(0)) u_core (
		.clk(clk), .rst_n(rst_n), .en(en),
		.i(i), .n(n), .mode(mode), .ext_m_small(4'd0), .w(w)
	);
endmodule

module atg_tu_wrap_core #(
	parameter LAT = 0,
	parameter USE_EXT_ROM = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire signed [23:0] i,
	input wire [15:0] n,
	input wire [2:0] mode,
	input wire [3:0] ext_m_small,
	output wire [16:0] w
);
	wire lt = i[23];

	/* Parallel arithmetic operations directly on inputs i and n (no mode[0] mux before add/sub) */
	wire [15:0] mb0_add, mb0_sub, mb1_sub;
	wire [16:0] mb1_add;
	wire [15:0] mir, n1;
	wire [23:0] in_sum, gen_d, ge2n_d;
	wire [5:0] carry_unused;

	wire [15:0] n_b, n_c;
	wire [3:0]  n_d;
	wire mode_a0_0, mode_a0_1;
`ifdef SYNTH_KINTEX7
	genvar gb;
	generate
	for (gb = 0; gb < 16; gb = gb + 1) begin : g_n_buf
		
		LUT1 #(.INIT(2'b10)) u_nbuf (.I0(n[gb]), .O(n_b[gb]));
		
		LUT1 #(.INIT(2'b10)) u_ncbuf (.I0(n[gb]), .O(n_c[gb]));
	end
	for (gb = 0; gb < 4; gb = gb + 1) begin : g_nd_buf
		
		LUT1 #(.INIT(2'b10)) u_ndbuf (.I0(n[gb]), .O(n_d[gb]));
	end
	
	LUT1 #(.INIT(2'b10)) u_mbuf0 (.I0(mode[0]), .O(mode_a0_0));
	
	LUT1 #(.INIT(2'b10)) u_mbuf1 (.I0(mode[0]), .O(mode_a0_1));
	endgenerate
`else
	assign n_b = n;
	assign n_c = n;
	assign n_d = n[3:0];
	assign mode_a0_0 = mode[0];
	assign mode_a0_1 = mode[0];
`endif
	wire [15:0] n_a = n;
	wire [2:0] mode_b = mode;

	/* lt_n: i + n < 0 (also provides i + n [15:0] = mb0_add) */
	am_add #(.W(24)) u_lt_n (.a(i), .b({{8{1'b0}}, n_a}), .ci(1'b0), .s(in_sum), .co(carry_unused[3]));
	wire lt_n_s0 = in_sum[23];
	assign mb0_add = in_sum[15:0];

	/* ge_n: i >= n (also provides i - n [15:0] = mb0_sub) */
	am_sub #(.W(24)) u_ge_n (.a(i), .b({8'd0, n_a}), .bi(1'b0), .d(gen_d), .bo(carry_unused[4]));
	wire ge_n_s0 = !gen_d[23];
	assign mb0_sub = gen_d[15:0];

	/* ge_2n: i >= 2n (also provides i - 2n [15:0] = mb1_sub) */
	am_sub #(.W(24)) u_ge_2n (.a(i), .b({7'd0, n_a, 1'b0}), .bi(1'b0), .d(ge2n_d), .bo(carry_unused[5]));
	wire ge_2n_s0 = !ge2n_d[23];
	assign mb1_sub = ge2n_d[15:0];

	/* u_mb1_add: i + 2n */
	am_add #(.W(17)) u_mb1_add (.a(i[16:0]), .b({n_b, 1'b0}), .ci(1'b0), .s(mb1_add), .co(carry_unused[0]));

	/* u_mir: 2n - 1 - i directly in parallel */
	am_sub #(.W(16)) u_mir (.a({n_c[14:0], 1'b0}), .b(i[15:0]), .bi(1'b1), .d(mir), .bo(carry_unused[1]));

	/* u_n1: n - 1 */
	am_sub #(.W(16)) u_n1 (.a(n_c), .b(16'd0), .bi(1'b1), .d(n1), .bo(carry_unused[2]));

	/* Small-period remainder ROM (block ROM when LAT >= 1, or shared externally) */
	wire [3:0] p_idx = mode_b[0] ? {n_d[2:0], 1'b0} : n_d[3:0];
	wire [10:0] rom_addr = {p_idx, mode_a0_0, i[5:0]};
	wire [3:0] s_m_small;
	generate
	if (USE_EXT_ROM != 0) begin : g_ext_rom
		assign s_m_small = ext_m_small;
		wire unused_rom_addr = &{1'b0, rom_addr};
	end else if (LAT >= 1) begin : g_bram_rom
		(* rom_style = "block" *) reg [3:0] lut_small [0:2047];
		integer init_p, init_m, init_u, s_val, m_val, w_val, n_val;
		initial begin
			for (init_p = 0; init_p < 16; init_p = init_p + 1) begin
				for (init_m = 0; init_m < 2; init_m = init_m + 1) begin
					for (init_u = 0; init_u < 64; init_u = init_u + 1) begin
						s_val = (init_u < 32) ? init_u : (init_u - 64);
						m_val = (init_p > 0) ? (s_val % init_p) : 0;
						if (m_val < 0)
							m_val = m_val + init_p;
						if (init_m == 0) begin
							w_val = m_val;
						end else begin
							n_val = init_p >> 1;
							w_val = (m_val < n_val) ? m_val : (init_p - 1 - m_val);
						end
						lut_small[{init_p[3:0], init_m[0], init_u[5:0]}] = w_val[3:0];
					end
				end
			end
		end
		reg [3:0] r_m_small;
		always @(posedge clk) begin
			if (!rst_n)
				r_m_small <= 4'd0;
			else if (en)
				r_m_small <= lut_small[rom_addr];
		end
		assign s_m_small = r_m_small;
	end else begin : g_dist_rom
		(* rom_style = "distributed" *) reg [3:0] lut_small [0:2047];
		integer init_p, init_m, init_u, s_val, m_val, w_val, n_val;
		initial begin
			for (init_p = 0; init_p < 16; init_p = init_p + 1) begin
				for (init_m = 0; init_m < 2; init_m = init_m + 1) begin
					for (init_u = 0; init_u < 64; init_u = init_u + 1) begin
						s_val = (init_u < 32) ? init_u : (init_u - 64);
						m_val = (init_p > 0) ? (s_val % init_p) : 0;
						if (m_val < 0)
							m_val = m_val + init_p;
						if (init_m == 0) begin
							w_val = m_val;
						end else begin
							n_val = init_p >> 1;
							w_val = (m_val < n_val) ? m_val : (init_p - 1 - m_val);
						end
						lut_small[{init_p[3:0], init_m[0], init_u[5:0]}] = w_val[3:0];
					end
				end
			end
		end
		assign s_m_small = lut_small[rom_addr];
	end
	endgenerate
	wire n_ge16_s0 = (n_c[15:4] != 12'd0);
	wire n_ge8_s0  = (n_c[15:3] != 13'd0);

	/* Stage 0 -> Stage 1 Pipeline Registers (when LAT >= 1, replicated per role for fanout <= 12) */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [12:0] r_lt;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [4:0]  r_ge_n;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [3:0] r_lt_n, r_ge_2n, r_n_ge16, r_n_ge8;
	(* extract_reset = "no" *) reg [15:0] r_mb0_add, r_mb0_sub, r_mb1_add, r_mb1_sub, r_mir, r_n1, r_i;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* extract_reset = "no" *)
`endif
	reg [2:0]  r_mode [0:4];
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_lt     <= 13'd0;
			r_lt_n   <= 4'd0;
			r_ge_n   <= 5'd0;
			r_ge_2n  <= 4'd0;
			r_n_ge16 <= 4'd0;
			r_n_ge8  <= 4'd0;
			r_mb0_add   <= 16'd0;
			r_mb0_sub   <= 16'd0;
			r_mb1_add   <= 16'd0;
			r_mb1_sub   <= 16'd0;
			r_mir       <= 16'd0;
			r_n1        <= 16'd0;
			r_i         <= 16'd0;
			r_mode[0]   <= 3'd0; r_mode[1] <= 3'd0; r_mode[2] <= 3'd0; r_mode[3] <= 3'd0; r_mode[4] <= 3'd0;
		end else if (en) begin
			r_lt     <= {13{lt}};
			r_lt_n   <= {4{lt_n_s0}};
			r_ge_n   <= {5{ge_n_s0}};
			r_ge_2n  <= {4{ge_2n_s0}};
			r_n_ge16 <= {4{n_ge16_s0}};
			r_n_ge8  <= {4{n_ge8_s0}};
			r_mb0_add   <= mb0_add[15:0];
			r_mb0_sub   <= mb0_sub[15:0];
			r_mb1_add   <= mb1_add[15:0];
			r_mb1_sub   <= mb1_sub[15:0];
			r_mir       <= mir;
			r_n1        <= n1;
			r_i         <= i[15:0];
			r_mode[0]   <= mode_b; r_mode[1] <= mode_b; r_mode[2] <= mode_b; r_mode[3] <= mode_b; r_mode[4] <= mode_b;
		end
	end

	wire [12:0] s_lt     = (LAT >= 1) ? r_lt     : {13{lt}};
	wire [3:0]  s_lt_n   = (LAT >= 1) ? r_lt_n   : {4{lt_n_s0}};
	wire [4:0]  s_ge_n   = (LAT >= 1) ? r_ge_n   : {5{ge_n_s0}};
	wire [3:0]  s_ge_2n  = (LAT >= 1) ? r_ge_2n  : {4{ge_2n_s0}};
	wire [3:0]  s_p_ge16;
	wire [15:0] s_mb0_add = (LAT >= 1) ? r_mb0_add : mb0_add[15:0];
	wire [15:0] s_mb0_sub = (LAT >= 1) ? r_mb0_sub : mb0_sub[15:0];
	wire [15:0] s_mb1_add = (LAT >= 1) ? r_mb1_add : mb1_add[15:0];
	wire [15:0] s_mb1_sub = (LAT >= 1) ? r_mb1_sub : mb1_sub[15:0];
	wire [15:0] s_mb0, s_mb1;
	wire [15:0] s_mir     = (LAT >= 1) ? r_mir     : mir;
	wire [15:0] s_n1      = (LAT >= 1) ? r_n1      : n1;
	wire [15:0] s_i       = (LAT >= 1) ? r_i       : i[15:0];

	wire [16:0] w_out;
	genvar gn_w;
	generate
	for (gn_w = 0; gn_w < 4; gn_w = gn_w + 1) begin : g_wnib
		wire [2:0] sm = (LAT >= 1) ? r_mode[gn_w] : mode;
		assign s_p_ge16[gn_w] = (LAT >= 1) ? (sm[0] ? r_n_ge8[gn_w] : r_n_ge16[gn_w]) : (mode[0] ? n_ge8_s0 : n_ge16_s0);
		assign s_mb0[gn_w*4 +: 4] = s_lt[gn_w] ? s_mb0_add[gn_w*4 +: 4] : s_mb0_sub[gn_w*4 +: 4];
		assign s_mb1[gn_w*4 +: 4] = s_lt[gn_w] ? s_mb1_add[gn_w*4 +: 4] : s_mb1_sub[gn_w*4 +: 4];
		wire [3:0] small_n = (gn_w == 0) ? s_m_small : 4'd0;
		wire [3:0] rep_n = s_p_ge16[gn_w] ? ((s_lt[gn_w + 4] || s_ge_n[gn_w]) ? s_mb0[gn_w*4 +: 4] : s_i[gn_w*4 +: 4]) : small_n;
		wire [3:0] mir_n = s_p_ge16[gn_w] ? ((s_lt_n[gn_w] || s_ge_2n[gn_w]) ? s_mb1[gn_w*4 +: 4] :
			s_lt[gn_w + 8] ? ~s_i[gn_w*4 +: 4] : s_ge_n[gn_w] ? s_mir[gn_w*4 +: 4] : s_i[gn_w*4 +: 4]) : small_n;
		wire [3:0] mce_n = (s_lt_n[gn_w] || s_ge_n[gn_w]) ? s_n1[gn_w*4 +: 4] :
			s_lt[gn_w + 8] ? ~s_i[gn_w*4 +: 4] : s_i[gn_w*4 +: 4];
		assign w_out[gn_w*4 +: 4] = (sm == 3'd0) ? rep_n : (sm == 3'd1) ? mir_n : (sm == 3'd4) ? mce_n :
			(s_lt[gn_w + 4] ? 4'd0 : s_ge_n[gn_w] ? s_n1[gn_w*4 +: 4] : s_i[gn_w*4 +: 4]);
	end
	endgenerate
	wire [2:0] sm_top = (LAT >= 1) ? r_mode[4] : mode;
	assign w_out[16] = (sm_top == 3'd3) && (s_lt[12] || s_ge_n[4]);
	assign w = w_out;

	wire unused_lat0 = (LAT == 0) ? &{1'b0, clk, en} : 1'b0;
	wire unused_ok = &{1'b0, unused_lat0, ext_m_small, mode_a0_1, mb1_add[16], gen_d[22:0], ge2n_d[22:0], in_sum[22:0]};
endmodule

`default_nettype wire
