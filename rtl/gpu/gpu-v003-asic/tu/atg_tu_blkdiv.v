/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_blkdiv: Pipelined exact block-dimension division and modulo for
 * ASTC (4..12) and Y'CbCr/linear (1, 2, 4, 5, 6, 8, 10, 12) block sizes.
 *
 * Zero bare arithmetic (uses only am_add and 4-bit nibble mod LUTs),
 * <= 12 cmos3 gate depth, fanout <= 16, zero feedthrough.
 *
 * Fixed latency = 4 cycles when PIPELINED = 1 (for both CEIL=0 and CEIL=1):
 *   Stage 0: Input capture (+ b-1 add when CEIL=1) with replicated b & 1-hot select FFs
 *   Stage 1: Parallel constant-shifted 16b am_adds (x3, x5) + 1-hot mux, nibble mod s1
 *   Stage 2: Pure 5-row CSA for (t0<<12)+(t0<<8)+(t0<<4)+t0+x_adj (depth ~6), nibble mod s2
 *   Stage 3: 28b Kogge-Stone am_add + pow2 mux -> registered q, r
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_blkdiv #(
	parameter CEIL      = 0,
	parameter PIPELINED = 1,
	parameter USE_EN    = 0
) (
	input  wire        clk,
	input  wire        rst_n,
	input  wire        en,
	input  wire [15:0] v,
	input  wire [3:0]  b,
	output wire [15:0] q,
	output wire [3:0]  r
);
	/* Pure-LUT 4-bit nibble mod-3 and mod-5 helpers (zero bare arithmetic) */
	function [1:0] nib_mod3;
		input [3:0] n;
		begin
			case (n)
			4'd0, 4'd3, 4'd6, 4'd9,  4'd12, 4'd15: nib_mod3 = 2'd0;
			4'd1, 4'd4, 4'd7, 4'd10, 4'd13:        nib_mod3 = 2'd1;
			default:                               nib_mod3 = 2'd2;
			endcase
		end
	endfunction

	function [1:0] add_mod3;
		input [1:0] a;
		input [1:0] c;
		begin
			case ({a, c})
			4'b00_00, 4'b01_10, 4'b10_01: add_mod3 = 2'd0;
			4'b00_01, 4'b01_00, 4'b10_10: add_mod3 = 2'd1;
			default:                      add_mod3 = 2'd2;
			endcase
		end
	endfunction

	function [2:0] nib_mod5;
		input [3:0] n;
		begin
			case (n)
			4'd0, 4'd5, 4'd10, 4'd15: nib_mod5 = 3'd0;
			4'd1, 4'd6, 4'd11:        nib_mod5 = 3'd1;
			4'd2, 4'd7, 4'd12:        nib_mod5 = 3'd2;
			4'd3, 4'd8, 4'd13:        nib_mod5 = 3'd3;
			default:                  nib_mod5 = 3'd4;
			endcase
		end
	endfunction

	function [2:0] add_mod5;
		input [2:0] a;
		input [2:0] c;
		begin
			case ({a, c})
			6'b000_000, 6'b001_100, 6'b010_011, 6'b011_010, 6'b100_001: add_mod5 = 3'd0;
			6'b000_001, 6'b001_000, 6'b010_100, 6'b011_011, 6'b100_010: add_mod5 = 3'd1;
			6'b000_010, 6'b001_001, 6'b010_000, 6'b011_100, 6'b100_011: add_mod5 = 3'd2;
			6'b000_011, 6'b001_010, 6'b010_001, 6'b011_000, 6'b100_100: add_mod5 = 3'd3;
			default:                                                    add_mod5 = 3'd4;
			endcase
		end
	endfunction

	wire en_eff = (USE_EN != 0) ? en : 1'b1;

	/* --------------------------------------------------------------------- */
	/* Stage 0: Input capture (+ b-1 add when CEIL=1) + pre-decoded selects  */
	/* --------------------------------------------------------------------- */
	wire [15:0] vp_in;
	generate
	if (CEIL != 0) begin : g_ceil
		reg [3:0] b_m1;
		always @(*) begin
			case (b)
			4'd1:    b_m1 = 4'd0;
			4'd2:    b_m1 = 4'd1;
			4'd4:    b_m1 = 4'd3;
			4'd5:    b_m1 = 4'd4;
			4'd6:    b_m1 = 4'd5;
			4'd8:    b_m1 = 4'd7;
			4'd10:   b_m1 = 4'd9;
			4'd12:   b_m1 = 4'd11;
			default: b_m1 = 4'd3;
			endcase
		end
		/* Split 4b low add (v[3:0] + b_m1) in parallel with 12b +1 on v[15:4] -> depth <= 9 */
		wire [3:0]  vp_lo;
		wire        vp_c4;
		wire [11:0] vp_hi1;
		wire        vp_hi_co_u;
		am_add #(.W(4))  u_vp_lo  (.a(v[3:0]),  .b(b_m1),  .ci(1'b0), .s(vp_lo),  .co(vp_c4));
		am_add #(.W(12)) u_vp_hi1 (.a(v[15:4]), .b(12'd1), .ci(1'b0), .s(vp_hi1), .co(vp_hi_co_u));
		assign vp_in = {vp_c4 ? vp_hi1 : v[15:4], vp_lo};
		wire unused_vp_co = vp_hi_co_u;
	end else begin : g_no_ceil
		assign vp_in = v;
	end
	endgenerate

	/* Pre-decode 1-hot select {b==10, b==12, b==6, b==5} and pow2 {b==8, b==4/def, b==2, b==1} */
	wire [3:0] oh_np2_in = {
		(b[3] && b[1]),
		(b[3] && !b[1]),
		(!b[3] && b[1]),
		(!b[3] && !b[1])
	};
	wire [3:0] oh_p2_in = {
		(b == 4'd8),
		(b != 4'd1 && b != 4'd2 && b != 4'd8),
		(b == 4'd2),
		(b == 4'd1)
	};
	wire nonpow2_in = (b == 4'd5) || (b == 4'd6) || (b == 4'd10) || (b == 4'd12);

	wire [15:0] s0_v_a, s0_v_b, s0_v_c, s0_v_d;
	wire [3:0]  s0_oh_np2 [0:3];
	wire [3:0]  s0_oh_p2  [0:3];
	wire [3:0]  s0_b_rem;
	wire        s0_nonpow2;
	wire [7:0]  s0_b3_mod;
	generate
	if (PIPELINED != 0) begin : g_s0_reg
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [15:0] r0_v_a, r0_v_b, r0_v_c, r0_v_d;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0] r0_oh_np2 [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0] r0_oh_p2  [0:3];
		(* extract_reset = "no" *) reg [3:0] r0_b_rem;
		(* extract_reset = "no" *) reg       r0_nonpow2;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [7:0] r0_b3_mod;
		integer ri;
		always @(posedge clk) begin
			if (en_eff) begin
				r0_v_a     <= vp_in;
				r0_v_b     <= vp_in;
				r0_v_c     <= vp_in;
				r0_v_d     <= vp_in;
				for (ri = 0; ri < 4; ri = ri + 1) begin
					r0_oh_np2[ri] <= oh_np2_in;
					r0_oh_p2[ri]  <= oh_p2_in;
				end
				r0_b_rem   <= b;
				r0_nonpow2 <= nonpow2_in;
				r0_b3_mod  <= {8{b[3]}};
			end
		end
		assign s0_v_a     = r0_v_a;
		assign s0_v_b     = r0_v_b;
		assign s0_v_c     = r0_v_c;
		assign s0_v_d     = r0_v_d;
		assign s0_oh_np2[0] = r0_oh_np2[0]; assign s0_oh_np2[1] = r0_oh_np2[1];
		assign s0_oh_np2[2] = r0_oh_np2[2]; assign s0_oh_np2[3] = r0_oh_np2[3];
		assign s0_oh_p2[0]  = r0_oh_p2[0];  assign s0_oh_p2[1]  = r0_oh_p2[1];
		assign s0_oh_p2[2]  = r0_oh_p2[2];  assign s0_oh_p2[3]  = r0_oh_p2[3];
		assign s0_b_rem   = r0_b_rem;
		assign s0_nonpow2 = r0_nonpow2;
		assign s0_b3_mod  = r0_b3_mod;
	end else begin : g_s0_comb
		assign s0_v_a     = vp_in;
		assign s0_v_b     = vp_in;
		assign s0_v_c     = vp_in;
		assign s0_v_d     = vp_in;
		assign s0_oh_np2[0] = oh_np2_in; assign s0_oh_np2[1] = oh_np2_in;
		assign s0_oh_np2[2] = oh_np2_in; assign s0_oh_np2[3] = oh_np2_in;
		assign s0_oh_p2[0]  = oh_p2_in;  assign s0_oh_p2[1]  = oh_p2_in;
		assign s0_oh_p2[2]  = oh_p2_in;  assign s0_oh_p2[3]  = oh_p2_in;
		assign s0_b_rem   = b;
		assign s0_nonpow2 = nonpow2_in;
		assign s0_b3_mod  = {8{b[3]}};
	end
	endgenerate

	/* --------------------------------------------------------------------- */
	/* Stage 1: Four parallel constant-shifted adds (0 pre-mux) + 1-hot OR   */
	/* --------------------------------------------------------------------- */
	wire [15:0] t0_5, t0_6;
	wire [14:0] t0_10, t0_12;
	wire [3:0]  t0_co_u;
	am_add #(.W(16)) u_t0_5  (.a({1'b0, s0_v_a[14:0]}), .b({s0_v_a[14:0], 1'b0}),  .ci(1'b0), .s(t0_5),  .co(t0_co_u[0]));
	am_add #(.W(16)) u_t0_6  (.a({2'd0, s0_v_a[14:1]}), .b({s0_v_a[14:1], 2'b00}), .ci(1'b0), .s(t0_6),  .co(t0_co_u[1]));
	am_add #(.W(15)) u_t0_10 (.a({1'b0, s0_v_b[14:1]}), .b({s0_v_b[14:1], 1'b0}),  .ci(1'b0), .s(t0_10), .co(t0_co_u[2]));
	am_add #(.W(15)) u_t0_12 (.a({2'd0, s0_v_b[14:2]}), .b({s0_v_b[14:2], 2'b00}), .ci(1'b0), .s(t0_12), .co(t0_co_u[3]));

	wire [15:0] s0_t0_w;
	wire [13:0] s0_x_adj;
	wire [15:0] s0_q_pow2;
	genvar gn;
	generate
	for (gn = 0; gn < 4; gn = gn + 1) begin : g_s1_mux
		localparam integer LO = gn * 4;
		wire [3:0] oh_n = s0_oh_np2[gn];
		wire [3:0] oh_p = s0_oh_p2[gn];
		wire [15:0] t10_e = {1'b0, t0_10};
		wire [15:0] t12_e = {1'b0, t0_12};
		assign s0_t0_w[LO +: 4] =
			({4{oh_n[0]}} & t0_5[LO +: 4])  |
			({4{oh_n[1]}} & t0_6[LO +: 4])  |
			({4{oh_n[2]}} & t12_e[LO +: 4]) |
			({4{oh_n[3]}} & t10_e[LO +: 4]);

		wire [15:0] xa_5  = {3'd0,  s0_v_c[14:2]};
		wire [15:0] xa_6  = {2'd0,  s0_v_c[14:1]};
		wire [15:0] xa_10 = {4'd0,  s0_v_c[14:3]};
		wire [15:0] xa_12 = {3'd0,  s0_v_c[14:2]};
		wire [3:0] xa_sl =
			({4{oh_n[0]}} & xa_5[LO +: 4])  |
			({4{oh_n[1]}} & xa_6[LO +: 4])  |
			({4{oh_n[2]}} & xa_12[LO +: 4]) |
			({4{oh_n[3]}} & xa_10[LO +: 4]);
		if (gn < 3) begin : g_xa_lo
			assign s0_x_adj[LO +: 4] = xa_sl;
		end else begin : g_xa_hi
			assign s0_x_adj[13:12] = xa_sl[1:0];
			wire unused_xa = &{1'b0, xa_sl[3:2]};
		end

		wire [15:0] v1 = s0_v_c;
		wire [15:0] v2 = {1'b0,   s0_v_c[15:1]};
		wire [15:0] v4 = {2'b00,  s0_v_c[15:2]};
		wire [15:0] v8 = {3'b000, s0_v_c[15:3]};
		assign s0_q_pow2[LO +: 4] =
			({4{oh_p[0]}} & v1[LO +: 4]) |
			({4{oh_p[1]}} & v2[LO +: 4]) |
			({4{oh_p[2]}} & v4[LO +: 4]) |
			({4{oh_p[3]}} & v8[LO +: 4]);
	end
	endgenerate

	/* Nibble mod stage 1 (CEIL == 0 only, 1 b3 replica per 4-bit nibble -> FO <= 12) */
	wire [1:0] m3_lo_w, m3_hi_w;
	wire [2:0] m5_lo_w, m5_hi_w;
	generate
	if (CEIL == 0) begin : g_mod_s1
		wire [3:0] m3_n0 = s0_b3_mod[0] ? s0_v_d[5:2]           : s0_v_d[4:1];
		wire [3:0] m3_n1 = s0_b3_mod[1] ? s0_v_d[9:6]           : s0_v_d[8:5];
		wire [3:0] m3_n2 = s0_b3_mod[2] ? s0_v_d[13:10]         : s0_v_d[12:9];
		wire [3:0] m3_n3 = s0_b3_mod[3] ? {3'd0, s0_v_d[14]}    : {2'd0, s0_v_d[14:13]};
		wire [3:0] m5_n0 = s0_b3_mod[4] ? s0_v_d[4:1]           : s0_v_d[3:0];
		wire [3:0] m5_n1 = s0_b3_mod[5] ? s0_v_d[8:5]           : s0_v_d[7:4];
		wire [3:0] m5_n2 = s0_b3_mod[6] ? s0_v_d[12:9]          : s0_v_d[11:8];
		wire [3:0] m5_n3 = s0_b3_mod[7] ? {2'd0, s0_v_d[14:13]} : {1'b0, s0_v_d[14:12]};
		assign m3_lo_w = add_mod3(nib_mod3(m3_n0), nib_mod3(m3_n1));
		assign m3_hi_w = add_mod3(nib_mod3(m3_n2), nib_mod3(m3_n3));
		assign m5_lo_w = add_mod5(nib_mod5(m5_n0), nib_mod5(m5_n1));
		assign m5_hi_w = add_mod5(nib_mod5(m5_n2), nib_mod5(m5_n3));
	end else begin : g_no_mod_s1
		assign m3_lo_w = 2'd0; assign m3_hi_w = 2'd0;
		assign m5_lo_w = 3'd0; assign m5_hi_w = 3'd0;
	end
	endgenerate

	wire [15:0] s1_t0;
	wire [13:0] s1_x_adj;
	wire [15:0] s1_q_pow2;
	wire [7:0]  s1_nonpow2;
	wire [2:0]  s1_v_lo;
	wire [3:0]  s1_b;
	wire [1:0]  s1_m3_lo, s1_m3_hi;
	wire [2:0]  s1_m5_lo, s1_m5_hi;
	generate
	if (PIPELINED != 0) begin : g_s1_reg
		(* extract_reset = "no" *) reg [15:0] r1_t0;
		(* extract_reset = "no" *) reg [13:0] r1_x_adj;
		(* extract_reset = "no" *) reg [15:0] r1_q_pow2;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [7:0] r1_nonpow2;
		(* extract_reset = "no" *) reg [2:0]  r1_v_lo;
		(* extract_reset = "no" *) reg [3:0]  r1_b;
		(* extract_reset = "no" *) reg [1:0]  r1_m3_lo, r1_m3_hi;
		(* extract_reset = "no" *) reg [2:0]  r1_m5_lo, r1_m5_hi;
		always @(posedge clk) begin
			if (en_eff) begin
				r1_t0      <= s0_t0_w;
				r1_x_adj   <= s0_x_adj;
				r1_q_pow2  <= s0_q_pow2;
				r1_nonpow2 <= {8{s0_nonpow2}};
				r1_v_lo    <= s0_v_d[2:0];
				r1_b       <= s0_b_rem;
				r1_m3_lo   <= m3_lo_w;
				r1_m3_hi   <= m3_hi_w;
				r1_m5_lo   <= m5_lo_w;
				r1_m5_hi   <= m5_hi_w;
			end
		end
		assign s1_t0      = r1_t0;
		assign s1_x_adj   = r1_x_adj;
		assign s1_q_pow2  = r1_q_pow2;
		assign s1_nonpow2 = r1_nonpow2;
		assign s1_v_lo    = r1_v_lo;
		assign s1_b       = r1_b;
		assign s1_m3_lo   = r1_m3_lo;
		assign s1_m3_hi   = r1_m3_hi;
		assign s1_m5_lo   = r1_m5_lo;
		assign s1_m5_hi   = r1_m5_hi;
	end else begin : g_s1_comb
		assign s1_t0      = s0_t0_w;
		assign s1_x_adj   = s0_x_adj;
		assign s1_q_pow2  = s0_q_pow2;
		assign s1_nonpow2 = {8{s0_nonpow2}};
		assign s1_v_lo    = s0_v_d[2:0];
		assign s1_b       = s0_b_rem;
		assign s1_m3_lo   = m3_lo_w;
		assign s1_m3_hi   = m3_hi_w;
		assign s1_m5_lo   = m5_lo_w;
		assign s1_m5_hi   = m5_hi_w;
	end
	endgenerate

	/* --------------------------------------------------------------------- */
	/* Stage 2: Pure 5-row CSA for 257*17*t0 + x_adj                         */
	/*          = (t0<<12) + (t0<<8) + (t0<<4) + t0 + x_adj (depth <= 7!)    */
	/* --------------------------------------------------------------------- */
	wire [27:0] r_a = {s1_t0, 12'd0};
	wire [27:0] r_b = {4'd0,  s1_t0, 8'd0};
	wire [27:0] r_c = {8'd0,  s1_t0, 4'd0};
	wire [27:0] r_d = {12'd0, s1_t0};
	wire [27:0] r_e = {14'd0, s1_x_adj};

	/* 4:2 compressor on (r_a, r_b, r_c, r_d) -> (s4, c4) */
	wire [27:0] t_ab  = r_a ^ r_b;
	wire [27:0] u_cd  = r_c ^ r_d;
	wire [27:0] co_42 = (r_a & r_b) | (t_ab & r_c);
	wire [27:0] ci_42 = {co_42[26:0], 1'b0};
	wire [27:0] sp_42 = t_ab ^ u_cd;
	wire [27:0] c4_r  = (sp_42 & ci_42) | (~sp_42 & r_d);
	wire [27:0] s4    = sp_42 ^ ci_42;
	wire [27:0] c4    = {c4_r[26:0], 1'b0};

	/* 3:2 CSA on (s4, c4, r_e) -> (csa_s_raw, csa_c_sh) */
	wire [27:0] csa_s_raw = s4 ^ c4 ^ r_e;
	wire [27:0] csa_c_raw = (s4 & c4) | (s4 & r_e) | (c4 & r_e);
	wire [27:0] csa_c_sh  = {csa_c_raw[26:0], 1'b0};

	wire [3:0] s1_rem_w;
	generate
	if (CEIL == 0) begin : g_mod_s2
		wire [1:0] s1_mod3 = add_mod3(s1_m3_lo, s1_m3_hi);
		wire [2:0] s1_mod5 = add_mod5(s1_m5_lo, s1_m5_hi);
		reg  [3:0] rem_c;
		always @(*) begin
			case (s1_b)
			4'd1:    rem_c = 4'd0;
			4'd2:    rem_c = {3'd0, s1_v_lo[0]};
			4'd4:    rem_c = {2'd0, s1_v_lo[1:0]};
			4'd5:    rem_c = {1'b0, s1_mod5};
			4'd6:    rem_c = {1'b0, s1_mod3, s1_v_lo[0]};
			4'd8:    rem_c = {1'b0, s1_v_lo[2:0]};
			4'd10:   rem_c = {s1_mod5, s1_v_lo[0]};
			4'd12:   rem_c = {s1_mod3, s1_v_lo[1:0]};
			default: rem_c = {2'd0, s1_v_lo[1:0]};
			endcase
		end
		assign s1_rem_w = rem_c;
	end else begin : g_no_mod_s2
		assign s1_rem_w = 4'd0;
	end
	endgenerate

	/* Pre-mux nonpow2 vs pow2 into Stage 2 FFs so Stage 3 is pure am_add(28) (0 post-mux!) */
	wire [27:0] s1_add_a_w, s1_add_b_w;
	wire [27:0] s1_p2_pad = {s1_q_pow2[11:0], 16'd0};
	genvar gm;
	generate
	for (gm = 0; gm < 7; gm = gm + 1) begin : g_np2_mux
		assign s1_add_a_w[gm*4 +: 4] = s1_nonpow2[gm] ? csa_s_raw[gm*4 +: 4] : s1_p2_pad[gm*4 +: 4];
		assign s1_add_b_w[gm*4 +: 4] = s1_nonpow2[gm] ? csa_c_sh[gm*4 +: 4]  : 4'd0;
	end
	endgenerate
	wire [3:0] s1_q_hi4_w = s1_nonpow2[7] ? 4'd0 : s1_q_pow2[15:12];

	wire [27:0] s2_add_a, s2_add_b;
	wire [3:0]  s2_q_hi4;
	wire [3:0]  s2_rem;
	generate
	if (PIPELINED != 0) begin : g_s2_reg
		(* extract_reset = "no" *) reg [27:0] r2_add_a, r2_add_b;
		(* extract_reset = "no" *) reg [3:0]  r2_q_hi4;
		(* extract_reset = "no" *) reg [3:0]  r2_rem;
		always @(posedge clk) begin
			if (en_eff) begin
				r2_add_a <= s1_add_a_w;
				r2_add_b <= s1_add_b_w;
				r2_q_hi4 <= s1_q_hi4_w;
				r2_rem   <= s1_rem_w;
			end
		end
		assign s2_add_a = r2_add_a;
		assign s2_add_b = r2_add_b;
		assign s2_q_hi4 = r2_q_hi4;
		assign s2_rem   = r2_rem;
	end else begin : g_s2_comb
		assign s2_add_a = s1_add_a_w;
		assign s2_add_b = s1_add_b_w;
		assign s2_q_hi4 = s1_q_hi4_w;
		assign s2_rem   = s1_rem_w;
	end
	endgenerate

	/* --------------------------------------------------------------------- */
	/* Stage 3: Pure 28-bit Kogge-Stone am_add -> registered q, r            */
	/* --------------------------------------------------------------------- */
	wire [27:0] p_hi;
	wire p_hi_co_u;
	am_add #(.W(28)) u_phi (.a(s2_add_a), .b(s2_add_b), .ci(1'b0), .s(p_hi), .co(p_hi_co_u));

	wire [15:0] q_final_w = {s2_q_hi4, p_hi[27:16]};

	generate
	if (PIPELINED != 0) begin : g_s3_reg
		(* extract_reset = "no" *) reg [15:0] r3_q;
		(* extract_reset = "no" *) reg [3:0]  r3_r;
		always @(posedge clk) begin
			if (en_eff) begin
				r3_q <= q_final_w;
				r3_r <= (CEIL != 0) ? 4'd0 : s2_rem;
			end
		end
		assign q = r3_q;
		assign r = r3_r;
	end else begin : g_s3_comb
		assign q = q_final_w;
		assign r = (CEIL != 0) ? 4'd0 : s2_rem;
	end
	endgenerate

	wire unused_ok = &{1'b0, clk, rst_n, en, t0_co_u, p_hi_co_u,
		co_42[27], c4_r[27], csa_c_raw[27], p_hi[15:0], s2_rem,
		s0_v_a[15], s0_v_b[15], s0_v_d[15], s1_v_lo, s1_b,
		s1_m3_lo, s1_m3_hi, s1_m5_lo, s1_m5_hi};
endmodule

`default_nettype wire
