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
		/* Split 4b low add (v[3:0] + b_m1) -> mid 6b & top 6b parallel +1 muxes (depth <= 10, FO <= 13) */
		wire [3:0] vp_lo;
		wire       vp_c4;
		wire [5:0] vp_mid1, vp_top1;
		wire       vp_m_co_u, vp_t_co_u;
		am_add #(.W(4)) u_vp_lo  (.a(v[3:0]),   .b(b_m1), .ci(1'b0), .s(vp_lo),   .co(vp_c4));
		am_add #(.W(6)) u_vp_mid (.a(v[9:4]),   .b(6'd1), .ci(1'b0), .s(vp_mid1), .co(vp_m_co_u));
		am_add #(.W(6)) u_vp_top (.a(v[15:10]), .b(6'd1), .ci(1'b0), .s(vp_top1), .co(vp_t_co_u));
		wire vp_c10 = vp_c4 && (&v[9:4]);
		assign vp_in = {vp_c10 ? vp_top1 : v[15:10], vp_c4 ? vp_mid1 : v[9:4], vp_lo};
		wire unused_vp_co = &{1'b0, vp_m_co_u, vp_t_co_u};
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

	/* Stage 0 nibble mod-3 and mod-5 LUTs for BOTH b[3]=0 and b[3]=1 (0 loads on PI b[3]!) */
	wire [1:0] s0_n3a_0_w, s0_n3a_1_w, s0_n3a_2_w, s0_n3a_3_w;
	wire [1:0] s0_n3b_0_w, s0_n3b_1_w, s0_n3b_2_w, s0_n3b_3_w;
	wire [2:0] s0_n5a_0_w, s0_n5a_1_w, s0_n5a_2_w, s0_n5a_3_w;
	wire [2:0] s0_n5b_0_w, s0_n5b_1_w, s0_n5b_2_w, s0_n5b_3_w;
	generate
	if (CEIL == 0) begin : g_mod_s0
		assign s0_n3a_0_w = nib_mod3(v[4:1]);
		assign s0_n3a_1_w = nib_mod3(v[8:5]);
		assign s0_n3a_2_w = nib_mod3(v[12:9]);
		assign s0_n3a_3_w = nib_mod3({1'b0, v[15:13]});
		assign s0_n3b_0_w = nib_mod3(v[5:2]);
		assign s0_n3b_1_w = nib_mod3(v[9:6]);
		assign s0_n3b_2_w = nib_mod3(v[13:10]);
		assign s0_n3b_3_w = nib_mod3({2'd0, v[15:14]});
		assign s0_n5a_0_w = nib_mod5(v[3:0]);
		assign s0_n5a_1_w = nib_mod5(v[7:4]);
		assign s0_n5a_2_w = nib_mod5(v[11:8]);
		assign s0_n5a_3_w = nib_mod5(v[15:12]);
		assign s0_n5b_0_w = nib_mod5(v[4:1]);
		assign s0_n5b_1_w = nib_mod5(v[8:5]);
		assign s0_n5b_2_w = nib_mod5(v[12:9]);
		assign s0_n5b_3_w = nib_mod5({1'b0, v[15:13]});
	end else begin : g_no_mod_s0
		assign s0_n3a_0_w = 2'd0; assign s0_n3a_1_w = 2'd0; assign s0_n3a_2_w = 2'd0; assign s0_n3a_3_w = 2'd0;
		assign s0_n3b_0_w = 2'd0; assign s0_n3b_1_w = 2'd0; assign s0_n3b_2_w = 2'd0; assign s0_n3b_3_w = 2'd0;
		assign s0_n5a_0_w = 3'd0; assign s0_n5a_1_w = 3'd0; assign s0_n5a_2_w = 3'd0; assign s0_n5a_3_w = 3'd0;
		assign s0_n5b_0_w = 3'd0; assign s0_n5b_1_w = 3'd0; assign s0_n5b_2_w = 3'd0; assign s0_n5b_3_w = 3'd0;
	end
	endgenerate

	wire [15:0] s0_v_a, s0_v_b, s0_v_c;
	wire [2:0]  s0_v_lo;
	wire [3:0]  s0_oh_np2 [0:4];
	wire [3:0]  s0_oh_p2  [0:3];
	wire [3:0]  s0_b_rem;
	wire [3:0]  s0_b3_mod;
	wire [3:0]  s0_b3_xa;
	wire        s0_nonpow2;
	wire [1:0]  s0_n3a_0, s0_n3a_1, s0_n3a_2, s0_n3a_3;
	wire [1:0]  s0_n3b_0, s0_n3b_1, s0_n3b_2, s0_n3b_3;
	wire [2:0]  s0_n5a_0, s0_n5a_1, s0_n5a_2, s0_n5a_3;
	wire [2:0]  s0_n5b_0, s0_n5b_1, s0_n5b_2, s0_n5b_3;
	generate
	if (PIPELINED != 0) begin : g_s0_reg
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [15:0] r0_v_a, r0_v_b, r0_v_c;
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0] r0_oh_np2 [0:4];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0] r0_oh_p2  [0:3];
		(* extract_reset = "no", keep = "true", dont_touch = "true" *)
		reg [3:0] r0_b3_xa;
		(* extract_reset = "no" *) reg       r0_nonpow2;
		integer ri;
		always @(posedge clk) begin
			if (en_eff) begin
				r0_v_a     <= vp_in;
				r0_v_b     <= vp_in;
				r0_v_c     <= vp_in;
				for (ri = 0; ri < 5; ri = ri + 1)
					r0_oh_np2[ri] <= oh_np2_in;
				for (ri = 0; ri < 4; ri = ri + 1)
					r0_oh_p2[ri]  <= oh_p2_in;
				r0_b3_xa   <= {4{b[3]}};
				r0_nonpow2 <= nonpow2_in;
			end
		end
		assign s0_v_a     = r0_v_a;
		assign s0_v_b     = r0_v_b;
		assign s0_v_c     = r0_v_c;
		assign s0_oh_np2[0] = r0_oh_np2[0]; assign s0_oh_np2[1] = r0_oh_np2[1];
		assign s0_oh_np2[2] = r0_oh_np2[2]; assign s0_oh_np2[3] = r0_oh_np2[3];
		assign s0_oh_np2[4] = r0_oh_np2[4];
		assign s0_oh_p2[0]  = r0_oh_p2[0];  assign s0_oh_p2[1]  = r0_oh_p2[1];
		assign s0_oh_p2[2]  = r0_oh_p2[2];  assign s0_oh_p2[3]  = r0_oh_p2[3];
		assign s0_b3_xa   = r0_b3_xa;
		assign s0_nonpow2 = r0_nonpow2;
		if (CEIL == 0) begin : g_s0_rem_reg
			(* extract_reset = "no" *) reg [3:0] r0_b_rem;
			(* extract_reset = "no", keep = "true", dont_touch = "true" *) reg [3:0] r0_b3_mod;
			(* extract_reset = "no" *) reg [2:0] r0_v_lo;
			(* extract_reset = "no" *) reg [1:0] r0_n3a_0, r0_n3a_1, r0_n3a_2, r0_n3a_3;
			(* extract_reset = "no" *) reg [1:0] r0_n3b_0, r0_n3b_1, r0_n3b_2, r0_n3b_3;
			(* extract_reset = "no" *) reg [2:0] r0_n5a_0, r0_n5a_1, r0_n5a_2, r0_n5a_3;
			(* extract_reset = "no" *) reg [2:0] r0_n5b_0, r0_n5b_1, r0_n5b_2, r0_n5b_3;
			always @(posedge clk) begin
				if (en_eff) begin
					r0_b_rem  <= b;
					r0_b3_mod <= {4{b[3]}};
					r0_v_lo   <= v[2:0];
					r0_n3a_0  <= s0_n3a_0_w; r0_n3a_1 <= s0_n3a_1_w;
					r0_n3a_2  <= s0_n3a_2_w; r0_n3a_3 <= s0_n3a_3_w;
					r0_n3b_0  <= s0_n3b_0_w; r0_n3b_1 <= s0_n3b_1_w;
					r0_n3b_2  <= s0_n3b_2_w; r0_n3b_3 <= s0_n3b_3_w;
					r0_n5a_0  <= s0_n5a_0_w; r0_n5a_1 <= s0_n5a_1_w;
					r0_n5a_2  <= s0_n5a_2_w; r0_n5a_3 <= s0_n5a_3_w;
					r0_n5b_0  <= s0_n5b_0_w; r0_n5b_1 <= s0_n5b_1_w;
					r0_n5b_2  <= s0_n5b_2_w; r0_n5b_3 <= s0_n5b_3_w;
				end
			end
			assign s0_b_rem  = r0_b_rem;
			assign s0_b3_mod = r0_b3_mod;
			assign s0_v_lo   = r0_v_lo;
			assign s0_n3a_0 = r0_n3a_0; assign s0_n3a_1 = r0_n3a_1;
			assign s0_n3a_2 = r0_n3a_2; assign s0_n3a_3 = r0_n3a_3;
			assign s0_n3b_0 = r0_n3b_0; assign s0_n3b_1 = r0_n3b_1;
			assign s0_n3b_2 = r0_n3b_2; assign s0_n3b_3 = r0_n3b_3;
			assign s0_n5a_0 = r0_n5a_0; assign s0_n5a_1 = r0_n5a_1;
			assign s0_n5a_2 = r0_n5a_2; assign s0_n5a_3 = r0_n5a_3;
			assign s0_n5b_0 = r0_n5b_0; assign s0_n5b_1 = r0_n5b_1;
			assign s0_n5b_2 = r0_n5b_2; assign s0_n5b_3 = r0_n5b_3;
		end else begin : g_s0_rem_zero
			assign s0_b_rem  = 4'd0;
			assign s0_b3_mod = 4'd0;
			assign s0_v_lo   = 3'd0;
			assign s0_n3a_0 = 2'd0; assign s0_n3a_1 = 2'd0; assign s0_n3a_2 = 2'd0; assign s0_n3a_3 = 2'd0;
			assign s0_n3b_0 = 2'd0; assign s0_n3b_1 = 2'd0; assign s0_n3b_2 = 2'd0; assign s0_n3b_3 = 2'd0;
			assign s0_n5a_0 = 3'd0; assign s0_n5a_1 = 3'd0; assign s0_n5a_2 = 3'd0; assign s0_n5a_3 = 3'd0;
			assign s0_n5b_0 = 3'd0; assign s0_n5b_1 = 3'd0; assign s0_n5b_2 = 3'd0; assign s0_n5b_3 = 3'd0;
		end
	end else begin : g_s0_comb
		assign s0_v_a     = vp_in;
		assign s0_v_b     = vp_in;
		assign s0_v_c     = vp_in;
		assign s0_v_lo    = v[2:0];
		assign s0_oh_np2[0] = oh_np2_in; assign s0_oh_np2[1] = oh_np2_in;
		assign s0_oh_np2[2] = oh_np2_in; assign s0_oh_np2[3] = oh_np2_in;
		assign s0_oh_np2[4] = oh_np2_in;
		assign s0_oh_p2[0]  = oh_p2_in;  assign s0_oh_p2[1]  = oh_p2_in;
		assign s0_oh_p2[2]  = oh_p2_in;  assign s0_oh_p2[3]  = oh_p2_in;
		assign s0_b_rem   = b;
		assign s0_b3_mod  = {4{b[3]}};
		assign s0_b3_xa   = {4{b[3]}};
		assign s0_nonpow2 = nonpow2_in;
		assign s0_n3a_0 = s0_n3a_0_w; assign s0_n3a_1 = s0_n3a_1_w;
		assign s0_n3a_2 = s0_n3a_2_w; assign s0_n3a_3 = s0_n3a_3_w;
		assign s0_n3b_0 = s0_n3b_0_w; assign s0_n3b_1 = s0_n3b_1_w;
		assign s0_n3b_2 = s0_n3b_2_w; assign s0_n3b_3 = s0_n3b_3_w;
		assign s0_n5a_0 = s0_n5a_0_w; assign s0_n5a_1 = s0_n5a_1_w;
		assign s0_n5a_2 = s0_n5a_2_w; assign s0_n5a_3 = s0_n5a_3_w;
		assign s0_n5b_0 = s0_n5b_0_w; assign s0_n5b_1 = s0_n5b_1_w;
		assign s0_n5b_2 = s0_n5b_2_w; assign s0_n5b_3 = s0_n5b_3_w;
	end
	endgenerate

	/* --------------------------------------------------------------------- */
	/* Stage 1: Four parallel constant-shifted adds (full 16-bit exact!)     */
	/* --------------------------------------------------------------------- */
	wire [15:0] t0_5_hi;
	wire [14:0] t0_6_hi, t0_10_hi;
	wire [13:0] t0_12_hi;
	wire [3:0]  t0_co;
	am_add #(.W(16)) u_t0_5  (.a({1'b0, s0_v_a[15:1]}),  .b(s0_v_a[15:0]), .ci(1'b0), .s(t0_5_hi),  .co(t0_co[0]));
	am_add #(.W(15)) u_t0_6  (.a({2'b00, s0_v_a[15:3]}), .b(s0_v_a[15:1]), .ci(1'b0), .s(t0_6_hi),  .co(t0_co[1]));
	am_add #(.W(15)) u_t0_10 (.a({1'b0, s0_v_b[15:2]}),  .b(s0_v_b[15:1]), .ci(1'b0), .s(t0_10_hi), .co(t0_co[2]));
	am_add #(.W(14)) u_t0_12 (.a({2'b00, s0_v_b[15:4]}), .b(s0_v_b[15:2]), .ci(1'b0), .s(t0_12_hi), .co(t0_co[3]));

	wire [17:0] t0_5  = {t0_co[0], t0_5_hi,  s0_v_a[0]};
	wire [17:0] t0_6  = {t0_co[1], t0_6_hi,  s0_v_a[2:1]};
	wire [17:0] t10_e = {1'b0, t0_co[2], t0_10_hi, s0_v_b[1]};
	wire [17:0] t12_e = {1'b0, t0_co[3], t0_12_hi, s0_v_b[3:2]};

	wire [17:0] s0_t0_w;
	wire [13:0] s0_x_adj;
	wire [15:0] s0_q_pow2;
	wire [13:0] xa_lo = s0_v_c[15:2];         /* v>>2 for b=5, b=6  */
	wire [13:0] xa_hi = {1'b0, s0_v_c[15:3]}; /* v>>3 for b=10, b=12 */
	wire [15:0] v1 = s0_v_c;
	wire [15:0] v2 = {1'b0,   s0_v_c[15:1]};
	wire [15:0] v4 = {2'b00,  s0_v_c[15:2]};
	wire [15:0] v8 = {3'b000, s0_v_c[15:3]};
	genvar gn;
	generate
	for (gn = 0; gn < 4; gn = gn + 1) begin : g_s1_mux
		localparam integer LO = gn * 4;
		wire [3:0] oh_n = s0_oh_np2[gn];
		wire [3:0] oh_p = s0_oh_p2[gn];
		assign s0_t0_w[LO +: 4] =
			({4{oh_n[0]}} & t0_5[LO +: 4])  |
			({4{oh_n[1]}} & t0_6[LO +: 4])  |
			({4{oh_n[2]}} & t12_e[LO +: 4]) |
			({4{oh_n[3]}} & t10_e[LO +: 4]);

		if (gn < 3) begin : g_xa_lo
			assign s0_x_adj[LO +: 4] = s0_b3_xa[gn] ? xa_hi[LO +: 4] : xa_lo[LO +: 4];
		end else begin : g_xa_hi
			assign s0_x_adj[13:12] = s0_b3_xa[3] ? xa_hi[13:12] : xa_lo[13:12];
		end

		assign s0_q_pow2[LO +: 4] =
			({4{oh_p[0]}} & v1[LO +: 4]) |
			({4{oh_p[1]}} & v2[LO +: 4]) |
			({4{oh_p[2]}} & v4[LO +: 4]) |
			({4{oh_p[3]}} & v8[LO +: 4]);
	end
	endgenerate
	assign s0_t0_w[17:16] =
		({2{s0_oh_np2[4][0]}} & t0_5[17:16])  |
		({2{s0_oh_np2[4][1]}} & t0_6[17:16])  |
		({2{s0_oh_np2[4][2]}} & t12_e[17:16]) |
		({2{s0_oh_np2[4][3]}} & t10_e[17:16]);

	/* Nibble mod stage 1 (CEIL == 0 only, 2:1 mux by replicated r0_b3_mod + add_mod3/5 -> depth <= 8, FO <= 6) */
	wire [1:0] m3_lo_w, m3_hi_w;
	wire [2:0] m5_lo_w, m5_hi_w;
	generate
	if (CEIL == 0) begin : g_mod_s1
		wire [1:0] n3_0 = s0_b3_mod[0] ? s0_n3b_0 : s0_n3a_0;
		wire [1:0] n3_1 = s0_b3_mod[0] ? s0_n3b_1 : s0_n3a_1;
		wire [1:0] n3_2 = s0_b3_mod[1] ? s0_n3b_2 : s0_n3a_2;
		wire [1:0] n3_3 = s0_b3_mod[1] ? s0_n3b_3 : s0_n3a_3;
		wire [2:0] n5_0 = s0_b3_mod[2] ? s0_n5b_0 : s0_n5a_0;
		wire [2:0] n5_1 = s0_b3_mod[2] ? s0_n5b_1 : s0_n5a_1;
		wire [2:0] n5_2 = s0_b3_mod[3] ? s0_n5b_2 : s0_n5a_2;
		wire [2:0] n5_3 = s0_b3_mod[3] ? s0_n5b_3 : s0_n5a_3;
		assign m3_lo_w = add_mod3(n3_0, n3_1);
		assign m3_hi_w = add_mod3(n3_2, n3_3);
		assign m5_lo_w = add_mod5(n5_0, n5_1);
		assign m5_hi_w = add_mod5(n5_2, n5_3);
	end else begin : g_no_mod_s1
		assign m3_lo_w = 2'd0; assign m3_hi_w = 2'd0;
		assign m5_lo_w = 3'd0; assign m5_hi_w = 3'd0;
	end
	endgenerate

	wire [17:0] s1_t0;
	wire [13:0] s1_x_adj;
	wire [15:0] s1_q_pow2;
	wire [7:0]  s1_nonpow2;
	wire [2:0]  s1_v_lo;
	wire [3:0]  s1_b;
	wire [1:0]  s1_m3_lo, s1_m3_hi;
	wire [2:0]  s1_m5_lo, s1_m5_hi;
	generate
	if (PIPELINED != 0) begin : g_s1_reg
		(* extract_reset = "no" *) reg [17:0] r1_t0;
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
				r1_v_lo    <= s0_v_lo;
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
		assign s1_v_lo    = s0_v_lo;
		assign s1_b       = s0_b_rem;
		assign s1_m3_lo   = m3_lo_w;
		assign s1_m3_hi   = m3_hi_w;
		assign s1_m5_lo   = m5_lo_w;
		assign s1_m5_hi   = m5_hi_w;
	end
	endgenerate

	/* --------------------------------------------------------------------- */
	/* Stage 2: Pure 5-row CSA for 257*17*t0 + x_adj (30-bit full exact!)    */
	/*          = (t0<<12) + (t0<<8) + (t0<<4) + t0 + x_adj (depth <= 7!)    */
	/* --------------------------------------------------------------------- */
	wire [29:0] r_a = {s1_t0, 12'd0};
	wire [29:0] r_b = {4'd0,  s1_t0, 8'd0};
	wire [29:0] r_c = {8'd0,  s1_t0, 4'd0};
	wire [29:0] r_d = {12'd0, s1_t0};
	wire [29:0] r_e = {16'd0, s1_x_adj};

	/* 4:2 compressor on (r_a, r_b, r_c, r_d) -> (s4, c4) */
	wire [29:0] t_ab  = r_a ^ r_b;
	wire [29:0] u_cd  = r_c ^ r_d;
	wire [29:0] co_42 = (r_a & r_b) | (t_ab & r_c);
	wire [29:0] ci_42 = {co_42[28:0], 1'b0};
	wire [29:0] sp_42 = t_ab ^ u_cd;
	wire [29:0] c4_r  = (sp_42 & ci_42) | (~sp_42 & r_d);
	wire [29:0] s4    = sp_42 ^ ci_42;
	wire [29:0] c4    = {c4_r[28:0], 1'b0};

	/* 3:2 CSA on (s4, c4, r_e) -> (csa_s_raw, csa_c_sh) */
	wire [29:0] csa_s_raw = s4 ^ c4 ^ r_e;
	wire [29:0] csa_c_raw = (s4 & c4) | (s4 & r_e) | (c4 & r_e);
	wire [29:0] csa_c_sh  = {csa_c_raw[28:0], 1'b0};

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

	/* Pre-mux nonpow2 vs pow2 into Stage 2 FFs so Stage 3 is pure am_add(30) (0 post-mux!) */
	wire [29:0] s1_add_a_w, s1_add_b_w;
	wire [29:0] s1_p2_pad = {s1_q_pow2[13:0], 16'd0};
	genvar gm;
	generate
	for (gm = 0; gm < 7; gm = gm + 1) begin : g_np2_mux
		assign s1_add_a_w[gm*4 +: 4] = s1_nonpow2[gm] ? csa_s_raw[gm*4 +: 4] : s1_p2_pad[gm*4 +: 4];
		assign s1_add_b_w[gm*4 +: 4] = s1_nonpow2[gm] ? csa_c_sh[gm*4 +: 4]  : 4'd0;
	end
	endgenerate
	assign s1_add_a_w[29:28] = s1_nonpow2[7] ? csa_s_raw[29:28] : s1_p2_pad[29:28];
	assign s1_add_b_w[29:28] = s1_nonpow2[7] ? csa_c_sh[29:28]  : 2'd0;
	wire [1:0] s1_q_hi2_w    = s1_nonpow2[7] ? 2'd0 : s1_q_pow2[15:14];

	wire [29:0] s2_add_a, s2_add_b;
	wire [1:0]  s2_q_hi2;
	wire [3:0]  s2_rem;
	generate
	if (PIPELINED != 0) begin : g_s2_reg
		(* extract_reset = "no" *) reg [29:0] r2_add_a, r2_add_b;
		(* extract_reset = "no" *) reg [1:0]  r2_q_hi2;
		(* extract_reset = "no" *) reg [3:0]  r2_rem;
		always @(posedge clk) begin
			if (en_eff) begin
				r2_add_a <= s1_add_a_w;
				r2_add_b <= s1_add_b_w;
				r2_q_hi2 <= s1_q_hi2_w;
				r2_rem   <= s1_rem_w;
			end
		end
		assign s2_add_a = r2_add_a;
		assign s2_add_b = r2_add_b;
		assign s2_q_hi2 = r2_q_hi2;
		assign s2_rem   = r2_rem;
	end else begin : g_s2_comb
		assign s2_add_a = s1_add_a_w;
		assign s2_add_b = s1_add_b_w;
		assign s2_q_hi2 = s1_q_hi2_w;
		assign s2_rem   = s1_rem_w;
	end
	endgenerate

	/* --------------------------------------------------------------------- */
	/* Stage 3: Pure 30-bit Kogge-Stone am_add -> registered q, r            */
	/* --------------------------------------------------------------------- */
	wire [29:0] p_hi;
	wire p_hi_co_u;
	am_add #(.W(30)) u_phi (.a(s2_add_a), .b(s2_add_b), .ci(1'b0), .s(p_hi), .co(p_hi_co_u));

	wire [15:0] q_final_w = {s2_q_hi2, p_hi[29:16]};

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

	wire unused_ok = &{1'b0, clk, rst_n, en, p_hi_co_u,
		co_42[29], c4_r[29], csa_c_raw[29], p_hi[15:0], s2_rem,
		s0_v_b[0], s0_v_lo, s0_b3_mod, s1_v_lo, s1_b,
		s0_n3a_0, s0_n3a_1, s0_n3a_2, s0_n3a_3,
		s0_n3b_0, s0_n3b_1, s0_n3b_2, s0_n3b_3,
		s0_n5a_0, s0_n5a_1, s0_n5a_2, s0_n5a_3,
		s0_n5b_0, s0_n5b_1, s0_n5b_2, s0_n5b_3,
		s0_n3a_0_w, s0_n3a_1_w, s0_n3a_2_w, s0_n3a_3_w,
		s0_n3b_0_w, s0_n3b_1_w, s0_n3b_2_w, s0_n3b_3_w,
		s0_n5a_0_w, s0_n5a_1_w, s0_n5a_2_w, s0_n5a_3_w,
		s0_n5b_0_w, s0_n5b_1_w, s0_n5b_2_w, s0_n5b_3_w,
		s1_m3_lo, s1_m3_hi, s1_m5_lo, s1_m5_hi};
endmodule

`default_nettype wire
