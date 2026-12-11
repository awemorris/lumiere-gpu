/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_eac: one EAC block's value of a texel for atg_tu_etc (the Khronos
 * Data Format Specification's EAC text; the reference model etcmodel the reference,
 * bit for bit): i_w the block as its 64-bit big-endian integer, i_k =
 * {column, row}; i_r11: R11 (else RGBA8's 8-bit alpha), i_sg signed R11.
 * 8-bit alpha: base + modifier x multiplier, clamped to [0, 255]; R11:
 * base x 8 + 4 + modifier x multiplier x 8 (multiplier 0: the modifier
 * alone), clamped to [0, 2047]; signed R11: base x 8 (base -128 as -127)
 * + the same, clamped to [-1023, 1023] (two's complement).
 *
 * Pipelined, no stall: the inputs in cycle 0; E1 the modifier (the table
 * and the index) and the base, R1; E1b the modifier times the multiplier
 * (shifts and adds), R2; E2 the sum and the clamp: o_v in cycle 2,
 * combinational (atg_tu_etc registers it).
 * See spec/gpu/tu/atg_tu_etc.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_eac #(
	parameter K_SWAP = 0
) (
	input wire clk,
	input wire rst_n,
	input wire [63:0] i_w,
	input wire [3:0] i_k,
	input wire i_r11,
	input wire i_sg,
	output wire [10:0] o_v
);
	/* The EAC modifier table lookup of table ti, index ix (4-bit magnitude). */
	function [3:0] eac_mg;
		input [3:0] ti;
		input [2:0] ix;
		reg [31:0] r;	/* the row: eight 4-bit magnitudes, the first four negative */
		begin
			case (ti)
			4'd0: r = 32'hE852F963;
			4'd1: r = 32'hC962DA73;
			4'd2: r = 32'hC741D852;
			4'd3: r = 32'hC531D642;
			4'd4: r = 32'hB752C863;
			4'd5: r = 32'hA862B973;
			4'd6: r = 32'hA763B874;
			4'd7: r = 32'hA742B853;
			4'd8: r = 32'h9751A862;
			4'd9: r = 32'h9741A852;
			4'd10: r = 32'h9731A842;
			4'd11: r = 32'h9641A752;
			4'd12: r = 32'h9632A743;
			4'd13: r = 32'h9210A321;
			4'd14: r = 32'h87539864;
			default: r = 32'h86429753;
			endcase
			eac_mg = r[4 * ix +: 4];
		end
	endfunction

	/* E0: 4 mg/mg3 candidates + balanced 16:1 eac_ix mux (rotated k bits -> gate_fo <= 14) */
	wire mul_z_w = (i_w[55:52] == 4'd0);
	wire [3:0] mg_cand  [0:3];
	wire [5:0] mg3_cand [0:3];
	genvar gi_m;
	generate
	for (gi_m = 0; gi_m < 4; gi_m = gi_m + 1) begin : g_mg_cand
		wire [3:0] mg_v = eac_mg(i_w[51:48], {1'b1, gi_m[1:0]});
		wire [5:0] mg3_v;
		wire mg3_nc;
		am_add #(.W(6)) u_mg3 (.a({2'b00, mg_v}), .b({1'b0, mg_v, 1'b0}), .ci(1'b0), .s(mg3_v), .co(mg3_nc));
		assign mg_cand[gi_m]  = mg_v;
		assign mg3_cand[gi_m] = mg3_v;
	end
	endgenerate

	wire [15:0] ix_b0_v, ix_b1_v, ix_b2_v;
	genvar gtx;
	generate
	for (gtx = 0; gtx < 16; gtx = gtx + 1) begin : g_ix_vec
		assign ix_b0_v[gtx] = i_w[45 - gtx*3 + 0];
		assign ix_b1_v[gtx] = i_w[45 - gtx*3 + 1];
		assign ix_b2_v[gtx] = i_w[45 - gtx*3 + 2];
	end
	endgenerate
	/* Balanced 4:1 muxes: !K_SWAP uses ka_oh for gb_ix=0,1 & kb_oh for gb_ix=2; K_SWAP mirrors onto kb_oh/ka_oh. */
	/* Index is always ix_vec[gb_ix][{i_k[3:2], i_k[1:0]}] regardless of K_SWAP. */
	wire [3:0] ka_oh = { i_k[3] && i_k[2],  i_k[3] && !i_k[2], !i_k[3] && i_k[2], !i_k[3] && !i_k[2]};
	wire [3:0] kb_oh = { i_k[1] && i_k[0],  i_k[1] && !i_k[0], !i_k[1] && i_k[0], !i_k[1] && !i_k[0]};
	wire [2:0] eac_ix;
	wire [15:0] ix_vec [0:2];
	assign ix_vec[0] = ix_b0_v;
	assign ix_vec[1] = ix_b1_v;
	assign ix_vec[2] = ix_b2_v;
	genvar gb_ix, gl_ix;
	generate
	for (gb_ix = 0; gb_ix < 3; gb_ix = gb_ix + 1) begin : g_ix_b
		localparam USE_KB_S1 = K_SWAP ? (gb_ix < 2) : (gb_ix == 2);
		wire [3:0] l1_4;
		for (gl_ix = 0; gl_ix < 4; gl_ix = gl_ix + 1) begin : g_ix_q
			wire [1:0] p2 = gl_ix[1:0];
			if (!USE_KB_S1) begin : g_ka_s1
				wire [3:0] d4 = {
					ix_vec[gb_ix][{2'd3, p2}], ix_vec[gb_ix][{2'd2, p2}],
					ix_vec[gb_ix][{2'd1, p2}], ix_vec[gb_ix][{2'd0, p2}]
				};
				assign l1_4[gl_ix] = |({d4[3] && ka_oh[3], d4[2] && ka_oh[2], d4[1] && ka_oh[1], d4[0] && ka_oh[0]});
			end else begin : g_kb_s1
				wire [3:0] d4 = {
					ix_vec[gb_ix][{p2, 2'd3}], ix_vec[gb_ix][{p2, 2'd2}],
					ix_vec[gb_ix][{p2, 2'd1}], ix_vec[gb_ix][{p2, 2'd0}]
				};
				assign l1_4[gl_ix] = |({d4[3] && kb_oh[3], d4[2] && kb_oh[2], d4[1] && kb_oh[1], d4[0] && kb_oh[0]});
			end
		end
		if (gb_ix < 2) begin : g_mux_s2a
			wire [1:0] s2_b = K_SWAP ? i_k[3:2] : i_k[1:0];
			wire s2_m0 = gb_ix[0] ? (s2_b[1] ? l1_4[2] : l1_4[0]) : (s2_b[0] ? l1_4[1] : l1_4[0]);
			wire s2_m1 = gb_ix[0] ? (s2_b[1] ? l1_4[3] : l1_4[1]) : (s2_b[0] ? l1_4[3] : l1_4[2]);
			assign eac_ix[gb_ix] = gb_ix[0] ? (s2_b[0] ? s2_m1 : s2_m0) : (s2_b[1] ? s2_m1 : s2_m0);
		end else begin : g_mux_s2
			wire [1:0] s2_b = K_SWAP ? i_k[1:0] : i_k[3:2];
			wire s2_m0 = s2_b[0] ? l1_4[1] : l1_4[0];
			wire s2_m1 = s2_b[0] ? l1_4[3] : l1_4[2];
			assign eac_ix[2] = s2_b[1] ? s2_m1 : s2_m0;
		end
	end
	endgenerate
	wire msgn_w = !eac_ix[2];
	wire [3:0] mg_w = (eac_ix[1:0] == 2'd0) ? mg_cand[0] :
	                  (eac_ix[1:0] == 2'd1) ? mg_cand[1] :
	                  (eac_ix[1:0] == 2'd2) ? mg_cand[2] : mg_cand[3];
	wire [5:0] mg3_w = (eac_ix[1:0] == 2'd0) ? mg3_cand[0] :
	                   (eac_ix[1:0] == 2'd1) ? mg3_cand[1] :
	                   (eac_ix[1:0] == 2'd2) ? mg3_cand[2] : mg3_cand[3];

	/* R11 vb0_neg: [2:0] always carries 1 into bit 3, [13:3] = base - mul (<= 9 cmos3) */
	wire m128_0 = (i_w[63:56] == 8'h80);
	wire [13:0] vb_r11_pos = !i_sg ? {3'd0, i_w[63:56], 3'd4} :
	                                 {{3{i_w[63]}}, i_w[63:57], (m128_0 ? 1'b1 : i_w[56]), 3'd0};
	wire [10:0] vb_r11_a = !i_sg ? {3'd0, i_w[63:56]} : {{3{i_w[63]}}, i_w[63:56]};
	wire [5:0]  vb_sub_lo;
	wire [3:0]  vb_sub_lo4;
	wire [2:0]  vb_sub_hi1;
	wire vb_bo_lo4, vb_bo_lo, vb_bo_nc1, vb_m128_nc;
	/* Bitwise 4b borrow-lookahead for base[3:0] - mul[3:0] (keeps i_w[59:52] loads <= 2) */
	wire [3:0] vb4_a = vb_r11_a[3:0], vb4_b = i_w[55:52];
	wire [3:0] vb4_p = vb4_a ^ vb4_b, vb4_bg = ~vb4_a & vb4_b, vb4_bp = ~vb4_a | vb4_b;
	wire vb4_b1 = vb4_bg[0];
	wire vb4_b2 = vb4_bg[1] | (vb4_bp[1] & vb4_bg[0]);
	wire vb4_b3 = vb4_bg[2] | (vb4_bp[2] & vb4_b2);
	assign vb_bo_lo4  = vb4_bg[3] | (vb4_bp[3] & vb4_b3);
	assign vb_sub_lo4 = {vb4_p[3] ^ vb4_b3, vb4_p[2] ^ vb4_b2, vb4_p[1] ^ vb4_b1, vb4_p[0]};
	assign vb_sub_lo  = {vb_bo_lo4 ? {!(vb_r11_a[5] ^ vb_r11_a[4]), !vb_r11_a[4]} : vb_r11_a[5:4], vb_sub_lo4};
	assign vb_bo_lo   = vb_bo_lo4 && !vb_r11_a[5] && !vb_r11_a[4];
	assign vb_sub_hi1 = {vb_r11_a[8] ^ (!vb_r11_a[7] && !vb_r11_a[6]), vb_r11_a[7] ^ !vb_r11_a[6], !vb_r11_a[6]};
	assign vb_bo_nc1 = 1'b0;
	wire [4:0] vb_sub_hi0_w = vb_r11_a[10:6];
	wire [4:0] vb_sub_hi1_w = {{2{vb_sub_hi1[2]}}, vb_sub_hi1};
	wire [10:0] vb_sub_norm = {vb_bo_lo ? vb_sub_hi1_w : vb_sub_hi0_w, vb_sub_lo};
	wire [3:0] vb_m128_lo = {
		!i_w[55] ^ (~|i_w[54:53]),
		!i_w[54] ^ (!i_w[53]),
		i_w[53],
		!i_w[52]
	};
	wire [10:0] vb_sub_m128 = {
		3'b111,
		(i_w[55:53] == 3'd0) ? 4'b1000 : 4'b0111,
		vb_m128_lo
	};
	assign vb_m128_nc = 1'b0;
	wire [2:0] vb_r11_lo3 = {!i_sg, ~mul_z_w, mul_z_w};
	wire [13:0] vb_r11_neg = {(i_sg && m128_0) ? vb_sub_m128 : vb_sub_norm, vb_r11_lo3};
	wire vb_bo_nc0 = 1'b0;

	/* Alpha (!i_r11) vb0_neg = base[7:0] - mul[3:0] + 2: m2[4:0] = 2 - mul, 4b CLA + 6b CS (<= 10 cmos3) */
	wire [3:0] m2_m = i_w[55:52];
	wire m2_c2 = !(m2_m[1] && m2_m[0]);
	wire m2_c3 = !m2_m[2] && m2_c2;
	wire [4:0] m2_v = {
		m2_m[3] || m2_m[2] || (m2_m[1] && m2_m[0]),
		!m2_m[3] ^ m2_c3,
		m2_m[2] ^ (m2_m[1] && m2_m[0]),
		!(m2_m[1] ^ m2_m[0]),
		m2_m[0]
	};
	wire [3:0] va_a = i_w[59:56], va_b = m2_v[3:0];
	wire [3:0] va_p = va_a ^ va_b, va_g = va_a & va_b, va_q = va_a | va_b;
	wire va_c1 = va_g[0];
	wire va_c2 = va_g[1] | (va_q[1] & va_c1);
	wire va_c3 = va_g[2] | (va_q[2] & va_c2);
	wire va_c4 = va_g[3] | (va_q[3] & va_c3);
	wire [3:0] va_lo = {va_p[3] ^ va_c3, va_p[2] ^ va_c2, va_p[1] ^ va_c1, va_p[0]};
	wire [3:0] va_bh = i_w[63:60];
	wire va_s = m2_v[4];
	wire va_h_c1 = va_s ^ va_bh[0];
	wire va_h_c2 = (va_s ^ va_bh[1]) && va_h_c1;
	wire va_h_c3 = (va_s ^ va_bh[2]) && va_h_c2;
	wire va_h_c4 = (va_s ^ va_bh[3]) && va_h_c3;
	wire [5:0] va_pm1 = {va_s && va_h_c4, va_h_c4, va_bh[3] ^ va_h_c3, va_bh[2] ^ va_h_c2, va_bh[1] ^ va_h_c1, !va_bh[0]};
	wire [5:0] va_hi = (va_c4 ^ va_s) ? va_pm1 : {2'b00, va_bh};
	wire vb_alp_nc0 = 1'b0;
	wire vb_alp_nc1 = 1'b0;
	wire [9:0] vb_alp_sum = {va_hi, va_lo};
	wire [13:0] vb_alp_neg = {{4{vb_alp_sum[9]}}, vb_alp_sum};
	wire [13:0] vb_alp_pos = {6'd0, i_w[63:56]};

	/* Register mg_1_r + mg3_1_hi_r + 1-hot pre-decoded mul + r11_plo (keeps i_w[52] FF loads <= 14) */
	wire [1:0] mul_lo_e0 = (i_r11 && mul_z_w) ? 2'd1 : i_w[53:52];
	wire [1:0] mul_hi_e0 = i_w[55:54];
	wire r11_plo_e0 = i_r11 && !mul_z_w;
	wire [2:0] m_lo_e0 = {
		(mul_lo_e0 == 2'd3), (mul_lo_e0 == 2'd2), (mul_lo_e0 == 2'd1)
	};
	wire [5:0] m_hi_e0 = {
		i_r11  && (mul_hi_e0 == 2'd3), i_r11  && (mul_hi_e0 == 2'd2), i_r11  && (mul_hi_e0 == 2'd1),
		!i_r11 && (mul_hi_e0 == 2'd3), !i_r11 && (mul_hi_e0 == 2'd2), !i_r11 && (mul_hi_e0 == 2'd1)
	};

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [3:0] mg_1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [4:0] mg3_1_hi_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [2:0] m_lo_1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [1:0] r11_1_plo;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [5:0] m_hi_1_a, m_hi_1_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [3:0] msgn1_lo, msgn1_hi;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [1:0] msgn1_vb;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [1:0] r11_1_vp, r11_1_vn;
	(* extract_reset = "no" *) reg [13:0] vb1_r11_p, vb1_r11_n, vb1_alp_p, vb1_alp_n;
	(* extract_reset = "no" *) reg r11_1_st, sg1_vb;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			mg_1_r     <= 4'd0;
			mg3_1_hi_r <= 5'd0;
			m_lo_1_r   <= 3'd0; r11_1_plo <= 2'd0;
			m_hi_1_a   <= 6'd0; m_hi_1_b  <= 6'd0;
			msgn1_lo   <= 4'd0; msgn1_hi  <= 4'd0;
			msgn1_vb   <= 2'd0;
			r11_1_vp   <= 2'd0; r11_1_vn  <= 2'd0;
			vb1_r11_p  <= 14'd0; vb1_r11_n <= 14'd0;
			vb1_alp_p  <= 14'd0; vb1_alp_n <= 14'd0;
			r11_1_st   <= 1'b0; sg1_vb     <= 1'b0;
		end else begin
			mg_1_r     <= mg_w[3:0];
			mg3_1_hi_r <= mg3_w[5:1];
			m_lo_1_r   <= m_lo_e0; r11_1_plo <= {2{r11_plo_e0}};
			m_hi_1_a   <= m_hi_e0; m_hi_1_b  <= m_hi_e0;
			msgn1_lo   <= {4{msgn_w}};
			msgn1_hi   <= {4{msgn_w}};
			msgn1_vb   <= {2{msgn_w}};
			r11_1_vp   <= {2{i_r11}};
			r11_1_vn   <= {2{i_r11}};
			vb1_r11_p  <= vb_r11_pos;
			vb1_r11_n  <= vb_r11_neg;
			vb1_alp_p  <= vb_alp_pos;
			vb1_alp_n  <= vb_alp_neg;
			r11_1_st   <= i_r11;
			sg1_vb     <= i_sg;
		end
	end

	/* ---- E1 -> E1b: 1-hot mul/shift select for t_lo_pos/t_hi_pos, sign XOR after mux, 3:2 CSA ---- */
	wire [3:0] mg_1_w  = mg_1_r;
	wire [5:0] mg3_1_w = {mg3_1_hi_r, mg_1_r[0]};
	wire [5:0] plo_6_pos = {
		m_lo_1_r[0] ? {2'd0, mg_1_w[3:0]}       : 6'd0
	} | {
		m_lo_1_r[1] ? {1'd0, mg_1_w[3:0], 1'd0} : 6'd0
	} | {
		m_lo_1_r[2] ? mg3_1_w                   : 6'd0
	};
	wire [13:0] t_lo_pos = {
		5'd0,
		r11_1_plo[1] ? plo_6_pos[5:3] : 3'd0,
		r11_1_plo[0] ? {plo_6_pos[2:0], 3'd0} : plo_6_pos[5:0]
	};

	wire [5:0] phi_pos_lo = {
		m_hi_1_a[0] ? {2'd0, mg_1_w[3:0]}       : 6'd0
	} | {
		m_hi_1_a[1] ? {1'd0, mg_1_w[3:0], 1'd0} : 6'd0
	} | {
		m_hi_1_a[2] ? mg3_1_w                   : 6'd0
	};
	wire [5:0] phi_pos_hi = {
		m_hi_1_b[3] ? {2'd0, mg_1_w[3:0]}       : 6'd0
	} | {
		m_hi_1_b[4] ? {1'd0, mg_1_w[3:0], 1'd0} : 6'd0
	} | {
		m_hi_1_b[5] ? mg3_1_w                   : 6'd0
	};
	wire [13:0] t_hi_pos = {3'd0, phi_pos_hi[5:0], 5'd0} | {6'd0, phi_pos_lo[5:0], 2'd0};

	wire [13:0] t_lo = {
		msgn1_lo[1] ? ~t_lo_pos[13:7] : t_lo_pos[13:7],
		msgn1_lo[0] ? ~t_lo_pos[6:0]  : t_lo_pos[6:0]
	};
	wire [13:0] t_hi = {
		msgn1_hi[1] ? ~t_hi_pos[13:7] : t_hi_pos[13:7],
		msgn1_hi[0] ? ~t_hi_pos[6:0]  : t_hi_pos[6:0]
	};
	wire [13:0] vb1_pos_mux = {
		r11_1_vp[1] ? vb1_r11_p[13:7] : vb1_alp_p[13:7],
		r11_1_vp[0] ? vb1_r11_p[6:0]  : vb1_alp_p[6:0]
	};
	wire [13:0] vb1_neg_mux = {
		r11_1_vn[1] ? vb1_r11_n[13:7] : vb1_alp_n[13:7],
		r11_1_vn[0] ? vb1_r11_n[6:0]  : vb1_alp_n[6:0]
	};
	wire [13:0] vb1  = {
		msgn1_vb[1] ? vb1_neg_mux[13:7] : vb1_pos_mux[13:7],
		msgn1_vb[0] ? vb1_neg_mux[6:0]  : vb1_pos_mux[6:0]
	};

	wire [13:0] cs0_s = t_lo ^ t_hi ^ vb1;
	wire [13:0] cs0_c = {(t_lo[12:0] & t_hi[12:0]) | (t_lo[12:0] & vb1[12:0]) | (t_hi[12:0] & vb1[12:0]), 1'b0};

	(* extract_reset = "no" *) reg [13:0] ev_s2, ev_c2;
	(* extract_reset = "no" *) reg r11_2, sg2;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ev_s2 <= 14'd0;
			ev_c2 <= 14'd0;
			r11_2 <= 1'b0;
			sg2   <= 1'b0;
		end else begin
			ev_s2 <= cs0_s;
			ev_c2 <= cs0_c;
			r11_2 <= r11_1_st;
			sg2   <= sg1_vb;
		end
	end

	/* ---- E1b -> E2: final 14-bit adder (<= 9 FO4) ---- */
	wire [13:0] ev;
	wire e_nc;

	am_add #(.W(14)) u_ev (.a(ev_s2), .b(ev_c2), .ci(1'b0), .s(ev), .co(e_nc));

	(* extract_reset = "no", max_fanout = 16 *) reg [13:0] ev3;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg r11_3_a, r11_3_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg sg3_a, sg3_b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ev3 <= 14'd0;
			r11_3_a <= 1'b0;
			r11_3_b <= 1'b0;
			sg3_a <= 1'b0;
			sg3_b <= 1'b0;
		end else begin
			ev3 <= ev;
			r11_3_a <= r11_2;
			r11_3_b <= r11_2;
			sg3_a <= sg2;
			sg3_b <= sg2;
		end
	end

	/* ---- E2: shallow bit-level clamp (<= 5 FO4) ---- */
	wire [13:0] v = ev3;
	wire ovf_u8  = |v[12:8];
	wire ovf_u11 = |v[12:11];
	wire lo_s11  = v[13] && (!(&v[12:10]) || (v[9:0] == 10'd0));
	wire hi_s11  = !v[13] && (|v[12:10]);
	wire [7:0]  o_u8  = v[13] ? 8'd0 : ovf_u8 ? 8'hFF : v[7:0];
	wire [10:0] o_u11 = v[13] ? 11'd0 : ovf_u11 ? 11'h7FF : v[10:0];
	wire [10:0] o_s11 = lo_s11 ? 11'h401 : hi_s11 ? 11'h3FF : v[10:0];
	wire [10:0] o_r11 = {sg3_b ? o_s11[10:6] : o_u11[10:6], sg3_a ? o_s11[5:0] : o_u11[5:0]};
	assign o_v = {
		r11_3_b ? o_r11[10:5] : {3'd0, o_u8[7:5]},
		r11_3_a ? o_r11[4:0]  : o_u8[4:0]
	};

	wire unused_ok = &{1'b0, e_nc, vb_bo_nc0, vb_bo_nc1, vb_m128_nc, vb_alp_nc0, vb_alp_nc1};
endmodule

`default_nettype wire
