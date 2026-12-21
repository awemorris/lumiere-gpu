/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_f2fix: backward compatibility wrapper around am_fp_f2fix
 * with W=24, F=8, SIGNED=1, ROUND=1, SATURATE=1, SAT_BITS=22, plus
 * 5nm 1.5 GHz pipelined float<->fixed conversion engines:
 *   - atg_rx_f2fix_pipe (LAT = 6)
 *   - atg_rx_fix2f_pipe (LAT = 5)
 * See rtl/library/fp/am_fp_f2fix.v and rtl/library/fp/am_fp_fix2f.v.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_f2fix #(
	parameter USE_DSP = 0,
	parameter LAT = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire [31:0] f,
	output wire [23:0] q
);
	am_fp_f2fix #(
		.W(24),
		.F(8),
		.SIGNED(1),
		.ROUND(1),
		.SATURATE(1),
		.SAT_BITS(22),
		.USE_DSP(USE_DSP),
		.LAT(LAT)
	) u_impl (
		.clk(clk),
		.rst_n(rst_n),
		.en(en),
		.f(f),
		.q(q)
	);

	wire unused_ok = &{1'b0, rst_n};
endmodule

/*
 * atg_rx_f2fix_pipe: 6-stage pipelined IEEE-754 fp32 -> signed 24-bit Q15.8
 * fixed-point converter with RNE rounding and 22-bit magnitude saturation.
 * Strictly <= 2 LUT6 levels per stage, 0 Pre-CARRY4 LUTs, <= 1 Post-CARRY4 LUT,
 * and fanout <= 16 on all internal nets.
 */
`ifndef SYNTH_ASIC
(* keep_hierarchy = "yes" *)
`endif
module atg_rx_f2fix_pipe (
	input wire clk,
	input wire rst_n,
	input wire [31:0] i_f,
	output reg [23:0] o_q
);
	localparam [7:0] E_BASE = 8'd142;	/* 127 + 24 - 1 - 8 */
	localparam [7:0] E_MIN  = 8'd118;	/* 127 - 8 - 1 */

	/* Stage 1: Exponent subtractors & NaN/Zero/Underflow/Overflow flags */
	wire [7:0] sh_w;
	wire bo_s_unused, bo_udf_w, bo_lt_ebase_w;
	am_sub #(.W(8)) u_s  (.a(E_BASE),      .b(i_f[30:23]), .bi(1'b0), .d(sh_w),      .bo(bo_s_unused));
`ifdef SYNTH_ASIC
	wire [6:0] uf_unused, ov_unused;
	am_sub #(.W(7)) u_uf (.a(i_f[30:24]),  .b(E_MIN[7:1]),  .bi(1'b0), .d(uf_unused), .bo(bo_udf_w));
	am_sub #(.W(7)) u_ov (.a(i_f[30:24]),  .b(E_BASE[7:1]), .bi(1'b0), .d(ov_unused), .bo(bo_lt_ebase_w));
`else
	wire [7:0] uf_unused, ov_unused;
	am_sub #(.W(8)) u_uf (.a(i_f[30:23]),  .b(E_MIN),      .bi(1'b0), .d(uf_unused), .bo(bo_udf_w));
	am_sub #(.W(8)) u_ov (.a(i_f[30:23]),  .b(E_BASE),     .bi(1'b0), .d(ov_unused), .bo(bo_lt_ebase_w));
`endif

	(* keep = "true" *) wire m_nz0 = |i_f[5:0];
	(* keep = "true" *) wire m_nz1 = |i_f[11:6];
	(* keep = "true" *) wire m_nz2 = |i_f[17:12];
	(* keep = "true" *) wire m_nz3 = |i_f[22:18];
	(* keep = "true" *) wire e_ff0 = &i_f[30:27];
	(* keep = "true" *) wire e_ff1 = &i_f[26:23];
	(* keep = "true" *) wire e_z0  = ~|i_f[30:27];
	(* keep = "true" *) wire e_z1  = ~|i_f[26:23];

`ifdef SYNTH_ASIC
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [1:0] r_sh1_hi [0:7];
	(* keep = "true", dont_touch = "true", extract_reset = "no" *) reg [2:0] r_sh1_lo [0:7];
`else
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [1:0] r_sh1_hi [0:15];
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [2:0] r_sh1_lo [0:15];
`endif
	(* extract_reset = "no" *) reg [22:0] r_mant1;
	(* extract_reset = "no" *) reg r_sign1, r_bo_udf1, r_bo_lt_eb1, r_eff1, r_ez1, r_mnz1;

	integer is1;
	always @(posedge clk) begin
`ifdef SYNTH_ASIC
		for (is1 = 0; is1 < 8; is1 = is1 + 1) begin
`else
		for (is1 = 0; is1 < 16; is1 = is1 + 1) begin
`endif
			r_sh1_hi[is1] <= sh_w[4:3];
			r_sh1_lo[is1] <= sh_w[2:0];
		end
		r_mant1     <= i_f[22:0];
		r_sign1     <= i_f[31];
		r_bo_udf1   <= bo_udf_w;
		r_bo_lt_eb1 <= bo_lt_ebase_w;
		r_eff1      <= e_ff0 && e_ff1;
		r_ez1       <= e_z0 && e_z1;
		r_mnz1      <= m_nz0 || m_nz1 || m_nz2 || m_nz3;
	end

	/* Stage 2: Coarse right shift by {r_sh1_hi, 3'b000} (0, 8, 16, 24) - 1 LUT6 level */
	wire [71:0] in_s2_pad = {24'd0, 1'b1, r_mant1, 24'd0};
	wire [47:0] c2_w;
	genvar gi;
	generate
	for (gi = 0; gi < 16; gi = gi + 1) begin : g_c2
`ifdef SYNTH_ASIC
		wire [1:0] sel = r_sh1_hi[gi / 2];
`else
		wire [1:0] sel = r_sh1_hi[gi];
`endif
		wire [2:0] s0 = in_s2_pad[3 * gi +: 3];
		wire [2:0] s1 = in_s2_pad[3 * gi + 8  +: 3];
		wire [2:0] s2 = in_s2_pad[3 * gi + 16 +: 3];
		wire [2:0] s3 = in_s2_pad[3 * gi + 24 +: 3];
		assign c2_w[3 * gi +: 3] = (sel == 2'd0) ? s0 : ((sel == 2'd1) ? s1 : ((sel == 2'd2) ? s2 : s3));
	end
	endgenerate

	(* extract_reset = "no" *) reg [47:0] r_c2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [2:0] r_sh2_lo [0:15];
	(* extract_reset = "no" *) reg r_sign2, r_zero2, r_ovf2;
	integer is2;
	always @(posedge clk) begin
		r_c2 <= c2_w;
		for (is2 = 0; is2 < 16; is2 = is2 + 1)
`ifdef SYNTH_ASIC
			r_sh2_lo[is2] <= r_sh1_lo[is2 / 2];
`else
			r_sh2_lo[is2] <= r_sh1_lo[is2];
`endif
		r_sign2 <= r_sign1;
		r_zero2 <= (r_eff1 && r_mnz1) || r_ez1 || r_bo_udf1;
		r_ovf2  <= !r_bo_lt_eb1;
	end

	/* Stage 3: Fine right shift by r_sh2_lo[2:0] (0..7) - 2 LUT6 levels */
	wire [54:0] c2_pad = {7'd0, r_c2};
	wire [47:0] sh3_w;
	generate
	for (gi = 0; gi < 16; gi = gi + 1) begin : g_f3
		wire [2:0] sel = r_sh2_lo[gi];
		(* keep = "true" *) wire [2:0] m_lo = sel[1] ?
			(sel[0] ? c2_pad[3 * gi + 3 +: 3] : c2_pad[3 * gi + 2 +: 3]) :
			(sel[0] ? c2_pad[3 * gi + 1 +: 3] : c2_pad[3 * gi + 0 +: 3]);
		(* keep = "true" *) wire [2:0] m_hi = sel[1] ?
			(sel[0] ? c2_pad[3 * gi + 7 +: 3] : c2_pad[3 * gi + 6 +: 3]) :
			(sel[0] ? c2_pad[3 * gi + 5 +: 3] : c2_pad[3 * gi + 4 +: 3]);
		assign sh3_w[3 * gi +: 3] = sel[2] ? m_hi : m_lo;
	end
	endgenerate

	(* extract_reset = "no" *) reg [47:0] r_sh3;
	(* extract_reset = "no" *) reg r_sign3, r_zero3, r_ovf3;
	always @(posedge clk) begin
		r_sh3   <= sh3_w;
		r_sign3 <= r_sign2;
		r_zero3 <= r_zero2;
		r_ovf3  <= r_ovf2;
	end

	/* Stage 4: Guard / Sticky / Round-up evaluation (2 LUT6 levels, 0 CARRY4s) */
	(* keep = "true" *) wire st_0 = |r_sh3[5:0];
	(* keep = "true" *) wire st_1 = |r_sh3[11:6];
	(* keep = "true" *) wire st_2 = |r_sh3[17:12];
	(* keep = "true" *) wire st_3 = |r_sh3[22:18];
	wire round_up_w = r_sh3[23] && (r_sh3[24] || st_0 || st_1 || st_2 || st_3);

	(* extract_reset = "no" *) reg [23:0] r_unrnd4;
	(* extract_reset = "no" *) reg r_rup4, r_sign4, r_zero4, r_ovf4;
	always @(posedge clk) begin
		r_unrnd4 <= r_sh3[47:24];
		r_rup4   <= round_up_w;
		r_sign4  <= r_sign3;
		r_zero4  <= r_zero3;
		r_ovf4   <= r_ovf3;
	end

	/* Stage 5: Rounding increment (am_add W=24, 0 Pre-CARRY4 LUTs, <= 1 Post-CARRY4 LUT) */
	wire [23:0] rnd_w;
	wire rnd_co_unused;
	am_add #(.W(24)) u_rnd (.a(r_unrnd4), .b(24'd0), .ci(r_rup4), .s(rnd_w), .co(rnd_co_unused));

	(* extract_reset = "no" *) reg [23:0] r_rnd5;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg r_sign5_add_0, r_sign5_add_1, r_sign5_add_2, r_sign5_lo, r_sign5_hi;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg r_sign5_sat_0, r_sign5_sat_1, r_sign5_sat_2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg r_zero5_0, r_zero5_1, r_zero5_2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg r_ovf5_0, r_ovf5_1, r_ovf5_2;
	wire ovf5_w = r_ovf4 || rnd_w[23] || rnd_w[22];

	always @(posedge clk) begin
		r_rnd5        <= rnd_w;
		r_sign5_add_0 <= r_sign4;
		r_sign5_add_1 <= r_sign4;
		r_sign5_add_2 <= r_sign4;
		r_sign5_lo    <= r_sign4;
		r_sign5_hi    <= r_sign4;
		r_sign5_sat_0 <= r_sign4;
		r_sign5_sat_1 <= r_sign4;
		r_sign5_sat_2 <= r_sign4;
		r_zero5_0     <= r_zero4;
		r_zero5_1     <= r_zero4;
		r_zero5_2     <= r_zero4;
		r_ovf5_0      <= ovf5_w;
		r_ovf5_1      <= ovf5_w;
		r_ovf5_2      <= ovf5_w;
	end

	/* Stage 6: Sign conversion (3x 8-bit parallel carry-select negate) & Saturation */
`ifdef SYNTH_KINTEX7
	wire [23:0] rs_in_w = {r_sign5_hi ? ~r_rnd5[23:12] : r_rnd5[23:12],
		r_sign5_lo ? ~r_rnd5[11:0] : r_rnd5[11:0]};
	wire [23:0] sres_w;
	wire sres_co_unused;
	am_add #(.W(24)) u_rs (.a(rs_in_w), .b(24'd0), .ci(r_sign5_add_0), .s(sres_w), .co(sres_co_unused));
	wire unused_s5_k7 = &{1'b0, r_sign5_add_1, r_sign5_add_2};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [23:0] rs_in_w = {r_sign5_hi ? ~r_rnd5[23:12] : r_rnd5[23:12],
		r_sign5_lo ? ~r_rnd5[11:0] : r_rnd5[11:0]};
	wire [23:0] sres_w;
	wire sres_co_unused;
	am_add #(.W(24)) u_rs (.a(rs_in_w), .b(24'd0), .ci(r_sign5_add_0), .s(sres_w), .co(sres_co_unused));
	wire unused_s5_ku = &{1'b0, r_sign5_add_1, r_sign5_add_2};
`else
	wire [7:0] rs_neg_lo, rs_neg_m0, rs_neg_h0;
	wire rs_nz_lo = |r_rnd5[7:0];
	wire rs_nz_m  = |r_rnd5[15:8];
	wire rs_co_un0, rs_co_un1, rs_co_un2;
	am_add #(.W(8)) u_rs_lo (.a(~r_rnd5[7:0]),   .b(8'd0), .ci(1'b1),                .s(rs_neg_lo), .co(rs_co_un0));
	am_add #(.W(8)) u_rs_m  (.a(~r_rnd5[15:8]),  .b(8'd0), .ci(!rs_nz_lo),           .s(rs_neg_m0), .co(rs_co_un1));
	am_add #(.W(8)) u_rs_h  (.a(~r_rnd5[23:16]), .b(8'd0), .ci(!rs_nz_lo && !rs_nz_m), .s(rs_neg_h0), .co(rs_co_un2));
	wire [23:0] sres_w = {
		r_sign5_add_2 ? rs_neg_h0 : r_rnd5[23:16],
		r_sign5_add_1 ? rs_neg_m0 : r_rnd5[15:8],
		r_sign5_add_0 ? rs_neg_lo : r_rnd5[7:0]
	};
	wire sres_co_unused = &{1'b0, rs_co_un0, rs_co_un1, rs_co_un2, r_sign5_lo, r_sign5_hi};
`endif

	wire [7:0] sat_0 = r_sign5_sat_0 ? 8'h01 : 8'hFF;
	wire [7:0] sat_1 = r_sign5_sat_1 ? 8'h00 : 8'hFF;
	wire [7:0] sat_2 = r_sign5_sat_2 ? 8'hC0 : 8'h3F;

	always @(posedge clk) begin
		o_q[7:0]   <= r_zero5_0 ? 8'd0 : (r_ovf5_0 ? sat_0 : sres_w[7:0]);
		o_q[15:8]  <= r_zero5_1 ? 8'd0 : (r_ovf5_1 ? sat_1 : sres_w[15:8]);
		o_q[23:16] <= r_zero5_2 ? 8'd0 : (r_ovf5_2 ? sat_2 : sres_w[23:16]);
	end

	wire unused_ok = &{1'b0, rst_n, bo_s_unused, uf_unused, ov_unused, rnd_co_unused, sres_co_unused};
endmodule

/*
 * atg_rx_fix2f_pipe: 5-stage pipelined W-bit fixed-point -> IEEE-754 fp32 converter.
 * Strictly <= 3 LUT6 levels per stage, 0 Pre-CARRY4 LUTs, 0 Post-CARRY4 LUTs,
 * and fanout <= 16 on all internal nets.
 */
`ifndef SYNTH_ASIC
(* keep_hierarchy = "yes" *)
`endif
module atg_rx_fix2f_pipe #(
	parameter W = 17,
	parameter F = 0,
	parameter SIGNED = 1
) (
	input wire clk,
	input wire rst_n,
	input wire [W-1:0] i_v,
	output wire [31:0] o_f
);
	localparam [7:0] E0 = 127 + W - 1 - F;
	localparam integer PAD = 24 - W;

	/* Stage 1: Absolute value (am_addsub W=W, 0 Pre-CARRY4 LUTs, 0 Post-CARRY4 LUTs) */
	wire sign_w = (SIGNED != 0) ? i_v[W-1] : 1'b0;
	wire [W-1:0] m_w;
	wire m_co_unused;
	generate
	if (SIGNED != 0) begin : g_signed
`ifdef SYNTH_ASIC
		/* Pure-gate 3->9->24 prefix-OR abs: m_w[k] = i_v[k] ^ (sign_w & (|i_v[k-1:0])) (<= 7 cmos3) */
		wire [23:0] iv_pad = {{(24-W){1'b0}}, i_v};
		wire [7:0] iv_o3 = {
			|iv_pad[23:21], |iv_pad[20:18], |iv_pad[17:15], |iv_pad[14:12],
			|iv_pad[11:9],  |iv_pad[8:6],   |iv_pad[5:3],   |iv_pad[2:0]
		};
		wire iv_o9_0 = |iv_o3[2:0];
		wire iv_o9_1 = |iv_o3[5:3];
		wire iv_o9_0_b = |iv_o3[2:0];
		wire iv_o9_1_b = |iv_o3[5:3];
		wire sign_w_lo = (SIGNED != 0) ? i_v[W-1] : 1'b0;
		wire sign_w_hi = (SIGNED != 0) ? i_v[W-1] : 1'b0;
		wire [23:0] or_lo;
		assign or_lo[0]  = 1'b0;
		assign or_lo[1]  = iv_pad[0];
		assign or_lo[2]  = iv_pad[0]  | iv_pad[1];
		assign or_lo[3]  = iv_o3[0];
		assign or_lo[4]  = iv_o3[0]   | iv_pad[3];
		assign or_lo[5]  = iv_o3[0]   | iv_pad[3]  | iv_pad[4];
		assign or_lo[6]  = iv_o3[0]   | iv_o3[1];
		assign or_lo[7]  = iv_o3[0]   | iv_o3[1]   | iv_pad[6];
		assign or_lo[8]  = iv_o3[0]   | iv_o3[1]   | iv_pad[6]  | iv_pad[7];
		assign or_lo[9]  = iv_o9_0;
		assign or_lo[10] = iv_o9_0    | iv_pad[9];
		assign or_lo[11] = iv_o9_0    | iv_pad[9]  | iv_pad[10];
		assign or_lo[12] = iv_o9_0    | iv_o3[3];
		assign or_lo[13] = iv_o9_0    | iv_o3[3]   | iv_pad[12];
		assign or_lo[14] = iv_o9_0    | iv_o3[3]   | iv_pad[12] | iv_pad[13];
		assign or_lo[15] = iv_o9_0_b  | iv_o3[3]   | iv_o3[4];
		assign or_lo[16] = iv_o9_0_b  | iv_o3[3]   | iv_o3[4]   | iv_pad[15];
		assign or_lo[17] = iv_o9_0_b  | iv_o3[3]   | iv_o3[4]   | iv_pad[15] | iv_pad[16];
		assign or_lo[18] = iv_o9_0_b  | iv_o9_1_b;
		assign or_lo[19] = iv_o9_0_b  | iv_o9_1_b  | iv_pad[18];
		assign or_lo[20] = iv_o9_0_b  | iv_o9_1_b  | iv_pad[18] | iv_pad[19];
		assign or_lo[21] = iv_o9_0_b  | iv_o9_1_b  | iv_o3[6];
		assign or_lo[22] = iv_o9_0_b  | iv_o9_1_b  | iv_o3[6]   | iv_pad[21];
		assign or_lo[23] = iv_o9_0_b  | iv_o9_1_b  | iv_o3[6]   | iv_pad[21] | iv_pad[22];
		genvar g_ab;
		for (g_ab = 0; g_ab < W; g_ab = g_ab + 1) begin : g_abs_bit
			wire sb = (g_ab < 8) ? sign_w_lo : sign_w_hi;
			assign m_w[g_ab] = i_v[g_ab] ^ (sb & or_lo[g_ab]);
		end
		assign m_co_unused = iv_o3[7] & (&or_lo[23:0]);
`else
		am_addsub #(.W(W)) u_m (.a({W{1'b0}}), .b(i_v), .sub(sign_w), .s(m_w), .co(m_co_unused));
`endif
	end else begin : g_unsigned
		assign m_w = i_v;
		assign m_co_unused = 1'b0;
	end
	endgenerate

	wire [23:0] m24_w;
	generate
	if (PAD > 0) begin : g_pad
		assign m24_w = {m_w, {PAD{1'b0}}};
	end else begin : g_nopad
		assign m24_w = m_w[23:0];
	end
	endgenerate

	(* extract_reset = "no" *) reg [23:0] r_m1;
	(* extract_reset = "no" *) reg r_sign1;
	always @(posedge clk) begin
		r_m1    <= m24_w;
		r_sign1 <= sign_w;
	end

	atg_rx_fix2f_s2to5 #(.E0(E0)) u_s2to5 (
		.clk(clk), .r_m1(r_m1), .r_sign1(r_sign1), .o_f(o_f)
	);

	wire unused_ok = &{1'b0, rst_n, m_co_unused};
endmodule

/*
 * atg_rx_fix2f_pipe_split: ASIC variant accepting split operand copies (i_v_b)
 * so prefix-OR and sign XOR fanout remain <= 16 for wide inputs (e.g. W=21).
 */
module atg_rx_fix2f_pipe_split #(
	parameter W = 21,
	parameter F = 3,
	parameter SIGNED = 1
) (
	input wire clk,
	input wire rst_n,
	input wire [W-1:0] i_v,
	input wire [W-1:0] i_v_b,
	input wire i_sign_c,
	output wire [31:0] o_f
);
	localparam [7:0] E0 = 127 + W - 1 - F;
	localparam integer PAD = 24 - W;

	wire sign_w_a = (SIGNED != 0) ? i_v[W-1]   : 1'b0;
	wire sign_w_b = (SIGNED != 0) ? i_v_b[W-1] : 1'b0;
	wire sign_w_c = (SIGNED != 0) ? i_sign_c   : 1'b0;
	wire [W-1:0] m_w;
	wire m_co_unused;
	generate
	if (SIGNED != 0) begin : g_signed
		wire [23:0] iv_pad_a = {{(24-W){1'b0}}, i_v};
		wire [23:0] iv_pad_b = {{(24-W){1'b0}}, i_v_b};
		wire [7:0] iv_o3_a = {
			|iv_pad_a[23:21], |iv_pad_a[20:18], |iv_pad_a[17:15], |iv_pad_a[14:12],
			|iv_pad_a[11:9],  |iv_pad_a[8:6],   |iv_pad_a[5:3],   |iv_pad_a[2:0]
		};
		wire [7:0] iv_o3_b = {
			|iv_pad_b[23:21], |iv_pad_b[20:18], |iv_pad_b[17:15], |iv_pad_b[14:12],
			|iv_pad_b[11:9],  |iv_pad_b[8:6],   |iv_pad_b[5:3],   |iv_pad_b[2:0]
		};
		wire iv_o9_0_a = |iv_o3_a[2:0];
		wire iv_o9_0_b = |iv_o3_b[2:0];
		wire iv_o9_1_b = |iv_o3_b[5:3];
		wire [23:0] or_lo;
		assign or_lo[0]  = 1'b0;
		assign or_lo[1]  = iv_pad_a[0];
		assign or_lo[2]  = iv_pad_a[0]  | iv_pad_a[1];
		assign or_lo[3]  = iv_o3_a[0];
		assign or_lo[4]  = iv_o3_a[0]   | iv_pad_a[3];
		assign or_lo[5]  = iv_o3_a[0]   | iv_pad_a[3]  | iv_pad_a[4];
		assign or_lo[6]  = iv_o3_a[0]   | iv_o3_a[1];
		assign or_lo[7]  = iv_o3_a[0]   | iv_o3_a[1]   | iv_pad_a[6];
		assign or_lo[8]  = iv_o3_a[0]   | iv_o3_a[1]   | iv_pad_a[6]  | iv_pad_a[7];
		assign or_lo[9]  = iv_o9_0_a;
		assign or_lo[10] = iv_o9_0_a    | iv_pad_a[9];
		assign or_lo[11] = iv_o9_0_a    | iv_pad_a[9]  | iv_pad_a[10];
		assign or_lo[12] = iv_o9_0_a    | iv_o3_a[3];
		assign or_lo[13] = iv_o9_0_a    | iv_o3_a[3]   | iv_pad_a[12];
		assign or_lo[14] = iv_o9_0_a    | iv_o3_a[3]   | iv_pad_a[12] | iv_pad_a[13];
		assign or_lo[15] = iv_o9_0_b    | iv_o3_b[3]   | iv_o3_b[4];
		assign or_lo[16] = iv_o9_0_b    | iv_o3_b[3]   | iv_o3_b[4]   | iv_pad_b[15];
		assign or_lo[17] = iv_o9_0_b    | iv_o3_b[3]   | iv_o3_b[4]   | iv_pad_b[15] | iv_pad_b[16];
		assign or_lo[18] = iv_o9_0_b    | iv_o9_1_b;
		assign or_lo[19] = iv_o9_0_b    | iv_o9_1_b    | iv_pad_b[18];
		assign or_lo[20] = iv_o9_0_b    | iv_o9_1_b    | iv_pad_b[18] | iv_pad_b[19];
		assign or_lo[21] = iv_o9_0_b    | iv_o9_1_b    | iv_o3_b[6];
		assign or_lo[22] = iv_o9_0_b    | iv_o9_1_b    | iv_o3_b[6]   | iv_pad_b[21];
		assign or_lo[23] = iv_o9_0_b    | iv_o9_1_b    | iv_o3_b[6]   | iv_pad_b[21] | iv_pad_b[22];
		genvar g_ab;
		for (g_ab = 0; g_ab < W; g_ab = g_ab + 1) begin : g_abs_bit
			wire s_bit = (g_ab < 7) ? sign_w_a : ((g_ab < 14) ? sign_w_b : sign_w_c);
			wire v_bit = (g_ab < 15) ? i_v[g_ab] : i_v_b[g_ab];
			assign m_w[g_ab] = v_bit ^ (s_bit & or_lo[g_ab]);
		end
		assign m_co_unused = iv_o3_b[7] & (&or_lo[23:0]);
	end else begin : g_unsigned
		assign m_w = i_v;
		assign m_co_unused = 1'b0;
	end
	endgenerate

	wire [23:0] m24_w;
	generate
	if (PAD > 0) begin : g_pad
		assign m24_w = {m_w, {PAD{1'b0}}};
	end else begin : g_nopad
		assign m24_w = m_w[23:0];
	end
	endgenerate

	(* extract_reset = "no" *) reg [23:0] r_m1;
	(* extract_reset = "no" *) reg r_sign1;
	always @(posedge clk) begin
		r_m1    <= m24_w;
		r_sign1 <= sign_w_c;
	end

	atg_rx_fix2f_s2to5 #(.E0(E0)) u_s2to5 (
		.clk(clk), .r_m1(r_m1), .r_sign1(r_sign1), .o_f(o_f)
	);

	wire unused_ok = &{1'b0, rst_n, m_co_unused, i_v_b};
endmodule

module atg_rx_fix2f_s2to5 #(
	parameter [7:0] E0 = 8'd143
) (
	input wire clk,
	input wire [23:0] r_m1,
	input wire r_sign1,
	output reg [31:0] o_f
);

	/* Stage 2: 24-bit Leading-Zero Count in four 6-bit chunks (3 LUT6 levels, 0 CARRY4s) */
	function [2:0] lzc6;
		input [5:0] x;
		begin
			lzc6 = x[5] ? 3'd0 : x[4] ? 3'd1 : x[3] ? 3'd2 :
				x[2] ? 3'd3 : x[1] ? 3'd4 : 3'd5;
		end
	endfunction

	(* keep = "true" *) wire v3 = |r_m1[23:18];
	(* keep = "true" *) wire v2 = |r_m1[17:12];
	(* keep = "true" *) wire v1 = |r_m1[11:6];
	(* keep = "true" *) wire v0 = |r_m1[5:0];
	(* keep = "true" *) wire [2:0] p3 = lzc6(r_m1[23:18]);
	(* keep = "true" *) wire [2:0] p2 = lzc6(r_m1[17:12]);
	(* keep = "true" *) wire [2:0] p1 = lzc6(r_m1[11:6]);
	(* keep = "true" *) wire [2:0] p0 = lzc6(r_m1[5:0]);

	wire [4:0] lz_c3 = {2'b00, p3};
	wire [4:0] lz_c2 = (p2 == 3'd0) ? 5'd6  : (p2 == 3'd1) ? 5'd7  : (p2 == 3'd2) ? 5'd8  : (p2 == 3'd3) ? 5'd9  : (p2 == 3'd4) ? 5'd10 : 5'd11;
	wire [4:0] lz_c1 = (p1 == 3'd0) ? 5'd12 : (p1 == 3'd1) ? 5'd13 : (p1 == 3'd2) ? 5'd14 : (p1 == 3'd3) ? 5'd15 : (p1 == 3'd4) ? 5'd16 : 5'd17;
	wire [4:0] lz_c0 = (p0 == 3'd0) ? 5'd18 : (p0 == 3'd1) ? 5'd19 : (p0 == 3'd2) ? 5'd20 : (p0 == 3'd3) ? 5'd21 : (p0 == 3'd4) ? 5'd22 : 5'd23;
	wire [4:0] lz_w  = v3 ? lz_c3 : (v2 ? lz_c2 : (v1 ? lz_c1 : (v0 ? lz_c0 : 5'd0)));

	(* extract_reset = "no" *) reg [23:0] r_m2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true", extract_reset = "no" *)
`endif
	reg [4:0] r_lz2_e;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [1:0] r_lz2_hi_a, r_lz2_hi_b, r_lz2_hi_c;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* dont_touch = "true", extract_reset = "no" *)
`endif
	reg [2:0] r_lz2_lo;
	(* extract_reset = "no" *) reg r_sign2, r_zero2;

	always @(posedge clk) begin
		r_m2       <= r_m1;
		r_lz2_e    <= lz_w;
		r_lz2_hi_a <= lz_w[4:3];
		r_lz2_hi_b <= lz_w[4:3];
		r_lz2_hi_c <= lz_w[4:3];
		r_lz2_lo   <= lz_w[2:0];
		r_sign2    <= r_sign1;
		r_zero2    <= !(v3 || v2 || v1 || v0);
	end

	/* Stage 3: Exponent E0 - r_lz2_e (am_sub W=8) & Coarse left shift by {r_lz2_hi, 3'b000} (1 LUT6) */
	wire [7:0] e_w;
	wire e_bo_unused;
	am_sub #(.W(8)) u_e (.a(E0), .b({3'd0, r_lz2_e}), .bi(1'b0), .d(e_w), .bo(e_bo_unused));

	wire [23:0] c3_lo = (r_lz2_hi_a == 2'd0) ? r_m2 :
		((r_lz2_hi_a == 2'd1) ? {r_m2[15:0], 8'd0} :
		((r_lz2_hi_a == 2'd2) ? {r_m2[7:0], 16'd0} : 24'd0));
	wire [23:0] c3_mid = (r_lz2_hi_b == 2'd0) ? r_m2 :
		((r_lz2_hi_b == 2'd1) ? {r_m2[15:0], 8'd0} :
		((r_lz2_hi_b == 2'd2) ? {r_m2[7:0], 16'd0} : 24'd0));
	wire [23:0] c3_hi = (r_lz2_hi_c == 2'd0) ? r_m2 :
		((r_lz2_hi_c == 2'd1) ? {r_m2[15:0], 8'd0} :
		((r_lz2_hi_c == 2'd2) ? {r_m2[7:0], 16'd0} : 24'd0));

	/* Bit 23 (the leading one after the coarse shift) is not stored: stage 4 reads up to bit 22. */
	(* extract_reset = "no" *) reg [22:0] r_c3;
	(* extract_reset = "no" *) reg [7:0] r_e3;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [2:0] r_lz3_lo [0:7];
	(* extract_reset = "no" *) reg r_sign3, r_zero3;

	integer il3;
	always @(posedge clk) begin
		r_c3[7:0]   <= c3_lo[7:0];
		r_c3[15:8]  <= c3_mid[15:8];
		r_c3[22:16] <= c3_hi[22:16];
		r_e3        <= e_w;
		for (il3 = 0; il3 < 8; il3 = il3 + 1)
			r_lz3_lo[il3] <= r_lz2_lo;
		r_sign3     <= r_sign2;
		r_zero3     <= r_zero2;
	end

	/* Stage 4: Fine left shift by r_lz3_lo (0..7) - 2 LUT6 levels, fanout <= 12 */
	wire [29:0] c3_pad = {r_c3, 7'd0};
	wire [22:0] mn4_w;
	genvar gb;
	generate
	for (gb = 0; gb < 23; gb = gb + 1) begin : g_mn
		localparam integer SGRP = gb / 3;
		wire [2:0] lsel = r_lz3_lo[SGRP];
		(* keep = "true" *) wire m0 = lsel[1] ?
			(lsel[0] ? c3_pad[gb + 7 - 3] : c3_pad[gb + 7 - 2]) :
			(lsel[0] ? c3_pad[gb + 7 - 1] : c3_pad[gb + 7 - 0]);
		(* keep = "true" *) wire m1 = lsel[1] ?
			(lsel[0] ? c3_pad[gb + 7 - 7] : c3_pad[gb + 7 - 6]) :
			(lsel[0] ? c3_pad[gb + 7 - 5] : c3_pad[gb + 7 - 4]);
		assign mn4_w[gb] = lsel[2] ? m1 : m0;
	end
	endgenerate

	(* extract_reset = "no" *) reg [22:0] r_mn4;
	(* extract_reset = "no" *) reg [7:0] r_e4;
	(* extract_reset = "no" *) reg r_sign4;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg r_zero4_0, r_zero4_1, r_zero4_2, r_zero4_3;

	always @(posedge clk) begin
		r_mn4     <= mn4_w;
		r_e4      <= r_e3;
		r_sign4   <= r_sign3;
		r_zero4_0 <= r_zero3;
		r_zero4_1 <= r_zero3;
		r_zero4_2 <= r_zero3;
		r_zero4_3 <= r_zero3;
	end

	/* Stage 5: Output register pack (1 LUT2 level) */
	always @(posedge clk) begin
		o_f[7:0]   <= r_zero4_0 ? 8'd0 : r_mn4[7:0];
		o_f[15:8]  <= r_zero4_1 ? 8'd0 : r_mn4[15:8];
		o_f[23:16] <= r_zero4_2 ? 8'd0 : {r_e4[0], r_mn4[22:16]};
		o_f[31:24] <= r_zero4_3 ? 8'd0 : {r_sign4, r_e4[7:1]};
	end

	wire unused_ok = &{1'b0, c3_lo[23:8], c3_mid[23:16], c3_mid[7:0], c3_hi[15:0], c3_hi[23]};
endmodule

`default_nettype wire
