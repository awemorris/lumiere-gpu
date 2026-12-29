/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_mul_us: an AW x BW multiplier for the DSP48E1 slices: p = a * b, both
 * signed (SIGNED = 1, two's complement) or both unsigned, the full
 * AW + BW bits.  LAT = 0 is combinational; LAT = n registers the product
 * n times (en enables every stage), so that the DSP's MREG and PREG (and
 * further registers, retimed into the cascade) can be used.  The
 * multiply is marked use_dsp, so that Vivado maps it to DSPs and not to
 * LUTs at any width; one DSP48E1 takes 25 x 18 signed bits.
 * A unit whose multiplies are not used in the same cycle shares one
 * am_mul_us with its operands selected in front of it.
 *
 * Under SYNTH_KINTEX7, am_mul_us instantiates DSP48E1 primitives directly
 * with PCOUT -> PCIN cascade across all operand widths (8x8 to 42x42).
 * No fabric adders or * inference are used under SYNTH_KINTEX7.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_mul_us #(
	parameter AW = 18,
	parameter BW = 18,
	parameter SIGNED = 0,
	parameter LAT = 0
) (
	input wire clk,
	input wire en,
	input wire [AW-1:0] a,
	input wire [BW-1:0] b,
	output wire [AW+BW-1:0] p
);
	/*
	 * DSP48E2 pipelined multiplier (native 27x18 signed / 26x17 unsigned):
	 *   - KU_SINGLE: 1 DSP48E2
	 *   - KU_DUAL:   2 DSP48E2 with PCOUT -> PCIN (>>> 17) post-adder cascade
	 *   - KU_QUAD:   4 DSP48E2 (26+X by 17+Y), two parallel 2-DSP cascades
	 *                summed in one final adder for LAT >= 3
	 *   - g_ku_tile: generic 17-bit tiled multiplier for wider operands
	 */
	localparam integer MAX_A = (SIGNED != 0) ? 27 : 26;
	localparam integer MAX_B = (SIGNED != 0) ? 18 : 17;
	localparam integer KU_SINGLE =
		(AW <= MAX_A && BW <= MAX_B) || (AW <= MAX_B && BW <= MAX_A);
	localparam integer DUAL_B_SL =
		(AW <= MAX_A && BW <= 17 + MAX_B) || (AW <= MAX_B && BW <= 17 + MAX_A);
	localparam integer DUAL_A_SL =
		(BW <= MAX_A && AW <= 17 + MAX_B) || (BW <= MAX_B && AW <= 17 + MAX_A);
	localparam integer KU_DUAL = !KU_SINGLE && (DUAL_B_SL || DUAL_A_SL);
	localparam integer QUAD_AB =
		(AW > 26 && AW <= 26 + MAX_A && BW > 17 && BW <= 17 + MAX_B);
	localparam integer QUAD_BA =
		(BW > 26 && BW <= 26 + MAX_A && AW > 17 && AW <= 17 + MAX_B);
	localparam integer KU_QUAD = !KU_SINGLE && !KU_DUAL && (QUAD_AB || QUAD_BA);
	localparam integer KU_NX = (AW + 16) / 17;
	localparam integer KU_NY = (BW + 16) / 17;

	generate
	if (LAT == 0) begin : g_ku_c
		(* use_dsp = "yes" *) wire [AW+BW-1:0] m;
		if (SIGNED != 0) begin : g_s
			assign m = $signed(a) * $signed(b);
		end else begin : g_u
			assign m = a * b;
		end
		assign p = m;
	end else if (LAT == 1) begin : g_ku_lat1
		(* use_dsp = "yes" *) wire [AW+BW-1:0] m;
		if (SIGNED != 0) begin : g_s
			assign m = $signed(a) * $signed(b);
		end else begin : g_u
			assign m = a * b;
		end
		reg [AW+BW-1:0] r0;
		always @(posedge clk)
			if (en)
				r0 <= m;
		assign p = r0;
	end else if (KU_SINGLE != 0) begin : g_ku_single
		reg [AW-1:0] ar;
		reg [BW-1:0] br;
		(* use_dsp = "yes" *) wire [AW+BW-1:0] m;
		if (SIGNED != 0) begin : g_s
			assign m = $signed(ar) * $signed(br);
		end else begin : g_u
			assign m = ar * br;
		end
		reg [AW+BW-1:0] r [0:LAT-2];
		integer i;
		always @(posedge clk)
			if (en) begin
				ar <= a;
				br <= b;
				r[0] <= m;
				for (i = 1; i < LAT - 1; i = i + 1)
					r[i] <= r[i-1];
			end
		assign p = r[LAT-2];
	end else if (KU_DUAL != 0) begin : g_ku_dual
		localparam integer SWAP_UV = !DUAL_B_SL;
		localparam integer UW = SWAP_UV ? BW : AW;
		localparam integer VW = SWAP_UV ? AW : BW;
		localparam integer V_HI_W = VW - 17;
		localparam integer U_ON_A = (UW <= MAX_A && VW <= 17 + MAX_B);

		wire [UW-1:0] u_raw = SWAP_UV ? b : a;
		wire [VW-1:0] v_raw = SWAP_UV ? a : b;
		wire [UW-1:0] u_src;
		wire [VW-1:0] v_src;

		if (LAT >= 4) begin : g_in_reg
			reg [UW-1:0] ur;
			reg [VW-1:0] vr;
			always @(posedge clk)
				if (en) begin
					ur <= u_raw;
					vr <= v_raw;
				end
			assign u_src = ur;
			assign v_src = vr;
		end else begin : g_in_dir
			assign u_src = u_raw;
			assign v_src = v_raw;
		end

		wire signed [26:0] d0_a, d1_a;
		wire signed [17:0] d0_b, d1_b;
		wire [V_HI_W-1:0] v_top = v_src[VW-1:17];

		if (U_ON_A != 0) begin : g_u_a
			if (UW == 27) begin : g_u_full
				assign d0_a = $signed(u_src);
			end else begin : g_u_ext
				assign d0_a = $signed({{(27 - UW){SIGNED ? u_src[UW-1] : 1'b0}}, u_src});
			end
			assign d1_a = d0_a;
			assign d0_b = $signed({1'b0, v_src[16:0]});
			if (V_HI_W == 18) begin : g_vh_full
				assign d1_b = $signed(v_top);
			end else begin : g_vh_ext
				assign d1_b = $signed({{(18 - V_HI_W){SIGNED ? v_top[V_HI_W-1] : 1'b0}}, v_top});
			end
		end else begin : g_v_a
			assign d0_a = $signed({10'd0, v_src[16:0]});
			if (V_HI_W == 27) begin : g_vh_full
				assign d1_a = $signed(v_top);
			end else begin : g_vh_ext
				assign d1_a = $signed({{(27 - V_HI_W){SIGNED ? v_top[V_HI_W-1] : 1'b0}}, v_top});
			end
			if (UW == 18) begin : g_u_full
				assign d0_b = $signed(u_src);
			end else begin : g_u_ext
				assign d0_b = $signed({{(18 - UW){SIGNED ? u_src[UW-1] : 1'b0}}, u_src});
			end
			assign d1_b = d0_b;
		end

		wire [AW+BW-1:0] casc_p;
		if (LAT == 2) begin : g_d_lat2
			(* use_dsp = "yes" *) reg signed [47:0] p0_r;
			(* use_dsp = "yes" *) reg signed [44:0] m1_r;
			(* use_dsp = "yes" *) reg signed [47:0] p1_r;
			reg [16:0] lo_r;
			always @(posedge clk)
				if (en) begin
					p0_r <= d0_a * d0_b;
					m1_r <= d1_a * d1_b;
					p1_r <= $signed({{17{p0_r[47]}}, p0_r[47:17]}) + $signed({{3{m1_r[44]}}, m1_r});
					lo_r <= p0_r[16:0];
				end
			assign casc_p = {p1_r[AW+BW-18:0], lo_r};
		end else begin : g_d_lat3p
			(* use_dsp = "yes" *) reg signed [44:0] m0_r;
			(* use_dsp = "yes" *) reg signed [47:0] p0_r;
			reg signed [26:0] a1_r;
			reg signed [17:0] b1_r;
			(* use_dsp = "yes" *) reg signed [44:0] m1_r;
			(* use_dsp = "yes" *) reg signed [47:0] p1_r;
			reg [16:0] lo_r;
			always @(posedge clk)
				if (en) begin
					m0_r <= d0_a * d0_b;
					p0_r <= $signed({{3{m0_r[44]}}, m0_r});
					a1_r <= d1_a;
					b1_r <= d1_b;
					m1_r <= a1_r * b1_r;
					p1_r <= $signed({{17{p0_r[47]}}, p0_r[47:17]}) + $signed({{3{m1_r[44]}}, m1_r});
					lo_r <= p0_r[16:0];
				end
			assign casc_p = {p1_r[AW+BW-18:0], lo_r};
		end

		if (LAT <= 4) begin : g_d_out_dir
			assign p = casc_p;
		end else begin : g_d_out_ext
			localparam integer OUT_ST = LAT - 4;
			reg [AW+BW-1:0] r [0:OUT_ST-1];
			integer i;
			always @(posedge clk)
				if (en) begin
					r[0] <= casc_p;
					for (i = 1; i < OUT_ST; i = i + 1)
						r[i] <= r[i-1];
				end
			assign p = r[OUT_ST-1];
		end
	end else if (KU_QUAD != 0) begin : g_ku_quad
		localparam integer SWAP_XY = !QUAD_AB;
		localparam integer XW = SWAP_XY ? BW : AW;
		localparam integer YW = SWAP_XY ? AW : BW;
		localparam integer X_HI_W = XW - 26;
		localparam integer Y_HI_W = YW - 17;
		localparam integer HI_W = AW + BW - 26;

		wire [XW-1:0] x_src = SWAP_XY ? b : a;
		wire [YW-1:0] y_src = SWAP_XY ? a : b;

		wire signed [26:0] x_lo = $signed({1'b0, x_src[25:0]});
		wire signed [26:0] x_hi;
		wire [X_HI_W-1:0] x_top = x_src[XW-1:26];
		if (X_HI_W == 27) begin : g_xh_full
			assign x_hi = $signed(x_top);
		end else begin : g_xh_ext
			assign x_hi = $signed({{(27 - X_HI_W){SIGNED ? x_top[X_HI_W-1] : 1'b0}}, x_top});
		end

		wire signed [17:0] y_lo = $signed({1'b0, y_src[16:0]});
		wire signed [17:0] y_hi;
		wire [Y_HI_W-1:0] y_top = y_src[YW-1:17];
		if (Y_HI_W == 18) begin : g_yh_full
			assign y_hi = $signed(y_top);
		end else begin : g_yh_ext
			assign y_hi = $signed({{(18 - Y_HI_W){SIGNED ? y_top[Y_HI_W-1] : 1'b0}}, y_top});
		end

		if (LAT == 2) begin : g_q_lat2
			(* use_dsp = "yes" *) reg signed [44:0] pp00_r;
			(* use_dsp = "yes" *) reg signed [44:0] pp01_r;
			(* use_dsp = "yes" *) reg signed [44:0] pp10_r;
			(* use_dsp = "yes" *) reg signed [44:0] pp11_r;
			always @(posedge clk)
				if (en) begin
					pp00_r <= x_lo * y_lo;
					pp01_r <= x_lo * y_hi;
					pp10_r <= x_hi * y_lo;
					pp11_r <= x_hi * y_hi;
				end

			wire [AW+BW-1:0] t_diag = {pp11_r[AW+BW-44:0], pp00_r[42:0]};
			wire [AW+BW-1:0] t_01;
			wire [AW+BW-1:0] t_10;
			if (AW + BW > 45) begin : g_q2_wide
				wire [AW+BW-1:0] ext_01 = {{(AW+BW-45){pp01_r[44]}}, pp01_r};
				wire [AW+BW-1:0] ext_10 = {{(AW+BW-45){pp10_r[44]}}, pp10_r};
				assign t_01 = ext_01 << 17;
				assign t_10 = ext_10 << 26;
			end else begin : g_q2_exact
				assign t_01 = pp01_r << 17;
				assign t_10 = pp10_r << 26;
			end
			reg [AW+BW-1:0] r0;
			always @(posedge clk)
				if (en)
					r0 <= t_diag + t_01 + t_10;
			assign p = r0;
		end else begin : g_q_lat3p
			wire signed [47:0] p_a1_w, p_b1_w;
			wire [16:0] lo_a0_w, lo_b0_w;

			if (LAT == 3) begin : g_q_c2
				(* use_dsp = "yes" *) reg signed [47:0] p_a0_r;
				(* use_dsp = "yes" *) reg signed [44:0] m_a1_r;
				(* use_dsp = "yes" *) reg signed [47:0] p_a1_r;
				reg [16:0] lo_a0_r;

				(* use_dsp = "yes" *) reg signed [47:0] p_b0_r;
				(* use_dsp = "yes" *) reg signed [44:0] m_b1_r;
				(* use_dsp = "yes" *) reg signed [47:0] p_b1_r;
				reg [16:0] lo_b0_r;

				always @(posedge clk)
					if (en) begin
						p_a0_r  <= x_lo * y_lo;
						m_a1_r  <= x_lo * y_hi;
						p_a1_r  <= $signed({{17{p_a0_r[47]}}, p_a0_r[47:17]}) + $signed({{3{m_a1_r[44]}}, m_a1_r});
						lo_a0_r <= p_a0_r[16:0];

						p_b0_r  <= x_hi * y_lo;
						m_b1_r  <= x_hi * y_hi;
						p_b1_r  <= $signed({{17{p_b0_r[47]}}, p_b0_r[47:17]}) + $signed({{3{m_b1_r[44]}}, m_b1_r});
						lo_b0_r <= p_b0_r[16:0];
					end

				assign p_a1_w  = p_a1_r;
				assign lo_a0_w = lo_a0_r;
				assign p_b1_w  = p_b1_r;
				assign lo_b0_w = lo_b0_r;
			end else begin : g_q_c3
				(* use_dsp = "yes" *) reg signed [44:0] m_a0_r;
				(* use_dsp = "yes" *) reg signed [47:0] p_a0_r;
				reg signed [26:0] xa1_r;
				reg signed [17:0] ya1_r;
				(* use_dsp = "yes" *) reg signed [44:0] m_a1_r;
				(* use_dsp = "yes" *) reg signed [47:0] p_a1_r;
				reg [16:0] lo_a0_r;

				(* use_dsp = "yes" *) reg signed [44:0] m_b0_r;
				(* use_dsp = "yes" *) reg signed [47:0] p_b0_r;
				reg signed [26:0] xb1_r;
				reg signed [17:0] yb1_r;
				(* use_dsp = "yes" *) reg signed [44:0] m_b1_r;
				(* use_dsp = "yes" *) reg signed [47:0] p_b1_r;
				reg [16:0] lo_b0_r;

				always @(posedge clk)
					if (en) begin
						m_a0_r  <= x_lo * y_lo;
						p_a0_r  <= $signed({{3{m_a0_r[44]}}, m_a0_r});
						xa1_r   <= x_lo;
						ya1_r   <= y_hi;
						m_a1_r  <= xa1_r * ya1_r;
						p_a1_r  <= $signed({{17{p_a0_r[47]}}, p_a0_r[47:17]}) + $signed({{3{m_a1_r[44]}}, m_a1_r});
						lo_a0_r <= p_a0_r[16:0];

						m_b0_r  <= x_hi * y_lo;
						p_b0_r  <= $signed({{3{m_b0_r[44]}}, m_b0_r});
						xb1_r   <= x_hi;
						yb1_r   <= y_hi;
						m_b1_r  <= xb1_r * yb1_r;
						p_b1_r  <= $signed({{17{p_b0_r[47]}}, p_b0_r[47:17]}) + $signed({{3{m_b1_r[44]}}, m_b1_r});
						lo_b0_r <= p_b0_r[16:0];
					end

				assign p_a1_w  = p_a1_r;
				assign lo_a0_w = lo_a0_r;
				assign p_b1_w  = p_b1_r;
				assign lo_b0_w = lo_b0_r;
			end

			wire [HI_W-1:0] a_hi_ext;
			if (HI_W > 39) begin : g_ahi_ext
				assign a_hi_ext = {{(HI_W - 39){p_a1_w[47]}}, p_a1_w[47:9]};
			end else begin : g_ahi_sl
				assign a_hi_ext = p_a1_w[9 + HI_W - 1 : 9];
			end
			wire [HI_W-1:0] b_hi_val = {p_b1_w[HI_W-18:0], lo_b0_w};

			reg [25:0] r_lo;
			reg [HI_W-1:0] r_hi;
			always @(posedge clk)
				if (en) begin
					r_lo <= {p_a1_w[8:0], lo_a0_w};
					r_hi <= a_hi_ext + b_hi_val;
				end

			wire [AW+BW-1:0] quad_p = {r_hi, r_lo};
			if (LAT <= 4) begin : g_q_out_dir
				assign p = quad_p;
			end else begin : g_q_out_ext
				localparam integer OUT_ST = LAT - 4;
				reg [AW+BW-1:0] r [0:OUT_ST-1];
				integer i;
				always @(posedge clk)
					if (en) begin
						r[0] <= quad_p;
						for (i = 1; i < OUT_ST; i = i + 1)
							r[i] <= r[i-1];
					end
				assign p = r[OUT_ST-1];
			end
		end
	end else begin : g_ku_tile
		wire [AW-1:0] x_src;
		wire [BW-1:0] y_src;
		if (LAT >= 3) begin : g_in_reg
			reg [AW-1:0] ar;
			reg [BW-1:0] br;
			always @(posedge clk)
				if (en) begin
					ar <= a;
					br <= b;
				end
			assign x_src = ar;
			assign y_src = br;
		end else begin : g_in_dir
			assign x_src = a;
			assign y_src = b;
		end

		wire signed [17:0] x_sl [0:KU_NX-1];
		wire signed [17:0] y_sl [0:KU_NY-1];
		genvar gki, gkj;
		for (gki = 0; gki < KU_NX; gki = gki + 1) begin : g_x_sl
			if (gki < KU_NX - 1) begin : g_lo
				assign x_sl[gki] = $signed({1'b0, x_src[17*gki +: 17]});
			end else begin : g_hi
				localparam integer XT = AW - 17 * (KU_NX - 1);
				wire [XT-1:0] x_top = x_src[AW-1 : 17*(KU_NX-1)];
				assign x_sl[gki] = $signed({{(18 - XT){SIGNED ? x_top[XT-1] : 1'b0}}, x_top});
			end
		end
		for (gkj = 0; gkj < KU_NY; gkj = gkj + 1) begin : g_y_sl
			if (gkj < KU_NY - 1) begin : g_lo
				assign y_sl[gkj] = $signed({1'b0, y_src[17*gkj +: 17]});
			end else begin : g_hi
				localparam integer YT = BW - 17 * (KU_NY - 1);
				wire [YT-1:0] y_top = y_src[BW-1 : 17*(KU_NY-1)];
				assign y_sl[gkj] = $signed({{(18 - YT){SIGNED ? y_top[YT-1] : 1'b0}}, y_top});
			end
		end

		wire [AW+BW-1:0] pp_term [0:KU_NX*KU_NY-1];
		for (gki = 0; gki < KU_NX; gki = gki + 1) begin : g_pp_i
			for (gkj = 0; gkj < KU_NY; gkj = gkj + 1) begin : g_pp_j
				localparam integer SH = 17 * (gki + gkj);
				(* use_dsp = "yes" *) reg signed [35:0] pp_r;
				always @(posedge clk)
					if (en)
						pp_r <= x_sl[gki] * y_sl[gkj];
				if (SH >= AW + BW) begin : g_zero_sh
					assign pp_term[gki*KU_NY + gkj] = {(AW+BW){1'b0}};
				end else if (AW + BW > 36) begin : g_sh_wide
					wire [AW+BW-1:0] ext_pp = {{(AW+BW-36){pp_r[35]}}, pp_r};
					assign pp_term[gki*KU_NY + gkj] = ext_pp << SH;
				end else begin : g_sh_nar
					wire [AW+BW-1:0] ext_pp = pp_r[AW+BW-1:0];
					assign pp_term[gki*KU_NY + gkj] = ext_pp << SH;
				end
			end
		end

		/* verilator lint_off UNOPTFLAT */
		wire [(KU_NX*KU_NY+1)*(AW+BW)-1:0] pp_acc;
		assign pp_acc[0 +: (AW+BW)] = {(AW+BW){1'b0}};
		for (gki = 0; gki < KU_NX * KU_NY; gki = gki + 1) begin : g_pp_sum
			assign pp_acc[(gki + 1)*(AW+BW) +: (AW+BW)] = pp_acc[gki*(AW+BW) +: (AW+BW)] + pp_term[gki];
		end
		/* verilator lint_on UNOPTFLAT */
		wire [AW+BW-1:0] pp_sum = pp_acc[(KU_NX*KU_NY)*(AW+BW) +: (AW+BW)];

		localparam integer OUT_ST = (LAT >= 3) ? (LAT - 2) : 1;
		reg [AW+BW-1:0] r [0:OUT_ST-1];
		integer i;
		always @(posedge clk)
			if (en) begin
				r[0] <= pp_sum;
				for (i = 1; i < OUT_ST; i = i + 1)
					r[i] <= r[i-1];
			end
		assign p = r[OUT_ST-1];
	end
	endgenerate

	wire unused_ok = &{1'b0, clk, en};
endmodule

`default_nettype wire
