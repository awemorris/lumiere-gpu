/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fp_mul: fp32 multiplier with configurable latency (LAT = 0 or 4).
 * RNE, denormals flushed, canonical NaN 0x7FC00000.
 * See spec/library/fp/am_fp_mul.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fp_mul #(
	parameter LAT = 4
) (
	input wire clk,
	input wire rst_n,
	input wire i_valid,
	input wire [31:0] i_a,
	input wire [31:0] i_b,
	output wire o_valid,
	output wire [31:0] o_r
);
	/* Stage 1: unpack and the special cases. */
	wire [7:0] ea = i_a[30:23];
	wire [7:0] eb = i_b[30:23];
	wire za = ea == 8'd0;
	wire zb = eb == 8'd0;
	wire nan_a = ea == 8'hFF && i_a[22:0] != 23'd0;
	wire nan_b = eb == 8'hFF && i_b[22:0] != 23'd0;
	wire inf_a = ea == 8'hFF && i_a[22:0] == 23'd0;
	wire inf_b = eb == 8'hFF && i_b[22:0] == 23'd0;
	wire s = i_a[31] ^ i_b[31];
	/* the exponent ea + eb - 127 */
	wire [9:0] eab, e_n;
	wire eab_co_unused, en_bo_unused;
	am_add #(.W(10)) u_eab (.a({2'b00, ea}), .b({2'b00, eb}), .ci(1'b0), .s(eab), .co(eab_co_unused));
	am_sub #(.W(10)) u_e_n (.a(eab), .b(10'd127), .bi(1'b0), .d(e_n), .bo(en_bo_unused));

	wire v1_w = rst_n && i_valid;
	wire s1_w = s;
	wire sp1_w = nan_a || nan_b || ((inf_a || inf_b) && (za || zb)) || inf_a || inf_b || za || zb;
	wire [31:0] spv1_w = (nan_a || nan_b || ((inf_a || inf_b) && (za || zb))) ? 32'h7FC00000 :
		(inf_a || inf_b) ? {s, 8'hFF, 23'd0} : {s, 31'd0};
	wire [9:0] e1_w = e_n;
	wire [23:0] ma1_w = {1'b1, i_a[22:0]};
	wire [23:0] mb1_w = {1'b1, i_b[22:0]};

	wire v1, sp1, s1;
	wire [31:0] spv1;
	wire [9:0] e1;
	wire [23:0] ma1, mb1;

	wire v2, sp2, s2;
	wire [31:0] spv2;
	wire [9:0] e2;
	wire [47:0] p2;

	/* stage 3 exponent: + 1 for a product in [2, 4) */
	wire [9:0] e2n;
	wire e2n_co_unused;
	am_add #(.W(10)) u_e2n (.a(e2), .b(10'd0), .ci(p2[47]), .s(e2n), .co(e2n_co_unused));

	/* Stage 3: normalise (the product is in [1, 4)). */
	wire [23:0] m3_w = p2[47] ? p2[47:24] : p2[46:23];
	wire g3_w = p2[47] ? p2[23] : p2[22];
	wire st3_w = p2[47] ? (p2[22:0] != 23'd0) : (p2[21:0] != 22'd0);
	wire [9:0] e3_w = e2n;

	wire v3, sp3, s3, g3, st3;
	wire [31:0] spv3;
	wire [9:0] e3;
	wire [23:0] m3;

	/* Stage 4: round to nearest even, pack. */
	wire [24:0] m0;
	wire [9:0] e;
	wire m0_co_unused, e_co_unused;
	am_add #(.W(25)) u_m0 (.a({1'b0, m3}), .b(25'd0), .ci(g3 && (st3 || m3[0])), .s(m0),
		.co(m0_co_unused));
	wire [24:0] m = m0[24] ? {1'b0, m0[24:1]} : m0;
	am_add #(.W(10)) u_e (.a(e3), .b(10'd0), .ci(m0[24]), .s(e), .co(e_co_unused));
	wire unused_m = &{1'b0, m[24:23], eab_co_unused, en_bo_unused, e2n_co_unused, m0_co_unused, e_co_unused};

	wire o_valid_comb = rst_n && v3;
	wire [31:0] o_r_comb = sp3 ? spv3 :
		(!e[9] && e >= 10'd255) ? {s3, 8'hFF, 23'd0} :
		(e[9] || e == 10'd0) ? {s3, 31'd0} :
		{s3, e[7:0], m[22:0]};

	generate
		if (LAT == 0) begin : g_lat0
			wire [47:0] p0;
			am_mul #(.AW(24), .BW(24), .LAT(0)) u_p0 (.clk(clk), .en(1'b1), .a(ma1_w), .b(mb1_w), .p(p0));

			assign v1 = i_valid;
			assign sp1 = sp1_w;
			assign spv1 = spv1_w;
			assign s1 = s1_w;
			assign e1 = e1_w;
			assign ma1 = ma1_w;
			assign mb1 = mb1_w;

			assign v2 = v1;
			assign sp2 = sp1;
			assign spv2 = spv1;
			assign s2 = s1;
			assign e2 = e1;
			assign p2 = p0;

			assign v3 = v2;
			assign sp3 = sp2;
			assign spv3 = spv2;
			assign s3 = s2;
			assign g3 = g3_w;
			assign st3 = st3_w;
			assign e3 = e3_w;
			assign m3 = m3_w;

			assign o_valid = o_valid_comb;
			assign o_r = o_r_comb;

			wire unused_clk = &{1'b0, clk, v1_w};
		end else begin : g_lat4
`ifdef SYNTH_ASIC
			/* ASIC 13-FO4 LAT=4: 3-stage CSA/CPA am_mul(LAT=3) in parallel with speculative e+0/1/2 + 0-adder Stage 4 */
			reg r_v1, r_sp1, r_s1;
			reg [31:0] r_spv1;
			reg [9:0] r_e1;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v1 <= 1'b0;
				else
					r_v1 <= i_valid;
			end

			always @(posedge clk) begin
				r_sp1  <= sp1_w;
				r_spv1 <= spv1_w;
				r_s1   <= s1_w;
				r_e1   <= e1_w;
			end

			wire [47:0] p_mul;
			am_mul #(.AW(24), .BW(24), .LAT(3)) u_p3 (.clk(clk), .en(1'b1), .a(ma1_w), .b(mb1_w), .p(p_mul));

			wire [9:0] e2_p1_w, e2_p2_w;
			wire [1:0] e2_co_unused;
			am_add #(.W(10)) u_e2_p1 (.a(r_e1), .b(10'd1), .ci(1'b0), .s(e2_p1_w), .co(e2_co_unused[0]));
			am_add #(.W(10)) u_e2_p2 (.a(r_e1), .b(10'd2), .ci(1'b0), .s(e2_p2_w), .co(e2_co_unused[1]));

			reg r_v2, r_sp2, r_s2;
			reg [31:0] r_spv2;
			reg [9:0] r_e2_0, r_e2_1, r_e2_2;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v2 <= 1'b0;
				else
					r_v2 <= r_v1;
			end

			always @(posedge clk) begin
				r_sp2  <= r_sp1;
				r_spv2 <= r_spv1;
				r_s2   <= r_s1;
				r_e2_0 <= r_e1;
				r_e2_1 <= e2_p1_w;
				r_e2_2 <= e2_p2_w;
			end

			wire ge255_0_w = !r_e2_0[9] && (r_e2_0[8] || (&r_e2_0[7:0]));
			wire ge255_1_w = !r_e2_1[9] && (r_e2_1[8] || (&r_e2_1[7:0]));
			wire ge255_2_w = !r_e2_2[9] && (r_e2_2[8] || (&r_e2_2[7:0]));
			wire le0_0_w   =  r_e2_0[9] || !(|r_e2_0[8:0]);
			wire le0_1_w   =  r_e2_1[9] || !(|r_e2_1[8:0]);
			wire le0_2_w   =  r_e2_2[9] || !(|r_e2_2[8:0]);
			wire nrm0_w    = !r_sp2 && !ge255_0_w && !le0_0_w;
			wire nrm1_w    = !r_sp2 && !ge255_1_w && !le0_1_w;
			wire nrm2_w    = !r_sp2 && !ge255_2_w && !le0_2_w;

			reg r_v3;
			(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] r_sp3_v, r_sp3_c;
			(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_s3_v;
			(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] r_nrm3_0, r_nrm3_1, r_nrm3_2;
			reg [31:0] r_spv3;
			reg [7:0] r_e3_0, r_e3_1, r_e3_2;
			reg r_ge255_0, r_ge255_1, r_ge255_2;
			reg r_le0_0,   r_le0_1,   r_le0_2;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v3 <= 1'b0;
				else
					r_v3 <= r_v2;
			end

			always @(posedge clk) begin
				r_sp3_v   <= {6{r_sp2}};
				r_sp3_c   <= {6{r_sp2}};
				r_nrm3_0  <= {3{nrm0_w}};
				r_nrm3_1  <= {3{nrm1_w}};
				r_nrm3_2  <= {3{nrm2_w}};
				r_spv3    <= r_spv2;
				r_s3_v    <= {4{r_s2}};
				r_e3_0    <= r_e2_0[7:0];
				r_e3_1    <= r_e2_1[7:0];
				r_e3_2    <= r_e2_2[7:0];
				r_ge255_0 <= ge255_0_w;
				r_ge255_1 <= ge255_1_w;
				r_ge255_2 <= ge255_2_w;
				r_le0_0   <= le0_0_w;
				r_le0_1   <= le0_1_w;
				r_le0_2   <= le0_2_w;
			end

			/* Stage 4: parallel prefix RNE increment for both p47=0 and p47=1 (<= 11 cmos3) */
			wire st_lo4 = |p_mul[21:0];
			wire up4_0  = p_mul[22] && (st_lo4 || p_mul[23]);
			wire up4_1  = p_mul[23] && (p_mul[22] || st_lo4 || p_mul[24]);

			wire [22:0] mp0 = p_mul[45:23];
			wire [22:0] mp1 = p_mul[46:24];
			wire [5:0]  g4_0, g4_1;
			wire [6:0]  p4_0, p4_1;
			wire [22:0] msk4_0, msk4_1;
			assign p4_0[0] = 1'b1;
			assign p4_1[0] = 1'b1;
			genvar gi_m4;
			for (gi_m4 = 0; gi_m4 < 5; gi_m4 = gi_m4 + 1) begin : g_m4_inc
				assign g4_0[gi_m4] = &mp0[gi_m4*4 +: 4];
				assign p4_0[gi_m4 + 1] = &g4_0[gi_m4:0];
				assign msk4_0[gi_m4*4 + 0] = p4_0[gi_m4];
				assign msk4_0[gi_m4*4 + 1] = p4_0[gi_m4] & mp0[gi_m4*4 + 0];
				assign msk4_0[gi_m4*4 + 2] = p4_0[gi_m4] & (&mp0[gi_m4*4 + 1 : gi_m4*4 + 0]);
				assign msk4_0[gi_m4*4 + 3] = p4_0[gi_m4] & (&mp0[gi_m4*4 + 2 : gi_m4*4 + 0]);

				assign g4_1[gi_m4] = &mp1[gi_m4*4 +: 4];
				assign p4_1[gi_m4 + 1] = &g4_1[gi_m4:0];
				assign msk4_1[gi_m4*4 + 0] = p4_1[gi_m4];
				assign msk4_1[gi_m4*4 + 1] = p4_1[gi_m4] & mp1[gi_m4*4 + 0];
				assign msk4_1[gi_m4*4 + 2] = p4_1[gi_m4] & (&mp1[gi_m4*4 + 1 : gi_m4*4 + 0]);
				assign msk4_1[gi_m4*4 + 3] = p4_1[gi_m4] & (&mp1[gi_m4*4 + 2 : gi_m4*4 + 0]);
			end
			assign g4_0[5] = &mp0[22:20];
			assign p4_0[6] = &g4_0[5:0];
			assign msk4_0[20] = p4_0[5];
			assign msk4_0[21] = p4_0[5] & mp0[20];
			assign msk4_0[22] = p4_0[5] & (&mp0[21:20]);

			assign g4_1[5] = &mp1[22:20];
			assign p4_1[6] = &g4_1[5:0];
			assign msk4_1[20] = p4_1[5];
			assign msk4_1[21] = p4_1[5] & mp1[20];
			assign msk4_1[22] = p4_1[5] & (&mp1[21:20]);

			/* ovf4_eff = p_mul[47] ? (&p_mul[46:23]) : (&p_mul[45:22]) (~5 cmos3) */
			wire ovf4_eff = (&p_mul[45:23]) && (p_mul[47] ? p_mul[46] : p_mul[22]);

			wire [7:0] b3_0 = r_sp3_v[3] ? r_spv3[31:24] :
				{r_s3_v[3], (r_ge255_0 ? 7'h7F : !r_le0_0 ? r_e3_0[7:1] : 7'd0)};
			wire [7:0] b3_1 = r_sp3_v[4] ? r_spv3[31:24] :
				{r_s3_v[1], (r_ge255_1 ? 7'h7F : !r_le0_1 ? r_e3_1[7:1] : 7'd0)};
			wire [7:0] b3_2 = r_sp3_v[5] ? r_spv3[31:24] :
				{r_s3_v[0], (r_ge255_2 ? 7'h7F : !r_le0_2 ? r_e3_2[7:1] : 7'd0)};
			wire e0_0 = r_sp3_v[2] ? r_spv3[23] : (r_ge255_0 ? 1'b1 : !r_le0_0 ? r_e3_0[0] : 1'b0);
			wire e0_1 = r_sp3_v[1] ? r_spv3[23] : (r_ge255_1 ? 1'b1 : !r_le0_1 ? r_e3_1[0] : 1'b0);
			wire e0_2 = r_sp3_v[0] ? r_spv3[23] : (r_ge255_2 ? 1'b1 : !r_le0_2 ? r_e3_2[0] : 1'b0);

			wire [7:0] b3_ov0 = p_mul[47] ? b3_1 : b3_0;
			wire [7:0] b3_ov1 = p_mul[47] ? b3_2 : b3_1;
			wire       e0_ov0 = p_mul[47] ? e0_1 : e0_0;
			wire       e0_ov1 = p_mul[47] ? e0_2 : e0_1;

			wire [2:0] nrm_ov0 = p_mul[47] ? r_nrm3_1 : r_nrm3_0;
			wire [2:0] nrm_ov1 = p_mul[47] ? r_nrm3_2 : r_nrm3_1;
			wire [2:0] nrm_b   = ovf4_eff ? nrm_ov1 : nrm_ov0;

			wire [22:0] m_inc0_4 = mp0 ^ msk4_0;
			wire [22:0] m_inc1_4 = mp1 ^ msk4_1;
			wire [2:0]  up0_c = {3{up4_0}} & ~r_sp3_c[2:0];
			wire [2:0]  up1_c = {3{up4_1}} & ~r_sp3_c[2:0];
			wire [22:0] m_rnd0_4 = {
				up0_c[2] ? m_inc0_4[22:16] : mp0[22:16],
				up0_c[1] ? m_inc0_4[15:8]  : mp0[15:8],
				up0_c[0] ? m_inc0_4[7:0]   : mp0[7:0]
			};
			wire [22:0] m_rnd1_4 = {
				up1_c[2] ? m_inc1_4[22:16] : mp1[22:16],
				up1_c[1] ? m_inc1_4[15:8]  : mp1[15:8],
				up1_c[0] ? m_inc1_4[7:0]   : mp1[7:0]
			};
			wire [22:0] m_4   = p_mul[47] ? m_rnd1_4 : m_rnd0_4;
			wire unused_sp_m  = r_s3_v[2] ^ p4_0[6] ^ p4_1[6];
			wire [31:0] or4_w = {
				(ovf4_eff ? b3_ov1 : b3_ov0),
				(ovf4_eff ? e0_ov1 : e0_ov0),
				(r_sp3_c[3] ? r_spv3[22:16] : nrm_b[2] ? m_4[22:16] : 7'd0),
				(r_sp3_c[4] ? r_spv3[15:8]  : nrm_b[1] ? m_4[15:8]  : 8'd0),
				(r_sp3_c[5] ? r_spv3[7:0]   : nrm_b[0] ? m_4[7:0]   : 8'd0)
			};

			reg r_ovalid;
			reg [31:0] r_or;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_ovalid <= 1'b0;
				else
					r_ovalid <= r_v3;
			end

			always @(posedge clk) begin
				r_or <= or4_w;
			end

			assign o_valid = r_ovalid;
			assign o_r     = r_or;

			assign v1 = 1'b0; assign sp1 = 1'b0; assign spv1 = 32'd0; assign s1 = 1'b0; assign e1 = 10'd0;
			assign ma1 = 24'd0; assign mb1 = 24'd0;
			assign v2 = 1'b0; assign sp2 = 1'b0; assign spv2 = 32'd0; assign s2 = 1'b0; assign e2 = 10'd0; assign p2 = 48'd0;
			assign v3 = 1'b0; assign sp3 = 1'b0; assign spv3 = 32'd0; assign s3 = 1'b0; assign g3 = 1'b0; assign st3 = 1'b0;
			assign e3 = 10'd0; assign m3 = 24'd0;
			wire unused_lat4_asic = &{1'b0, e2_co_unused, v1_w, o_valid_comb, o_r_comb, e2n, m3_w, g3_w, st3_w, e3_w, m, e};
`else
			reg r_v1;
			reg r_sp1, r_s1;
			reg [31:0] r_spv1;
			reg [9:0] r_e1;
			reg [23:0] r_ma1, r_mb1;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v1 <= 1'b0;
				else
					r_v1 <= i_valid;
			end

			always @(posedge clk) begin
				r_s1 <= s1_w;
				r_sp1 <= sp1_w;
				r_spv1 <= spv1_w;
				r_e1 <= e1_w;
				r_ma1 <= ma1_w;
				r_mb1 <= mb1_w;
			end

			assign v1 = r_v1;
			assign sp1 = r_sp1;
			assign spv1 = r_spv1;
			assign s1 = r_s1;
			assign e1 = r_e1;
			assign ma1 = r_ma1;
			assign mb1 = r_mb1;

			wire [47:0] p_mul;
			am_mul #(.AW(24), .BW(24), .LAT(1)) u_p1 (.clk(clk), .en(1'b1), .a(ma1), .b(mb1), .p(p_mul));

			reg r_v2;
			reg r_sp2, r_s2;
			reg [31:0] r_spv2;
			reg [9:0] r_e2;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v2 <= 1'b0;
				else
					r_v2 <= v1;
			end

			always @(posedge clk) begin
				r_sp2 <= sp1;
				r_spv2 <= spv1;
				r_s2 <= s1;
				r_e2 <= e1;
			end

			assign v2 = r_v2;
			assign sp2 = r_sp2;
			assign spv2 = r_spv2;
			assign s2 = r_s2;
			assign e2 = r_e2;
			assign p2 = p_mul;

			reg r_v3;
			reg r_sp3, r_s3, r_g3, r_st3;
			reg [31:0] r_spv3;
			reg [9:0] r_e3;
			reg [23:0] r_m3;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_v3 <= 1'b0;
				else
					r_v3 <= v2;
			end

			always @(posedge clk) begin
				r_sp3 <= sp2;
				r_spv3 <= spv2;
				r_s3 <= s2;
				r_m3 <= m3_w;
				r_g3 <= g3_w;
				r_st3 <= st3_w;
				r_e3 <= e3_w;
			end

			assign v3 = r_v3;
			assign sp3 = r_sp3;
			assign spv3 = r_spv3;
			assign s3 = r_s3;
			assign g3 = r_g3;
			assign st3 = r_st3;
			assign e3 = r_e3;
			assign m3 = r_m3;

			reg r_ovalid;
			reg [31:0] r_or;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r_ovalid <= 1'b0;
				else
					r_ovalid <= v3;
			end

			always @(posedge clk) begin
				r_or <= o_r_comb;
			end

			assign o_valid = r_ovalid;
			assign o_r = r_or;

			wire unused_lat4 = &{1'b0, v1_w, o_valid_comb};
`endif
		end
	endgenerate
endmodule

`default_nettype wire
