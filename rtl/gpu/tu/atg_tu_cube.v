/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_cube: the face and the face coordinates of a cube map direction
 * (docs/ghci.md section 8.4; the reference model tumodel cube_proj is the reference,
 * bit for bit).
 *
 * go (one cycle, while !bsy) takes the direction (x, y, z, fp32) and either
 * selects the face (Vulkan: the largest magnitude, z before y before x on
 * ties; zeros, denormals and NaN read as +0, infinities as the largest
 * finite value) or, with fix, uses fface.  The face coordinates are
 * computed by two serial divisions (s and t together, one bit a cycle, 26
 * cycles): with m the major axis's significand and e its exponent, sc' =
 * floor(sc 2^(150 - e)) clamped to [-3 m, 3 m], s = floor(2^23 (sc' + 3 m)
 * / m) - 2^24 (24 fraction bits: [0, 2^24] on the selected face, wider on
 * a forced one); a zero major axis gives s = t = 2^23 (the centre).  The
 * result (face, s, t) is held from the cycle bsy falls until the next go.
 * See spec/gpu/tu/atg_tu_cube.md.
 *
 * States: IDLE →(go)→ DIV (26 cycles) → IDLE.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_tu_cube #(
	parameter ENABLE_3D_CUBE = 1
) (
	input wire clk,
	input wire rst_n,
	input wire go,
	input wire [31:0] x,
	input wire [31:0] y,
	input wire [31:0] z,
	input wire fix,
	input wire [2:0] fface,
	output wire bsy,
	output wire [2:0] face,
	output wire signed [26:0] s,
	output wire signed [26:0] t
);

	generate
	if (ENABLE_3D_CUBE) begin : g_cube
	localparam [3:0] IDLE    = 4'd0,
	                 P0A     = 4'd1,
	                 P0B     = 4'd2,
	                 P0      = 4'd3,
	                 P1      = 4'd4,
	                 P2      = 4'd5,
	                 P3      = 4'd6,
	                 P4      = 4'd7,
	                 P5      = 4'd8,
	                 DIV_CMP = 4'd9,
	                 DIV_UPD = 4'd10;

	wire rst_inv = !rst_n;

	(* extract_reset = "no" *) reg [31:0] rx, ry, rz;
	(* extract_reset = "no" *) reg rfix;
	(* extract_reset = "no" *) reg [2:0] rfface;
	(* extract_reset = "no" *) reg [2:0] r_face;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [1:0] rx_z_r, rx_i_r, ry_z_r, ry_i_r, rz_z_r, rz_i_r;
	assign face = r_face;

	wire [31:0] cx_w = {
		rx_z_r[1] ? 16'd0 : rx_i_r[1] ? {rx[31], 15'h7F7F} : rx[31:16],
		rx_z_r[0] ? 16'd0 : rx_i_r[0] ? 16'hFFFF           : rx[15:0]
	};
	wire [31:0] cy_w = {
		ry_z_r[1] ? 16'd0 : ry_i_r[1] ? {ry[31], 15'h7F7F} : ry[31:16],
		ry_z_r[0] ? 16'd0 : ry_i_r[0] ? 16'hFFFF           : ry[15:0]
	};
	wire [31:0] cz_w = {
		rz_z_r[1] ? 16'd0 : rz_i_r[1] ? {rz[31], 15'h7F7F} : rz[31:16],
		rz_z_r[0] ? 16'd0 : rz_i_r[0] ? 16'hFFFF           : rz[15:0]
	};

	(* extract_reset = "no" *) reg [31:0] cx_q, cy_q, cz_q;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [5:0] ce_p0a_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [2:0] ce_p0b_r;
	wire [30:0] cmp_zx_d, cmp_zy_d, cmp_yx_d;
	wire bo_zx, bo_zy, bo_yx;
	am_sub #(.W(31)) u_cmp_zx (.a(cz_q[30:0]), .b(cx_q[30:0]), .bi(1'b0), .d(cmp_zx_d), .bo(bo_zx));
	am_sub #(.W(31)) u_cmp_zy (.a(cz_q[30:0]), .b(cy_q[30:0]), .bi(1'b0), .d(cmp_zy_d), .bo(bo_zy));
	am_sub #(.W(31)) u_cmp_yx (.a(cy_q[30:0]), .b(cx_q[30:0]), .bi(1'b0), .d(cmp_yx_d), .bo(bo_yx));
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [2:0] f_vm_0, f_vm_1, f_vm_2, f_vm_3, f_vs_q0, f_vs_q1, f_vs_q2, f_vs_q3, f_vt_q0, f_vt_q1, f_vt_q2, f_vt_q3, f_face;

	wire az_wins_p0b = !bo_zx && !bo_zy;
	wire ay_wins_p0b = !bo_yx;
	wire [2:0] sel_p0b = az_wins_p0b ? {2'd2, cz_q[31]} : ay_wins_p0b ? {2'd1, cy_q[31]} : {2'd0, cx_q[31]};
	wire [2:0] f_p0b = rfix ? rfface : sel_p0b;
	/* Vulkan's table: major axis, s_c and t_c (with their signs). */
	wire [31:0] vm_w = {
		(f_vm_3[2:1] == 2'd0) ? cx_q[31:24] : (f_vm_3[2:1] == 2'd1) ? cy_q[31:24] : cz_q[31:24],
		(f_vm_2[2:1] == 2'd0) ? cx_q[23:16] : (f_vm_2[2:1] == 2'd1) ? cy_q[23:16] : cz_q[23:16],
		(f_vm_1[2:1] == 2'd0) ? cx_q[15:8]  : (f_vm_1[2:1] == 2'd1) ? cy_q[15:8]  : cz_q[15:8],
		(f_vm_0[2:1] == 2'd0) ? cx_q[7:0]   : (f_vm_0[2:1] == 2'd1) ? cy_q[7:0]   : cz_q[7:0]
	};
	wire [31:0] vs_w = {
		(f_vs_q3[2:1] == 2'd0) ? cz_q[31:24] : cx_q[31:24],
		(f_vs_q2[2:1] == 2'd0) ? cz_q[23:16] : cx_q[23:16],
		(f_vs_q1[2:1] == 2'd0) ? cz_q[15:8]  : cx_q[15:8],
		(f_vs_q0[2:1] == 2'd0) ? cz_q[7:0]   : cx_q[7:0]
	};
	wire [31:0] vt_w = {
		(f_vt_q3[2:1] == 2'd1) ? cz_q[31:24] : cy_q[31:24],
		(f_vt_q2[2:1] == 2'd1) ? cz_q[23:16] : cy_q[23:16],
		(f_vt_q1[2:1] == 2'd1) ? cz_q[15:8]  : cy_q[15:8],
		(f_vt_q0[2:1] == 2'd1) ? cz_q[7:0]   : cy_q[7:0]
	};
	wire ns_w = (f_face == 3'd0 || f_face == 3'd5);
	wire nt_w = (f_face != 3'd2);

	(* extract_reset = "no" *) reg [31:0] vm, vs, vt;
	(* extract_reset = "no" *) reg ns, nt;

	wire [23:0] mm_in = {1'b1, vm[22:0]};
	/* s_c' and t_c' (atg_tu_cube_sc), from 3 m */
	wire [26:0] m3_w, sn_in, tn_in;
	wire [5:0] carry_unused;
	am_add #(.W(27)) u_m3 (.a({3'd0, mm_in}), .b({2'd0, mm_in, 1'b0}), .ci(1'b0), .s(m3_w),
		.co(carry_unused[0]));
	atg_tu_cube_sc u_sn (.clk(clk), .rst_n(rst_n), .v(vs), .neg(ns), .em(vm[30:23]), .m3(m3_w), .o(sn_in));
	atg_tu_cube_sc u_tn (.clk(clk), .rst_n(rst_n), .v(vt), .neg(nt), .em(vm[30:23]), .m3(m3_w), .o(tn_in));

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [3:0] st, st_p5, st_div;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [7:0] st_idle_r;
	(* max_fanout = 16 *) reg [4:0] n;
	(* extract_reset = "no" *) reg [3:0] zero_s_r, zero_t_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [23:0] mm_s_lo, mm_s_hi, mm_t_lo, mm_t_hi;
	(* extract_reset = "no", max_fanout = 16 *) reg [26:0] ns_num, nt_num;	/* sc' + 3 m, tc' + 3 m */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [24:0] rs_lo, rs_hi, rt_lo, rt_hi;
	(* extract_reset = "no" *) reg [25:0] qs, qt;
	/* The numerator's next bit: num[2:0] then 23 zeros (num << 23). */
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg bs_q_lo, bs_q_hi, bt_q_lo, bt_q_hi;
	wire [25:0] ts_lo = {rs_lo, bs_q_lo}, ts_hi = {rs_hi, bs_q_hi};
	wire [25:0] tt_lo = {rt_lo, bt_q_lo}, tt_hi = {rt_hi, bt_q_hi};
	/* Fast 25-bit radix-3 unsigned comparator (<= 8 cmos3) + 13b/12b carry-select subtractor */
	function [0:0] fast_ge25;
		input [24:0] a;
		input [24:0] b;
		reg [8:0] g1, p1;
		reg [2:0] g2, p2;
		reg lt25;
		integer gi;
		reg [2:0] aa, bb, xab;
		begin
			for (gi = 0; gi < 8; gi = gi + 1) begin
				aa = a[gi*3 +: 3];
				bb = b[gi*3 +: 3];
				xab = ~(aa ^ bb);
				p1[gi] = &xab;
				g1[gi] = (!aa[2] && bb[2]) || (xab[2] && !aa[1] && bb[1]) || (xab[2] && xab[1] && !aa[0] && bb[0]);
			end
			p1[8] = !(a[24] ^ b[24]);
			g1[8] = !a[24] && b[24];
			for (gi = 0; gi < 3; gi = gi + 1) begin
				p2[gi] = p1[gi*3 + 2] && p1[gi*3 + 1] && p1[gi*3 + 0];
				g2[gi] = g1[gi*3 + 2] || (p1[gi*3 + 2] && g1[gi*3 + 1]) || (p1[gi*3 + 2] && p1[gi*3 + 1] && g1[gi*3 + 0]);
			end
			lt25 = g2[2] || (p2[2] && g2[1]) || (p2[2] && p2[1] && g2[0]);
			fast_ge25 = !lt25;
		end
	endfunction

	/* the remainders less m, n - 1, the quotients less 2^24 */
	wire [12:0] rs_m_lo_l, rs_m_hi_l, rt_m_lo_l, rt_m_hi_l;
	wire [11:0] rs_m_lo_h0, rs_m_lo_h1, rs_m_hi_h0, rs_m_hi_h1;
	wire [11:0] rt_m_lo_h0, rt_m_lo_h1, rt_m_hi_h0, rt_m_hi_h1;
	wire bo_rs_lo_l, bo_rs_hi_l, bo_rt_lo_l, bo_rt_hi_l;
	wire [7:0] cs_sub_bo_u;
	wire [4:0] n1;
	wire [26:0] s_q, t_q;
	am_sub #(.W(13)) u_rs_m_lo_l  (.a(ts_lo[12:0]),  .b(mm_s_lo[12:0]),       .bi(1'b0), .d(rs_m_lo_l),  .bo(bo_rs_lo_l));
	am_sub #(.W(12)) u_rs_m_lo_h0 (.a(ts_lo[24:13]), .b({1'b0, mm_s_lo[23:13]}), .bi(1'b0), .d(rs_m_lo_h0), .bo(cs_sub_bo_u[0]));
	am_sub #(.W(12)) u_rs_m_lo_h1 (.a(ts_lo[24:13]), .b({1'b0, mm_s_lo[23:13]}), .bi(1'b1), .d(rs_m_lo_h1), .bo(cs_sub_bo_u[1]));
	am_sub #(.W(13)) u_rs_m_hi_l  (.a(ts_hi[12:0]),  .b(mm_s_hi[12:0]),       .bi(1'b0), .d(rs_m_hi_l),  .bo(bo_rs_hi_l));
	am_sub #(.W(12)) u_rs_m_hi_h0 (.a(ts_hi[24:13]), .b({1'b0, mm_s_hi[23:13]}), .bi(1'b0), .d(rs_m_hi_h0), .bo(cs_sub_bo_u[2]));
	am_sub #(.W(12)) u_rs_m_hi_h1 (.a(ts_hi[24:13]), .b({1'b0, mm_s_hi[23:13]}), .bi(1'b1), .d(rs_m_hi_h1), .bo(cs_sub_bo_u[3]));
	am_sub #(.W(13)) u_rt_m_lo_l  (.a(tt_lo[12:0]),  .b(mm_t_lo[12:0]),       .bi(1'b0), .d(rt_m_lo_l),  .bo(bo_rt_lo_l));
	am_sub #(.W(12)) u_rt_m_lo_h0 (.a(tt_lo[24:13]), .b({1'b0, mm_t_lo[23:13]}), .bi(1'b0), .d(rt_m_lo_h0), .bo(cs_sub_bo_u[4]));
	am_sub #(.W(12)) u_rt_m_lo_h1 (.a(tt_lo[24:13]), .b({1'b0, mm_t_lo[23:13]}), .bi(1'b1), .d(rt_m_lo_h1), .bo(cs_sub_bo_u[5]));
	am_sub #(.W(13)) u_rt_m_hi_l  (.a(tt_hi[12:0]),  .b(mm_t_hi[12:0]),       .bi(1'b0), .d(rt_m_hi_l),  .bo(bo_rt_hi_l));
	am_sub #(.W(12)) u_rt_m_hi_h0 (.a(tt_hi[24:13]), .b({1'b0, mm_t_hi[23:13]}), .bi(1'b0), .d(rt_m_hi_h0), .bo(cs_sub_bo_u[6]));
	am_sub #(.W(12)) u_rt_m_hi_h1 (.a(tt_hi[24:13]), .b({1'b0, mm_t_hi[23:13]}), .bi(1'b1), .d(rt_m_hi_h1), .bo(cs_sub_bo_u[7]));

	wire [12:0] rs_m_lo_l_r_d = rs_m_lo_l;
	(* extract_reset = "no" *) reg [12:0] rs_m_lo_l_r, rs_m_hi_l_r, rt_m_lo_l_r, rt_m_hi_l_r;
	(* extract_reset = "no" *) reg [11:0] rs_m_lo_h0_r, rs_m_lo_h1_r, rs_m_hi_h0_r, rs_m_hi_h1_r;
	(* extract_reset = "no" *) reg [11:0] rt_m_lo_h0_r, rt_m_lo_h1_r, rt_m_hi_h0_r, rt_m_hi_h1_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [1:0] bo_rs_lo_r, bo_rs_hi_r, bo_rt_lo_r, bo_rt_hi_r;
	wire [24:0] rs_m_lo = {bo_rs_lo_r[1] ? rs_m_lo_h1_r : rs_m_lo_h0_r, rs_m_lo_l_r};
	wire [24:0] rs_m_hi = {bo_rs_hi_r[1] ? rs_m_hi_h1_r : rs_m_hi_h0_r, rs_m_hi_l_r};
	wire [24:0] rt_m_lo = {bo_rt_lo_r[1] ? rt_m_lo_h1_r : rt_m_lo_h0_r, rt_m_lo_l_r};
	wire [24:0] rt_m_hi = {bo_rt_hi_r[1] ? rt_m_hi_h1_r : rt_m_hi_h0_r, rt_m_hi_l_r};

	wire gs_lo = ts_lo[25] || fast_ge25(ts_lo[24:0], {1'b0, mm_s_lo});
	wire gs_hi = ts_hi[25] || fast_ge25(ts_hi[24:0], {1'b0, mm_s_hi});
	wire gt_lo = tt_lo[25] || fast_ge25(tt_lo[24:0], {1'b0, mm_t_lo});
	wire gt_hi = tt_hi[25] || fast_ge25(tt_hi[24:0], {1'b0, mm_t_hi});
	assign carry_unused[1] = 1'b0;
	assign carry_unused[2] = 1'b0;
	am_sub #(.W(5)) u_n1 (.a(n), .b(5'd0), .bi(1'b1), .d(n1), .bo(carry_unused[3]));
	am_sub #(.W(27)) u_s_q (.a({1'b0, qs}), .b(27'd16777216), .bi(1'b0), .d(s_q), .bo(carry_unused[4]));
	am_sub #(.W(27)) u_t_q (.a({1'b0, qt}), .b(27'd16777216), .bi(1'b0), .d(t_q), .bo(carry_unused[5]));

`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [15:0] ce_p0;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [20:0] ce_p5;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *)
`endif
	reg [20:0] ce_div;
`ifndef SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true", extract_reset = "no" *)
`endif
	reg [5:0] gs_r, gt_r;
	(* extract_reset = "no" *) reg [24:0] ts_lo_r, ts_hi_r, tt_lo_r, tt_hi_r;
	wire vm_zero_w = (vm_w[30:23] == 8'd0);

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			st <= IDLE; st_p5 <= IDLE; st_div <= IDLE;
			st_idle_r <= 8'b11111111;
			ce_p0a_r <= 6'd0;
			ce_p0b_r <= 3'd0;
			ce_p0    <= 16'd0;
			ce_p5    <= 21'd0;
			ce_div   <= 21'd0;
		end else begin
			ce_p0a_r <= {6{st == IDLE && go}};
			ce_p0b_r <= {3{st == P0A}};
			ce_p0[7:0]   <= {8{st_p5  == P0B}};
			ce_p0[15:8]  <= {8{st_div == P0B}};
			ce_p5[10:0]  <= {11{st_p5 == P4}};
			ce_p5[20:11] <= {10{st_div == P4}};
			ce_div[10:0]  <= {11{st_div == DIV_CMP}};
			ce_div[20:11] <= {10{st_p5  == DIV_CMP}};
			st_idle_r <= {8{(st == IDLE && !go) || (st == DIV_UPD && n == 5'd0)}};
			case (st)
			IDLE: if (go) begin st <= P0A; st_p5 <= P0A; st_div <= P0A; end
			P0A: begin st <= P0B; st_p5 <= P0B; st_div <= P0B; end
			P0B: begin st <= P0; st_p5 <= P0; st_div <= P0; end
			P0: begin st <= P1; st_p5 <= P1; st_div <= P1; end
			P1: begin st <= P2; st_p5 <= P2; st_div <= P2; end
			P2: begin st <= P3; st_p5 <= P3; st_div <= P3; end
			P3: begin st <= P4; st_p5 <= P4; st_div <= P4; end
			P4: begin st <= P5; st_p5 <= P5; st_div <= P5; end
			P5: begin st <= DIV_CMP; st_p5 <= DIV_CMP; st_div <= DIV_CMP; end
			DIV_CMP: begin st <= DIV_UPD; st_p5 <= DIV_UPD; st_div <= DIV_UPD; end
			default: begin
				if (n == 5'd0) begin
					st <= IDLE; st_p5 <= IDLE; st_div <= IDLE;
				end else begin
					st <= DIV_CMP; st_p5 <= DIV_CMP; st_div <= DIV_CMP;
				end
			end
			endcase
		end
	end

	wire [1:0] ce_go_rx = {st_idle_r[1] && go, st_idle_r[0] && go};
	wire [1:0] ce_go_ry = {st_idle_r[3] && go, st_idle_r[2] && go};
	wire [1:0] ce_go_rz = {st_idle_r[5] && go, st_idle_r[4] && go};
	wire       ce_go_fg = st_idle_r[6] && go;
	wire       ce_go_z  = st_idle_r[7] && go;
	wire x_inf_w = (x[30:23] == 8'hFF);
	wire y_inf_w = (y[30:23] == 8'hFF);
	wire z_inf_w = (z[30:23] == 8'hFF);
	wire x_zero_w = (x[30:23] == 8'd0) || (x_inf_w && x[22:0] != 23'd0);
	wire y_zero_w = (y[30:23] == 8'd0) || (y_inf_w && y[22:0] != 23'd0);
	wire z_zero_w = (z[30:23] == 8'd0) || (z_inf_w && z[22:0] != 23'd0);
	always @(posedge clk) begin
		if (ce_go_rx[0]) rx[15:0]  <= x[15:0];
		if (ce_go_rx[1]) rx[31:16] <= x[31:16];
		if (ce_go_ry[0]) ry[15:0]  <= y[15:0];
		if (ce_go_ry[1]) ry[31:16] <= y[31:16];
		if (ce_go_rz[0]) rz[15:0]  <= z[15:0];
		if (ce_go_rz[1]) rz[31:16] <= z[31:16];
		if (ce_go_fg) begin
			rfix   <= fix;
			rfface <= fface;
		end
		if (ce_go_z) begin
			rx_z_r <= {2{x_zero_w}}; rx_i_r <= {2{x_inf_w}};
			ry_z_r <= {2{y_zero_w}}; ry_i_r <= {2{y_inf_w}};
			rz_z_r <= {2{z_zero_w}}; rz_i_r <= {2{z_inf_w}};
		end

		if (ce_p0a_r[0]) cx_q[15:0]  <= cx_w[15:0];
		if (ce_p0a_r[1]) cx_q[31:16] <= cx_w[31:16];
		if (ce_p0a_r[2]) cy_q[15:0]  <= cy_w[15:0];
		if (ce_p0a_r[3]) cy_q[31:16] <= cy_w[31:16];
		if (ce_p0a_r[4]) cz_q[15:0]  <= cz_w[15:0];
		if (ce_p0a_r[5]) cz_q[31:16] <= cz_w[31:16];

		if (ce_p0b_r[0]) begin
			f_vm_0  <= f_p0b; f_vm_1  <= f_p0b;
			f_vm_2  <= f_p0b; f_vm_3  <= f_p0b;
		end
		if (ce_p0b_r[1]) begin
			f_vs_q0 <= f_p0b; f_vs_q1 <= f_p0b; f_vs_q2 <= f_p0b; f_vs_q3 <= f_p0b;
		end
		if (ce_p0b_r[2]) begin
			f_vt_q0 <= f_p0b; f_vt_q1 <= f_p0b; f_vt_q2 <= f_p0b; f_vt_q3 <= f_p0b;
			f_face  <= f_p0b;
		end

		if (ce_p0[0]) vm[15:0]    <= vm_w[15:0];
		if (ce_p0[1]) vm[31:16]   <= vm_w[31:16];
		if (ce_p0[2]) vs[15:0]    <= vs_w[15:0];
		if (ce_p0[3]) vs[31:16]   <= vs_w[31:16];
		if (ce_p0[4]) vt[15:0]    <= vt_w[15:0];
		if (ce_p0[5]) vt[31:16]   <= vt_w[31:16];
		if (ce_p0[6])  mm_s_lo[11:0]  <= vm_w[11:0];
		if (ce_p0[7])  mm_s_lo[23:12] <= {1'b1, vm_w[22:12]};
		if (ce_p0[12]) mm_s_hi[11:0]  <= vm_w[11:0];
		if (ce_p0[13]) mm_s_hi[23:12] <= {1'b1, vm_w[22:12]};
		if (ce_p0[10]) mm_t_lo[11:0]  <= vm_w[11:0];
		if (ce_p0[11]) mm_t_lo[23:12] <= {1'b1, vm_w[22:12]};
		if (ce_p0[14]) mm_t_hi[11:0]  <= vm_w[11:0];
		if (ce_p0[15]) mm_t_hi[23:12] <= {1'b1, vm_w[22:12]};
		if (ce_p0[8]) begin
			r_face <= f_face;
			ns   <= ns_w;
			nt   <= nt_w;
		end
		if (ce_p0[9]) begin
			zero_s_r <= {4{vm_zero_w}};
			zero_t_r <= {4{vm_zero_w}};
		end

		if (ce_p5[0]) ns_num[13:0]  <= sn_in[13:0];
		if (ce_p5[1]) ns_num[26:14] <= sn_in[26:14];
		if (ce_p5[2]) nt_num[13:0]  <= tn_in[13:0];
		if (ce_p5[3]) nt_num[26:14] <= tn_in[26:14];

		/* Two-cycle DIV pipeline: DIV_CMP registers cmp + pre-sub halves, DIV_UPD muxes & updates (<= 11 cmos3, FO <= 14) */
		gs_r <= {gs_hi, gs_hi, gs_hi, gs_hi, gs_lo, gs_lo};
		gt_r <= {gt_hi, gt_hi, gt_hi, gt_hi, gt_lo, gt_lo};
		ts_lo_r <= ts_lo[24:0];
		ts_hi_r <= ts_hi[24:0];
		tt_lo_r <= tt_lo[24:0];
		tt_hi_r <= tt_hi[24:0];
		rs_m_lo_l_r  <= rs_m_lo_l;  rs_m_lo_h0_r <= rs_m_lo_h0; rs_m_lo_h1_r <= rs_m_lo_h1; bo_rs_lo_r <= {2{bo_rs_lo_l}};
		rs_m_hi_l_r  <= rs_m_hi_l;  rs_m_hi_h0_r <= rs_m_hi_h0; rs_m_hi_h1_r <= rs_m_hi_h1; bo_rs_hi_r <= {2{bo_rs_hi_l}};
		rt_m_lo_l_r  <= rt_m_lo_l;  rt_m_lo_h0_r <= rt_m_lo_h0; rt_m_lo_h1_r <= rt_m_lo_h1; bo_rt_lo_r <= {2{bo_rt_lo_l}};
		rt_m_hi_l_r  <= rt_m_hi_l;  rt_m_hi_h0_r <= rt_m_hi_h0; rt_m_hi_h1_r <= rt_m_hi_h1; bo_rt_hi_r <= {2{bo_rt_hi_l}};

		if (ce_p5[4])  rs_lo[6:0]   <= sn_in[9:3];          else if (ce_div[5])  rs_lo[6:0]   <= gs_r[0] ? rs_m_lo[6:0]   : ts_lo_r[6:0];
		if (ce_p5[5])  rs_lo[12:7]  <= sn_in[15:10];        else if (ce_div[6])  rs_lo[12:7]  <= gs_r[0] ? rs_m_lo[12:7]  : ts_lo_r[12:7];
		if (ce_p5[6])  rs_lo[18:13] <= sn_in[21:16];        else if (ce_div[7])  rs_lo[18:13] <= gs_r[2] ? rs_m_lo[18:13] : ts_lo_r[18:13];
		if (ce_p5[7])  rs_lo[24:19] <= {1'b0, sn_in[26:22]}; else if (ce_div[8])  rs_lo[24:19] <= gs_r[2] ? rs_m_lo[24:19] : ts_lo_r[24:19];
		if (ce_p5[8])  rs_hi[6:0]   <= sn_in[9:3];          else if (ce_div[9])  rs_hi[6:0]   <= gs_r[1] ? rs_m_hi[6:0]   : ts_hi_r[6:0];
		if (ce_p5[9])  rs_hi[12:7]  <= sn_in[15:10];        else if (ce_div[10]) rs_hi[12:7]  <= gs_r[1] ? rs_m_hi[12:7]  : ts_hi_r[12:7];
		if (ce_p5[10]) rs_hi[18:13] <= sn_in[21:16];        else if (ce_div[11]) rs_hi[18:13] <= gs_r[3] ? rs_m_hi[18:13] : ts_hi_r[18:13];
		if (ce_p5[11]) rs_hi[24:19] <= {1'b0, sn_in[26:22]}; else if (ce_div[12]) rs_hi[24:19] <= gs_r[3] ? rs_m_hi[24:19] : ts_hi_r[24:19];

		if (ce_p5[12]) rt_lo[6:0]   <= tn_in[9:3];          else if (ce_div[13]) rt_lo[6:0]   <= gt_r[0] ? rt_m_lo[6:0]   : tt_lo_r[6:0];
		if (ce_p5[13]) rt_lo[12:7]  <= tn_in[15:10];        else if (ce_div[14]) rt_lo[12:7]  <= gt_r[0] ? rt_m_lo[12:7]  : tt_lo_r[12:7];
		if (ce_p5[14]) rt_lo[18:13] <= tn_in[21:16];        else if (ce_div[15]) rt_lo[18:13] <= gt_r[2] ? rt_m_lo[18:13] : tt_lo_r[18:13];
		if (ce_p5[15]) rt_lo[24:19] <= {1'b0, tn_in[26:22]}; else if (ce_div[16]) rt_lo[24:19] <= gt_r[2] ? rt_m_lo[24:19] : tt_lo_r[24:19];
		if (ce_p5[16]) rt_hi[6:0]   <= tn_in[9:3];          else if (ce_div[17]) rt_hi[6:0]   <= gt_r[1] ? rt_m_hi[6:0]   : tt_hi_r[6:0];
		if (ce_p5[17]) rt_hi[12:7]  <= tn_in[15:10];        else if (ce_div[18]) rt_hi[12:7]  <= gt_r[1] ? rt_m_hi[12:7]  : tt_hi_r[12:7];
		if (ce_p5[18]) rt_hi[18:13] <= tn_in[21:16];        else if (ce_div[19]) rt_hi[18:13] <= gt_r[3] ? rt_m_hi[18:13] : tt_hi_r[18:13];
		if (ce_p5[19]) rt_hi[24:19] <= {1'b0, tn_in[26:22]}; else if (ce_div[20]) rt_hi[24:19] <= gt_r[3] ? rt_m_hi[24:19] : tt_hi_r[24:19];

		if (ce_p5[20]) begin
			bs_q_lo <= sn_in[2]; bs_q_hi <= sn_in[2];
			bt_q_lo <= tn_in[2]; bt_q_hi <= tn_in[2];
			n    <= 5'd25;
		end else if (ce_div[0]) begin
			bs_q_lo <= (n1 == 5'd24) ? ns_num[1] : (n1 == 5'd23) ? ns_num[0] : 1'b0;
			bs_q_hi <= (n1 == 5'd24) ? ns_num[1] : (n1 == 5'd23) ? ns_num[0] : 1'b0;
			bt_q_lo <= (n1 == 5'd24) ? nt_num[1] : (n1 == 5'd23) ? nt_num[0] : 1'b0;
			bt_q_hi <= (n1 == 5'd24) ? nt_num[1] : (n1 == 5'd23) ? nt_num[0] : 1'b0;
			n    <= n1;
		end

		if (ce_div[1]) qs[12:0]  <= {qs[11:0], gs_r[4]};
		if (ce_div[2]) qs[25:13] <= qs[24:12];
		if (ce_div[3]) qt[12:0]  <= {qt[11:0], gt_r[4]};
		if (ce_div[4]) qt[25:13] <= qt[24:12];
	end

	assign bsy = st != IDLE;
	wire [26:0] c_mid = 27'sd8388608;
	wire [26:0] s_out, t_out;
	assign s_out[6:0]   = zero_s_r[0] ? c_mid[6:0]   : s_q[6:0];
	assign s_out[13:7]  = zero_s_r[1] ? c_mid[13:7]  : s_q[13:7];
	assign s_out[20:14] = zero_s_r[2] ? c_mid[20:14] : s_q[20:14];
	assign s_out[26:21] = zero_s_r[3] ? c_mid[26:21] : s_q[26:21];
	assign t_out[6:0]   = zero_t_r[0] ? c_mid[6:0]   : t_q[6:0];
	assign t_out[13:7]  = zero_t_r[1] ? c_mid[13:7]  : t_q[13:7];
	assign t_out[20:14] = zero_t_r[2] ? c_mid[20:14] : t_q[20:14];
	assign t_out[26:21] = zero_t_r[3] ? c_mid[26:21] : t_q[26:21];
	assign s = s_out;
	assign t = t_out;

	wire unused_ok = &{1'b0, vm[31], vm_w[31], carry_unused, cs_sub_bo_u, cmp_zx_d, cmp_zy_d, cmp_yx_d, ns_num[26:2], nt_num[26:2],
	                   f_vm_0[0], f_vm_1[0], f_vm_2[0], f_vm_3[0], f_vs_q0[0], f_vs_q1[0], f_vs_q2[0], f_vs_q3[0],
	                   f_vt_q0[0], f_vt_q1[0], f_vt_q2[0], f_vt_q3[0], bo_rs_lo_r[0], bo_rs_hi_r[0], bo_rt_lo_r[0], bo_rt_hi_r[0], rs_m_lo_l_r_d[0]};

	end else begin : g_stub

	assign bsy = 1'b0;
	assign face = 3'd0;
	assign s = 27'sd0;
	assign t = 27'sd0;

	wire unused_cube_stub = &{1'b0, clk, rst_n, go, x, y, z, fix, fface};

	end
	endgenerate

endmodule

`default_nettype wire
