/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_bary: High-Performance Parallel Plane Evaluator & Barycentric Engine.
 *
 * Evaluates the four linear planes (Z, 1/W, B0/W, B1/W) across all 4 quad lanes
 * in parallel with pipelined arithmetic, eliminating the ~200 cycle serial bottleneck.
 * Features 4 parallel fp-div units and dedicated 4-lane 2-stage fp multiply/add pipelines.
 *
 * Fully compliant with Verilog-2005; zero raw arithmetic operators.
 */

`timescale 1ns / 1ps
`default_nettype none


module atg_rx_bary #(
	parameter ENABLE_MSAA = 1
) (
	input wire clk,
	input wire rst_n,
	input wire i_start,
	input wire i_dz,
	input wire i_ms2,
	input wire [383:0] i_pl,	/* (z, 1/w, b0/w, b1/w) x (A, B, C) */
	input wire [15:0] i_qx,
	input wire [15:0] i_qy,
	input wire [15:0] i_bx0,
	input wire [15:0] i_by0,
	input wire [11:0] i_osel,
	output wire busy,
	output reg o_done,
	output wire [127:0] o_b0,
	output wire [127:0] o_b1,
	output wire [127:0] o_b2,
	output wire [127:0] o_z,
	output wire [127:0] o_ds,
	input wire i_ext_fa_v,
	input wire [31:0] i_ext_fa_a,
	input wire [31:0] i_ext_fa_b,
	output wire o_ext_fa_v,
	output wire [31:0] o_ext_fa_r
);
	localparam [2:0] S_IDLE = 3'd0, S_PREP1 = 3'd1, S_PREP2 = 3'd2,
		S_PL = 3'd3, S_DIV = 3'd4, S_BC = 3'd5, S_DZ = 3'd6, S_PREP0 = 3'd7;
	localparam [31:0] ONE = 32'h3F800000;

	wire rst_sync = !rst_n;
	reg [2:0] st;
	reg [5:0] c;
	wire [5:0] c1;
	wire c1_co_unused;
	am_add #(.W(6)) u_c1 (.a(c), .b(6'd0), .ci(1'b1), .s(c1), .co(c1_co_unused));

	/* Registered inputs to isolate RX/Frag logic from Bary arithmetic */
	(* extract_reset = "no" *) reg [383:0] r_pl;

	/* Stage 2 lane coordinates in fp32 */
	wire [31:0] r_fi_w [0:3];
	wire [31:0] r_fj_w [0:3];
	wire [23:0] ij_carry_unused;

	wire pl_we_root = !rst_sync && (st == S_IDLE) && (i_start || ((ENABLE_MSAA != 0) && i_dz));
	wire [1:0] pl_we_mid;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'h2)) u_plm0 (.I0(pl_we_root), .O(pl_we_mid[0]));
	LUT1 #(.INIT(2'h2)) u_plm1 (.I0(pl_we_root), .O(pl_we_mid[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign pl_we_mid[0] = pl_we_root;
	assign pl_we_mid[1] = pl_we_root;
`else
	assign pl_we_mid = {2{pl_we_root}};
`endif
	wire idle_start_root = !rst_sync && (st == S_IDLE) && i_start;
	wire prep0_root      = !rst_sync && (st == S_PREP0);
	wire prep1_root      = !rst_sync && (st == S_PREP1);
	wire prep2_root      = !rst_sync && (st == S_PREP2) && (c == 6'd5);
	wire [1:0] prep2_mid;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'h2)) u_p2m0 (.I0(prep2_root), .O(prep2_mid[0]));
	LUT1 #(.INIT(2'h2)) u_p2m1 (.I0(prep2_root), .O(prep2_mid[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign prep2_mid[0] = prep2_root;
	assign prep2_mid[1] = prep2_root;
`else
	assign prep2_mid = {2{prep2_root}};
`endif

	genvar gl, gs, gh, gp;
	generate
`ifdef SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk) begin
		if (pl_we_root)
			r_pl <= i_pl;
	end
`else
	for (gs = 0; gs < 24; gs = gs + 1) begin : g_pl_reg
		wire pl_we_s;
`ifdef SYNTH_KINTEX7
		LUT1 #(.INIT(2'h2)) u_plw (.I0(pl_we_mid[gs / 12]), .O(pl_we_s));
`else
		assign pl_we_s = pl_we_mid[gs / 12];
`endif
		always @(posedge clk) begin
			if (pl_we_s)
				r_pl[16 * gs +: 16] <= i_pl[16 * gs +: 16];
		end
	end
`endif

	if (ENABLE_MSAA != 0) begin : g_msaa_coord
		(* extract_reset = "no" *) reg [15:0] r_qx_l [0:3];
		(* extract_reset = "no" *) reg [15:0] r_qy_l [0:3];
		(* extract_reset = "no" *) reg [15:0] r_bx0_l [0:3];
		(* extract_reset = "no" *) reg [15:0] r_by0_l [0:3];
		reg [11:0] r_osel;
		(* extract_reset = "no" *) reg [16:0] r_di [0:3];
		(* extract_reset = "no" *) reg [16:0] r_dj [0:3];
		(* extract_reset = "no" *) reg signed [4:0] r_ox8 [0:3];
		(* extract_reset = "no" *) reg signed [4:0] r_oy8 [0:3];
		(* extract_reset = "no" *) reg [20:0] r_i8 [0:3];
		(* extract_reset = "no" *) reg [20:0] r_j8 [0:3];
		(* extract_reset = "no" *) reg [31:0] r_fi [0:3];
		(* extract_reset = "no" *) reg [31:0] r_fj [0:3];
		wire [16:0] di_comb [0:3];
		wire [16:0] dj_comb [0:3];
		wire [20:0] i8_comb [0:3];
		wire [20:0] j8_comb [0:3];
		wire [31:0] fi_comb [0:3];
		wire [31:0] fj_comb [0:3];

		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync)
				r_osel <= 12'd0;
			else if ((st == S_IDLE) && i_start)
				r_osel <= i_osel;
		end

		for (gl = 0; gl < 4; gl = gl + 1) begin : g_coord
			wire we_qx, we_qy, we_bx0, we_by0;
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'h2)) u_wqx  (.I0(idle_start_root), .O(we_qx));
			LUT1 #(.INIT(2'h2)) u_wqy  (.I0(idle_start_root), .O(we_qy));
			LUT1 #(.INIT(2'h2)) u_wbx0 (.I0(idle_start_root), .O(we_bx0));
			LUT1 #(.INIT(2'h2)) u_wby0 (.I0(idle_start_root), .O(we_by0));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign we_qx = idle_start_root;
			assign we_qy = idle_start_root;
			assign we_bx0 = idle_start_root;
			assign we_by0 = idle_start_root;
`else
			assign we_qx  = idle_start_root;
			assign we_qy  = idle_start_root;
			assign we_bx0 = idle_start_root;
			assign we_by0 = idle_start_root;
`endif

			always @(posedge clk) begin
				if (we_qx)  r_qx_l[gl]  <= i_qx;
				if (we_qy)  r_qy_l[gl]  <= i_qy;
				if (we_bx0) r_bx0_l[gl] <= i_bx0;
				if (we_by0) r_by0_l[gl] <= i_by0;
			end

			wire [2:0] os = (gl == 3) ? r_osel[11:9] : (gl == 2) ? r_osel[8:6] :
				(gl == 1) ? r_osel[5:3] : r_osel[2:0];
			reg signed [4:0] ox8, oy8;
			always @(*) begin
				case (os)
				3'd1: begin
					ox8 = gl[0] ? 5'sd7  : -5'sd1;
					oy8 = gl[1] ? 5'sd5  : -5'sd3;
				end
				3'd2: begin
					ox8 = gl[0] ? 5'sd11 : 5'sd3;
					oy8 = gl[1] ? 5'sd7  : -5'sd1;
				end
				3'd3: begin
					ox8 = gl[0] ? 5'sd5  : -5'sd3;
					oy8 = gl[1] ? 5'sd9  : 5'sd1;
				end
				3'd4: begin
					ox8 = gl[0] ? 5'sd9  : 5'sd1;
					oy8 = gl[1] ? 5'sd11 : 5'sd3;
				end
				3'd5: begin
					ox8 = gl[0] ? 5'sd10 : 5'sd2;
					oy8 = gl[1] ? 5'sd10 : 5'sd2;
				end
				3'd6: begin
					ox8 = gl[0] ? 5'sd6  : -5'sd2;
					oy8 = gl[1] ? 5'sd6  : -5'sd2;
				end
				default: begin
					ox8 = gl[0] ? 5'sd8  : 5'sd0;
					oy8 = gl[1] ? 5'sd8  : 5'sd0;
				end
				endcase
			end

			assign ij_carry_unused[6 * gl + 0] = 1'b0;
			assign ij_carry_unused[6 * gl + 1] = 1'b0;
			am_sub #(.W(17)) u_di (.a({1'b0, r_qx_l[gl]}), .b({1'b0, r_bx0_l[gl]}), .bi(1'b0), .d(di_comb[gl]), .bo(ij_carry_unused[6 * gl + 2]));
			am_sub #(.W(17)) u_dj (.a({1'b0, r_qy_l[gl]}), .b({1'b0, r_by0_l[gl]}), .bi(1'b0), .d(dj_comb[gl]), .bo(ij_carry_unused[6 * gl + 3]));
			am_add #(.W(21)) u_i8 (.a({{1{r_di[gl][16]}}, r_di[gl], 3'd0}), .b({{16{r_ox8[gl][4]}}, r_ox8[gl]}), .ci(1'b0), .s(i8_comb[gl]),
				.co(ij_carry_unused[6 * gl + 4]));
			am_add #(.W(21)) u_j8 (.a({{1{r_dj[gl][16]}}, r_dj[gl], 3'd0}), .b({{16{r_oy8[gl][4]}}, r_oy8[gl]}), .ci(1'b0), .s(j8_comb[gl]),
				.co(ij_carry_unused[6 * gl + 5]));

			atg_rx_fix2f_pipe #(.W(21), .F(3), .SIGNED(1)) u_fi (.clk(clk), .rst_n(rst_n), .i_v(r_i8[gl]), .o_f(fi_comb[gl]));
			atg_rx_fix2f_pipe #(.W(21), .F(3), .SIGNED(1)) u_fj (.clk(clk), .rst_n(rst_n), .i_v(r_j8[gl]), .o_f(fj_comb[gl]));

`ifdef SYNTH_KINTEX_ULTRASCALE
			always @(posedge clk) begin
				if (prep0_root) begin
					r_di[gl]  <= di_comb[gl];
					r_dj[gl]  <= dj_comb[gl];
					r_ox8[gl] <= ox8;
					r_oy8[gl] <= oy8;
				end
				if (prep1_root) begin
					r_i8[gl] <= i8_comb[gl];
					r_j8[gl] <= j8_comb[gl];
				end
				if (prep2_root) begin
					r_fi[gl] <= fi_comb[gl];
					r_fj[gl] <= fj_comb[gl];
				end
			end
`else
			wire we_di_lo, we_dj_lo, we_didj_hi;
			wire we_i8_lo, we_j8_lo, we_i8j8_hi;
			wire we_fi_lo, we_fi_hi, we_fj_lo, we_fj_hi;
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'h2)) u_wdil (.I0(prep0_root), .O(we_di_lo));
			LUT1 #(.INIT(2'h2)) u_wdjl (.I0(prep0_root), .O(we_dj_lo));
			LUT1 #(.INIT(2'h2)) u_wdjh (.I0(prep0_root), .O(we_didj_hi));
			LUT1 #(.INIT(2'h2)) u_wi8l (.I0(prep1_root), .O(we_i8_lo));
			LUT1 #(.INIT(2'h2)) u_wj8l (.I0(prep1_root), .O(we_j8_lo));
			LUT1 #(.INIT(2'h2)) u_wi8h (.I0(prep1_root), .O(we_i8j8_hi));
			LUT1 #(.INIT(2'h2)) u_wfil (.I0(prep2_mid[gl / 2]), .O(we_fi_lo));
			LUT1 #(.INIT(2'h2)) u_wfih (.I0(prep2_mid[gl / 2]), .O(we_fi_hi));
			LUT1 #(.INIT(2'h2)) u_wfjl (.I0(prep2_mid[gl / 2]), .O(we_fj_lo));
			LUT1 #(.INIT(2'h2)) u_wfjh (.I0(prep2_mid[gl / 2]), .O(we_fj_hi));
`else
			assign we_di_lo   = prep0_root;
			assign we_dj_lo   = prep0_root;
			assign we_didj_hi = prep0_root;
			assign we_i8_lo   = prep1_root;
			assign we_j8_lo   = prep1_root;
			assign we_i8j8_hi = prep1_root;
			assign we_fi_lo   = prep2_mid[gl / 2];
			assign we_fi_hi   = prep2_mid[gl / 2];
			assign we_fj_lo   = prep2_mid[gl / 2];
			assign we_fj_hi   = prep2_mid[gl / 2];
`endif

			always @(posedge clk) begin
				if (we_di_lo) r_di[gl][15:0] <= di_comb[gl][15:0];
				if (we_dj_lo) r_dj[gl][15:0] <= dj_comb[gl][15:0];
				if (we_didj_hi) begin
					r_di[gl][16] <= di_comb[gl][16];
					r_dj[gl][16] <= dj_comb[gl][16];
					r_ox8[gl]    <= ox8;
					r_oy8[gl]    <= oy8;
				end
				if (we_i8_lo) r_i8[gl][15:0] <= i8_comb[gl][15:0];
				if (we_j8_lo) r_j8[gl][15:0] <= j8_comb[gl][15:0];
				if (we_i8j8_hi) begin
					r_i8[gl][20:16] <= i8_comb[gl][20:16];
					r_j8[gl][20:16] <= j8_comb[gl][20:16];
				end
				if (we_fi_lo) r_fi[gl][15:0]  <= fi_comb[gl][15:0];
				if (we_fi_hi) r_fi[gl][31:16] <= fi_comb[gl][31:16];
				if (we_fj_lo) r_fj[gl][15:0]  <= fj_comb[gl][15:0];
				if (we_fj_hi) r_fj[gl][31:16] <= fj_comb[gl][31:16];
			end
`endif
			assign r_fi_w[gl] = r_fi[gl];
			assign r_fj_w[gl] = r_fj[gl];
		end
	end else begin : g_1x_coord
		/* Pixel-center-only coordinates: integer deltas with lane offsets +0/+1 */
		(* extract_reset = "no" *) reg [15:0] r_qx_1x, r_qy_1x, r_bx0_1x, r_by0_1x;
		(* extract_reset = "no" *) reg [16:0] r_di_1x, r_dj_1x;
		(* extract_reset = "no" *) reg [17:0] r_i18 [0:1];
		(* extract_reset = "no" *) reg [17:0] r_j18 [0:1];
		(* extract_reset = "no" *) reg [31:0] r_fi_1x [0:1];
		(* extract_reset = "no" *) reg [31:0] r_fj_1x [0:1];
		wire [16:0] di_1x_w, dj_1x_w;
		wire [17:0] i18_p1_w, j18_p1_w;
		wire [31:0] fi_1x_w [0:1];
		wire [31:0] fj_1x_w [0:1];

		am_sub #(.W(17)) u_di (.a({1'b0, r_qx_1x}), .b({1'b0, r_bx0_1x}), .bi(1'b0), .d(di_1x_w), .bo(ij_carry_unused[0]));
		am_sub #(.W(17)) u_dj (.a({1'b0, r_qy_1x}), .b({1'b0, r_by0_1x}), .bi(1'b0), .d(dj_1x_w), .bo(ij_carry_unused[1]));
		am_add #(.W(18)) u_i1 (.a({r_di_1x[16], r_di_1x}), .b(18'd1), .ci(1'b0), .s(i18_p1_w), .co(ij_carry_unused[2]));
		am_add #(.W(18)) u_j1 (.a({r_dj_1x[16], r_dj_1x}), .b(18'd1), .ci(1'b0), .s(j18_p1_w), .co(ij_carry_unused[3]));
		assign ij_carry_unused[23:4] = 20'd0;

		for (gl = 0; gl < 2; gl = gl + 1) begin : g_1x_f2f
			atg_rx_fix2f_pipe #(.W(18), .F(0), .SIGNED(1)) u_fi (.clk(clk), .rst_n(rst_n), .i_v(r_i18[gl]), .o_f(fi_1x_w[gl]));
			atg_rx_fix2f_pipe #(.W(18), .F(0), .SIGNED(1)) u_fj (.clk(clk), .rst_n(rst_n), .i_v(r_j18[gl]), .o_f(fj_1x_w[gl]));
		end

		always @(posedge clk) begin
			if (idle_start_root) begin
				r_qx_1x  <= i_qx;
				r_qy_1x  <= i_qy;
				r_bx0_1x <= i_bx0;
				r_by0_1x <= i_by0;
			end
			if (prep0_root) begin
				r_di_1x <= di_1x_w;
				r_dj_1x <= dj_1x_w;
			end
			if (prep1_root) begin
				r_i18[0] <= {r_di_1x[16], r_di_1x};
				r_i18[1] <= i18_p1_w;
				r_j18[0] <= {r_dj_1x[16], r_dj_1x};
				r_j18[1] <= j18_p1_w;
			end
			if (prep2_root) begin
				r_fi_1x[0] <= fi_1x_w[0];
				r_fi_1x[1] <= fi_1x_w[1];
				r_fj_1x[0] <= fj_1x_w[0];
				r_fj_1x[1] <= fj_1x_w[1];
			end
		end

		assign r_fi_w[0] = r_fi_1x[0];
		assign r_fi_w[1] = r_fi_1x[1];
		assign r_fi_w[2] = r_fi_1x[0];
		assign r_fi_w[3] = r_fi_1x[1];
		assign r_fj_w[0] = r_fj_1x[0];
		assign r_fj_w[1] = r_fj_1x[0];
		assign r_fj_w[2] = r_fj_1x[1];
		assign r_fj_w[3] = r_fj_1x[1];
	end
	endgenerate

	/* Sample offsets for i_dz as fp32 */
	function [31:0] sdx;
		input [1:0] s;
		sdx = (s == 2'd0) ? 32'hBE000000 : (s == 2'd1) ? 32'h3EC00000 :
			(s == 2'd2) ? 32'hBEC00000 : 32'h3E000000;
	endfunction
	function [31:0] sdy;
		input [1:0] s;
		sdy = (s == 2'd0) ? 32'hBEC00000 : (s == 2'd1) ? 32'hBE000000 :
			(s == 2'd2) ? 32'h3E000000 : 32'h3EC00000;
	endfunction

	/* Storage registers */
	(* extract_reset = "no" *) reg [31:0] v [0:3][0:3];	/* plane [0..3], lane [0..3] */
	(* extract_reset = "no" *) reg [31:0] rw [0:3];		/* reciprocal of 1/w */
	(* extract_reset = "no" *) reg [31:0] b0 [0:3];
	(* extract_reset = "no" *) reg [31:0] b1 [0:3];
	(* extract_reset = "no" *) reg [31:0] b2 [0:3];
	(* extract_reset = "no" *) reg [31:0] r_t1_curr [0:3];

	/* 4-Lane Parallel FP Dividers */
	reg div_start;
	wire [3:0] fd_busy, fd_done;
	wire [3:0] fd_done_v [0:3];
	wire [31:0] fd_r [0:3];

	/* Plane coefficients */
	wire [31:0] pl_a [0:3];
	wire [31:0] pl_b [0:3];
	wire [31:0] pl_c [0:3];
	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_pl_coeff
		assign pl_a[gl] = r_pl[32 * (3 * gl + 0) +: 32];
		assign pl_b[gl] = r_pl[32 * (3 * gl + 1) +: 32];
		assign pl_c[gl] = r_pl[32 * (3 * gl + 2) +: 32];
	end
	endgenerate

	(* extract_reset = "no" *) reg [31:0] r_fm_a [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fm_b [0:3];
	reg [3:0] r_fm_v;
	wire fm_o [0:3];
	wire [31:0] fm_r [0:3];

	(* extract_reset = "no" *) reg [31:0] r_fa1_a [0:3];
	(* extract_reset = "no" *) reg [31:0] r_fa1_b [0:3];
	reg [3:0] r_fa1_sub;
	reg [3:0] r_fa1_v;
	wire fa1_o [0:3];
	wire [31:0] fa1_r [0:3];

	/* Pre-computed multiplier & adder inputs (registered 1 cycle ahead for 0-LUT input to fmul/fadd) */
	wire fm_v_nxt =
		(st == S_PL && c < 6'd8) ||
		(st == S_BC && c < 6'd2) ||
		((ENABLE_MSAA != 0) && (st == S_DZ) && (c < 6'd2));
	wire fa1_v_nxt =
		(st == S_PL && (c == 6'd6 || c == 6'd8 || c == 6'd10 || c == 6'd12)) ||
		(st == S_BC && c == 6'd5) ||
		((ENABLE_MSAA != 0) && (st == S_DZ) && (c == 6'd6));
	wire fa2_v_nxt =
		(st == S_PL && (c == 6'd13 || c == 6'd14 || c == 6'd16 || c == 6'd18)) ||
		(st == S_BC && c == 6'd11);
	wire fa_use_fa1r =
		(st == S_PL && (c == 6'd14 || c == 6'd16 || c == 6'd18)) ||
		(st == S_BC && c == 6'd11);
	wire fa_v_nxt = fa1_v_nxt || fa2_v_nxt;
	wire is_bc_raw = (st == S_BC);
	wire [1:0] is_bc_mid;
`ifdef SYNTH_KINTEX7
	LUT1 #(.INIT(2'h2)) u_bcm0 (.I0(is_bc_raw), .O(is_bc_mid[0]));
	LUT1 #(.INIT(2'h2)) u_bcm1 (.I0(is_bc_raw), .O(is_bc_mid[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign is_bc_mid[0] = is_bc_raw;
	assign is_bc_mid[1] = is_bc_raw;
`else
	assign is_bc_mid = {2{is_bc_raw}};
`endif

	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_fp_units
		wire [31:0] sdx_c = i_ms2 ? (gl[0] ? 32'hBE800000 : 32'h3E800000) : sdx(gl[1:0]);
		wire [31:0] sdy_c = i_ms2 ? (gl[0] ? 32'hBE800000 : 32'h3E800000) : sdy(gl[1:0]);
`ifdef MUT_DZ_SIGN
		wire [31:0] ds_nxt = {~fa1_r[gl][31], fa1_r[gl][30:0]};
`else
		wire [31:0] ds_nxt = fa1_r[gl];
`endif

		wire is_bc_l = is_bc_mid[gl / 2];

`ifdef SYNTH_KINTEX_ULTRASCALE
		wire is_pl_u = (st == S_PL);
		wire [31:0] cur_pl_a_u = c[2] ? (c[1] ? pl_a[3] : pl_a[2]) : (c[1] ? pl_a[1] : pl_a[0]);
		wire [31:0] cur_pl_b_u = c[2] ? (c[1] ? pl_b[3] : pl_b[2]) : (c[1] ? pl_b[1] : pl_b[0]);
		wire [31:0] fm_a_u = is_bc_raw ? (c[0] ? v[3][gl] : v[2][gl]) : (c[0] ? cur_pl_b_u : cur_pl_a_u);
		wire [31:0] fm_b_u = (ENABLE_MSAA != 0) ?
			(is_pl_u ? (c[0] ? r_fj_w[gl] : r_fi_w[gl]) : (is_bc_raw ? rw[gl] : (c[0] ? sdy_c : sdx_c))) :
			(is_bc_raw ? rw[gl] : (c[0] ? r_fj_w[gl] : r_fi_w[gl]));
		wire [31:0] fa1_a_u = is_bc_raw ? ONE : r_t1_curr[gl];
		wire [31:0] fa2b_plc_u = c[2] ? (c[1] ? pl_c[1] : pl_c[0]) : (c[1] ? pl_c[3] : pl_c[2]);
		wire [31:0] fa2b_nxt_u = is_bc_raw ? b1[gl] : fa2b_plc_u;
		wire [31:0] fa_a_u = fa_use_fa1r ? fa1_r[gl] : fa1_a_u;
		wire [31:0] fa_b_u = fa2_v_nxt ? fa2b_nxt_u : fm_r[gl];

		wire we_t1_fa_u = is_pl_u && (c == 6'd12);
		wire we_t1_u = !rst_sync && ((is_pl_u && (c == 6'd5 || c == 6'd7 || c == 6'd9 || c == 6'd11 || c == 6'd12)) || ((ENABLE_MSAA != 0) && (st == S_DZ) && (c == 6'd5)));
		wire we_rw_u = !rst_sync && (st == S_DIV) && fd_done[0];
		wire we_b0_u = !rst_sync && (st == S_BC) && (c == 6'd5);
		wire we_b1_u = !rst_sync && (st == S_BC) && (c == 6'd6);
		wire we_b2_u = !rst_sync && (st == S_BC) && (c == 6'd17);

		always @(posedge clk) begin
			r_fm_a[gl]  <= fm_a_u;
			r_fm_b[gl]  <= fm_b_u;
			r_fa1_a[gl] <= ((gl == 0) && i_ext_fa_v) ? i_ext_fa_a : fa_a_u;
			r_fa1_b[gl] <= ((gl == 0) && i_ext_fa_v) ? i_ext_fa_b : fa_b_u;
			if (we_t1_u)   r_t1_curr[gl] <= we_t1_fa_u ? fa1_r[gl] : fm_r[gl];
			if (we_rw_u)   rw[gl]        <= fd_r[gl];
			if (we_b0_u)   b0[gl]        <= fm_r[gl];
			if (we_b1_u)   b1[gl]        <= fm_r[gl];
			if (we_b2_u)   b2[gl]        <= fa1_r[gl];
		end

		if (ENABLE_MSAA != 0) begin : g_ds_u
			(* extract_reset = "no" *) reg [31:0] ds_lane;
			wire we_ds_u = !rst_sync && (st == S_DZ) && (c == 6'd12);
			always @(posedge clk) begin
				if (we_ds_u) ds_lane <= ds_nxt;
			end
			assign o_ds[32 * gl +: 32] = ds_lane;
		end else begin : g_no_ds_u
			assign o_ds[32 * gl +: 32] = 32'd0;
		end

		for (gp = 0; gp < 4; gp = gp + 1) begin : g_v_plane
			localparam [5:0] V_CYC = (gp == 0) ? 6'd19 : (gp == 1) ? 6'd20 : (gp == 2) ? 6'd22 : 6'd24;
			always @(posedge clk) begin
				if (!rst_sync && is_pl_u && (c == V_CYC))
					v[gp][gl] <= fa1_r[gl];
			end
		end
`else
		for (gh = 0; gh < 2; gh = gh + 1) begin : g_half
			wire is_pl_raw_h;
			wire is_pl_fmb_lo, is_pl_fmb_hi, is_pl_v, nr_h;
			wire is_bc_fma, is_bc_fmb, is_bc_fa1;
			wire c0_fma, c1_a, c2_a, c1_b, c2_b;
			wire pl_c0_fmb_lo, pl_c0_fmb_hi;
			wire dz_c0_fmb_raw, dz_c0_fmb_lo, dz_c0_fmb_hi;
`ifdef SYNTH_KINTEX7
			LUT3 #(.INIT(8'h08)) u_plraw (.I0(st[0]), .I1(st[1]), .I2(st[2]), .O(is_pl_raw_h));
			LUT3 #(.INIT(8'h10)) u_dzfmb (.I0(is_pl_raw_h), .I1(is_bc_l), .I2(c[0]), .O(dz_c0_fmb_raw));
			LUT1 #(.INIT(2'h2)) u_dzfmbl   (.I0(dz_c0_fmb_raw), .O(dz_c0_fmb_lo));
			LUT1 #(.INIT(2'h2)) u_dzfmbh   (.I0(dz_c0_fmb_raw), .O(dz_c0_fmb_hi));
			LUT1 #(.INIT(2'h2)) u_bc_fma   (.I0(is_bc_l),     .O(is_bc_fma));
			LUT1 #(.INIT(2'h2)) u_bc_fmb   (.I0(is_bc_l),     .O(is_bc_fmb));
			LUT1 #(.INIT(2'h2)) u_bc_fa1   (.I0(is_bc_l),     .O(is_bc_fa1));
			LUT1 #(.INIT(2'h2)) u_pl_fmbl  (.I0(is_pl_raw_h), .O(is_pl_fmb_lo));
			LUT1 #(.INIT(2'h2)) u_pl_fmbh  (.I0(is_pl_raw_h), .O(is_pl_fmb_hi));
			LUT1 #(.INIT(2'h2)) u_pl_v     (.I0(is_pl_raw_h), .O(is_pl_v));
			LUT1 #(.INIT(2'h1)) u_nr_h     (.I0(rst_sync),    .O(nr_h));
			LUT1 #(.INIT(2'h2)) u_c0fma    (.I0(c[0]),        .O(c0_fma));
			LUT2 #(.INIT(4'h8)) u_plc0l    (.I0(is_pl_raw_h), .I1(c[0]), .O(pl_c0_fmb_lo));
			LUT2 #(.INIT(4'h8)) u_plc0h    (.I0(is_pl_raw_h), .I1(c[0]), .O(pl_c0_fmb_hi));
			LUT1 #(.INIT(2'h2)) u_c1a      (.I0(c[1]),        .O(c1_a));
			LUT1 #(.INIT(2'h2)) u_c2a      (.I0(c[2]),        .O(c2_a));
			LUT1 #(.INIT(2'h2)) u_c1b      (.I0(c[1]),        .O(c1_b));
			LUT1 #(.INIT(2'h2)) u_c2b      (.I0(c[2]),        .O(c2_b));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign is_pl_raw_h = |(((8'h08) >> ({st[2], st[1], st[0]})) & 1'b1);
			assign dz_c0_fmb_raw = |(((8'h10) >> ({c[0], is_bc_l, is_pl_raw_h})) & 1'b1);
			assign dz_c0_fmb_lo = dz_c0_fmb_raw;
			assign dz_c0_fmb_hi = dz_c0_fmb_raw;
			assign is_bc_fma = is_bc_l;
			assign is_bc_fmb = is_bc_l;
			assign is_bc_fa1 = is_bc_l;
			assign is_pl_fmb_lo = is_pl_raw_h;
			assign is_pl_fmb_hi = is_pl_raw_h;
			assign is_pl_v = is_pl_raw_h;
			assign nr_h = |(((2'h1) >> (rst_sync)) & 1'b1);
			assign c0_fma = c[0];
			assign pl_c0_fmb_lo = |(((4'h8) >> ({c[0], is_pl_raw_h})) & 1'b1);
			assign pl_c0_fmb_hi = |(((4'h8) >> ({c[0], is_pl_raw_h})) & 1'b1);
			assign c1_a = c[1];
			assign c2_a = c[2];
			assign c1_b = c[1];
			assign c2_b = c[2];
`else
			assign is_pl_raw_h  = (st == S_PL);
			assign dz_c0_fmb_raw= !is_pl_raw_h && !is_bc_l && c[0];
			assign dz_c0_fmb_lo = dz_c0_fmb_raw;
			assign dz_c0_fmb_hi = dz_c0_fmb_raw;
			assign is_bc_fma    = is_bc_l;
			assign is_bc_fmb    = is_bc_l;
			assign is_bc_fa1    = is_bc_l;
			assign is_pl_fmb_lo = is_pl_raw_h;
			assign is_pl_fmb_hi = is_pl_raw_h;
			assign is_pl_v      = is_pl_raw_h;
			assign nr_h         = !rst_sync;
			assign c0_fma       = c[0];
			assign pl_c0_fmb_lo = is_pl_raw_h && c[0];
			assign pl_c0_fmb_hi = is_pl_raw_h && c[0];
			assign c1_a         = c[1];
			assign c2_a         = c[2];
			assign c1_b         = c[1];
			assign c2_b         = c[2];
`endif

			wire [15:0] cur_pl_a_s = c2_a ?
				(c1_a ? pl_a[3][16 * gh +: 16] : pl_a[2][16 * gh +: 16]) :
				(c1_a ? pl_a[1][16 * gh +: 16] : pl_a[0][16 * gh +: 16]);
			wire [15:0] cur_pl_b_s = c2_b ?
				(c1_b ? pl_b[3][16 * gh +: 16] : pl_b[2][16 * gh +: 16]) :
				(c1_b ? pl_b[1][16 * gh +: 16] : pl_b[0][16 * gh +: 16]);

			wire [15:0] fm_a_s = is_bc_fma ? (c0_fma ? v[3][gl][16 * gh +: 16] : v[2][gl][16 * gh +: 16]) :
				(c0_fma ? cur_pl_b_s : cur_pl_a_s);
			wire [15:0] fm_b_s = (ENABLE_MSAA != 0) ? {
				is_pl_fmb_hi ? (pl_c0_fmb_hi ? r_fj_w[gl][16 * gh + 8 +: 8] : r_fi_w[gl][16 * gh + 8 +: 8]) :
					(is_bc_fmb ? rw[gl][16 * gh + 8 +: 8] : (dz_c0_fmb_hi ? sdy_c[16 * gh + 8 +: 8] : sdx_c[16 * gh + 8 +: 8])),
				is_pl_fmb_lo ? (pl_c0_fmb_lo ? r_fj_w[gl][16 * gh +: 8]     : r_fi_w[gl][16 * gh +: 8]) :
					(is_bc_fmb ? rw[gl][16 * gh +: 8]     : (dz_c0_fmb_lo ? sdy_c[16 * gh +: 8]     : sdx_c[16 * gh +: 8]))
			} : (is_bc_fmb ? rw[gl][16 * gh +: 16] : (c0_fma ? r_fj_w[gl][16 * gh +: 16] : r_fi_w[gl][16 * gh +: 16]));
			wire [15:0] fa1_a_s = is_bc_fa1 ? ONE[16 * gh +: 16] : r_t1_curr[gl][16 * gh +: 16];
			wire [15:0] fa2b_plc_s = c[2] ?
				(c[1] ? pl_c[1][16 * gh +: 16] : pl_c[0][16 * gh +: 16]) :
				(c[1] ? pl_c[3][16 * gh +: 16] : pl_c[2][16 * gh +: 16]);
			wire [15:0] fa2b_nxt_s = is_bc_fa1 ? b1[gl][16 * gh +: 16] : fa2b_plc_s;
			wire [15:0] fa_a_s = fa_use_fa1r ? fa1_r[gl][16 * gh +: 16] : fa1_a_s;
			wire [15:0] fa_b_s = fa2_v_nxt ? fa2b_nxt_s : fm_r[gl][16 * gh +: 16];

			wire we_t1_fa_s = is_pl_v && (c == 6'd12);
			wire we_t1_raw = nr_h && (
				(is_pl_v && (c == 6'd5 || c == 6'd7 || c == 6'd9 || c == 6'd11 || c == 6'd12)) ||
				((ENABLE_MSAA != 0) && (st == S_DZ) && (c == 6'd5)));
			wire we_rw_raw = nr_h && (st == S_DIV) && fd_done[0];
			wire we_b0_raw = nr_h && (st == S_BC) && (c == 6'd5);
			wire we_b1_raw = nr_h && (st == S_BC) && (c == 6'd6);
			wire we_b2_raw = nr_h && (st == S_BC) && (c == 6'd17);
			wire we_t1_s, we_rw_s, we_b0_s, we_b1_s, we_b2_s;
`ifdef SYNTH_KINTEX7
			LUT1 #(.INIT(2'h2)) u_wt1   (.I0(we_t1_raw),   .O(we_t1_s));
			LUT1 #(.INIT(2'h2)) u_wrw   (.I0(we_rw_raw),   .O(we_rw_s));
			LUT1 #(.INIT(2'h2)) u_wb0   (.I0(we_b0_raw),   .O(we_b0_s));
			LUT1 #(.INIT(2'h2)) u_wb1   (.I0(we_b1_raw),   .O(we_b1_s));
			LUT1 #(.INIT(2'h2)) u_wb2   (.I0(we_b2_raw),   .O(we_b2_s));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign we_t1_s = we_t1_raw;
			assign we_rw_s = we_rw_raw;
			assign we_b0_s = we_b0_raw;
			assign we_b1_s = we_b1_raw;
			assign we_b2_s = we_b2_raw;
`else
			assign we_t1_s   = we_t1_raw;
			assign we_rw_s   = we_rw_raw;
			assign we_b0_s   = we_b0_raw;
			assign we_b1_s   = we_b1_raw;
			assign we_b2_s   = we_b2_raw;
`endif

			always @(posedge clk) begin
				r_fm_a[gl][16 * gh +: 16]  <= fm_a_s;
				r_fm_b[gl][16 * gh +: 16]  <= fm_b_s;
				r_fa1_a[gl][16 * gh +: 16] <= ((gl == 0) && i_ext_fa_v) ? i_ext_fa_a[16 * gh +: 16] : fa_a_s;
				r_fa1_b[gl][16 * gh +: 16] <= ((gl == 0) && i_ext_fa_v) ? i_ext_fa_b[16 * gh +: 16] : fa_b_s;
				if (we_t1_s)   r_t1_curr[gl][16 * gh +: 16] <= we_t1_fa_s ? fa1_r[gl][16 * gh +: 16] : fm_r[gl][16 * gh +: 16];
				if (we_rw_s)   rw[gl][16 * gh +: 16]        <= fd_r[gl][16 * gh +: 16];
				if (we_b0_s)   b0[gl][16 * gh +: 16]        <= fm_r[gl][16 * gh +: 16];
				if (we_b1_s)   b1[gl][16 * gh +: 16]        <= fm_r[gl][16 * gh +: 16];
				if (we_b2_s)   b2[gl][16 * gh +: 16]        <= fa1_r[gl][16 * gh +: 16];
			end

			if (ENABLE_MSAA != 0) begin : g_ds_s
				(* extract_reset = "no" *) reg [15:0] ds_half;
				wire we_ds_raw = nr_h && (st == S_DZ) && (c == 6'd12);
				wire we_ds_s;
`ifdef SYNTH_KINTEX7
				LUT1 #(.INIT(2'h2)) u_wds (.I0(we_ds_raw), .O(we_ds_s));
`else
				assign we_ds_s = we_ds_raw;
`endif
				always @(posedge clk) begin
					if (we_ds_s) ds_half <= ds_nxt[16 * gh +: 16];
				end
				assign o_ds[32 * gl + 16 * gh +: 16] = ds_half;
			end else begin : g_no_ds_s
				assign o_ds[32 * gl + 16 * gh +: 16] = 16'd0;
			end

			for (gp = 0; gp < 4; gp = gp + 1) begin : g_v_plane
				localparam [5:0] V_CYC = (gp == 0) ? 6'd19 : (gp == 1) ? 6'd20 : (gp == 2) ? 6'd22 : 6'd24;
				wire we_v_raw = nr_h && is_pl_v && (c == V_CYC);
				wire we_v_s;
`ifdef SYNTH_KINTEX7
				LUT1 #(.INIT(2'h2)) u_wv (.I0(we_v_raw), .O(we_v_s));
`elsif SYNTH_KINTEX_ULTRASCALE
				assign we_v_s = we_v_raw;
`else
				assign we_v_s = we_v_raw;
`endif
				always @(posedge clk) begin
					if (we_v_s)
						v[gp][gl][16 * gh +: 16] <= fa1_r[gl][16 * gh +: 16];
				end
			end
		end
`endif

		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				r_fm_v[gl]    <= 1'b0;
				r_fa1_v[gl]   <= 1'b0;
				r_fa1_sub[gl] <= 1'b0;
			end else begin
				r_fm_v[gl]    <= fm_v_nxt;
				r_fa1_v[gl]   <= ((gl == 0) && i_ext_fa_v) ? 1'b1 : fa_v_nxt;
				r_fa1_sub[gl] <= ((gl == 0) && i_ext_fa_v) ? 1'b0 : is_bc_raw;
			end
		end

		atg_rx_fmul #(.LAT(4)) u_fmul (
			.clk(clk), .rst_n(rst_n),
			.i_valid(r_fm_v[gl]), .i_a(r_fm_a[gl]), .i_b(r_fm_b[gl]),
			.o_valid(fm_o[gl]), .o_r(fm_r[gl])
		);

		atg_rx_fadd #(.LAT(5)) u_fadd1 (
			.clk(clk), .rst_n(rst_n),
			.i_valid(r_fa1_v[gl]), .i_a(r_fa1_a[gl]), .i_b(r_fa1_b[gl]),
			.i_sub(r_fa1_sub[gl]), .o_valid(fa1_o[gl]), .o_r(fa1_r[gl])
		);
	end
	endgenerate

	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_fdiv
		atg_rx_fdiv u_fdiv (
			.clk(clk), .rst_n(rst_n),
			.i_start(div_start), .i_a(ONE), .i_b(v[1][gl]),
			.busy(fd_busy[gl]), .o_done(fd_done[gl]), .o_r(fd_r[gl])
		);
	end
	endgenerate

	/* Outputs */
	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_out
		assign o_b0[32 * gl +: 32] = b0[gl];
		assign o_b1[32 * gl +: 32] = b1[gl];
		assign o_b2[32 * gl +: 32] = b2[gl];
		assign o_z[32 * gl +: 32] = v[0][gl];
	end
	endgenerate

	assign o_ext_fa_v = fa1_o[0];
	assign o_ext_fa_r = fa1_r[0];

`ifndef SYNTHESIS
	reg [5:0] bary_fa1_pipe;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			bary_fa1_pipe <= 6'd0;
		end else begin
			bary_fa1_pipe <= {bary_fa1_pipe[4:0], fa_v_nxt};
			if (i_ext_fa_v && (busy || (bary_fa1_pipe != 6'd0))) begin
				$display("FAIL atg_rx_bary: ext fadd req while busy=%b pipe=%b", busy, bary_fa1_pipe);
				$fatal(1);
			end
			if (o_done && (bary_fa1_pipe != 6'd0)) begin
				$display("FAIL atg_rx_bary: fadd1 pipe non-empty on o_done pipe=%b", bary_fa1_pipe);
				$fatal(1);
			end
		end
	end
`endif

	assign busy = (st != S_IDLE);

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			o_done <= 1'b0;
			div_start <= 1'b0;
			st <= S_IDLE;
			c <= 6'd0;
		end else begin
			o_done <= 1'b0;
			div_start <= 1'b0;
			case (st)
			S_IDLE: begin
				c <= 6'd0;
				if (i_start) begin
					st <= S_PREP0;
				end else if ((ENABLE_MSAA != 0) && i_dz) begin
					st <= S_DZ;
				end
			end

			S_PREP0: begin
				st <= S_PREP1;
			end

			S_PREP1: begin
				c <= 6'd0;
				st <= S_PREP2;
			end

			S_PREP2: begin
				if (c == 6'd5) begin
					c <= 6'd0;
					st <= S_PL;
				end else begin
					c <= c1;
				end
			end

			S_PL: begin
				c <= c1;
				if (c == 6'd24) begin
					div_start <= 1'b1;
					c <= 6'd0;
					st <= S_DIV;
				end
			end

			S_DIV: begin
				/* 4 Parallel Dividers running */
				if (fd_done[0]) begin
					c <= 6'd0;
					st <= S_BC;
				end
			end

			S_BC: begin
				c <= c1;
				if (c == 6'd17) begin
					o_done <= 1'b1;
					st <= S_IDLE;
				end
			end

			S_DZ: begin
				if (ENABLE_MSAA != 0) begin
					c <= c1;
					if (c == 6'd12) begin
						o_done <= 1'b1;
						st <= S_IDLE;
					end
				end else begin
					st <= S_IDLE;
				end
			end

			default:
				st <= S_IDLE;
			endcase
		end
	end


	wire unused_ok = &{1'b0,
		i_dz, i_ms2, i_osel,
		c1_co_unused, ij_carry_unused,
		fm_o[0], fm_o[1], fm_o[2], fm_o[3],
		fa1_o[0], fa1_o[1], fa1_o[2], fa1_o[3],
		fd_busy[0], fd_busy[1], fd_busy[2], fd_busy[3],
		fd_done[1], fd_done[2], fd_done[3]
	};
endmodule

`default_nettype wire
