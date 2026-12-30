/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_tcrd: a lane's texel coordinates with 8 fraction bits for
 * atg_tu_addr's stage A: (the normalized coordinate's atg_tu_coord) ×
 * size >> 16, a cube's face coordinate × the face size >> 16, or an
 * unnormalized coordinate's floor(x × 256) (atg_tu_unnorm).
 *
 * Latency:
 * - LAT = 0: combinational
 * - LAT = 1: 1 cycle pipeline register in input + 1 cycle in multiplier (total 2 cycles)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_tcrd #(
	parameter LAT = 1,
	parameter ENABLE_3D_CUBE = 1
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire [31:0] cw0,	/* the lane's u, v and w (r) words */
	input wire [31:0] cw1,
	input wire [31:0] cw4,
	input wire [31:0] cw0_un,
	input wire [31:0] cw1_un,
	input wire [1:0] mu,
	input wire [1:0] mv,
	input wire [1:0] mw,
	input wire [15:0] wl,
	input wire [15:0] hl,
	input wire [15:0] dl,
	input wire signed [26:0] fcs,	/* a cube's face coordinates */
	input wire signed [26:0] fct,
	input wire cube,
	input wire unn,
	output wire signed [30:0] cu,
	output wire signed [30:0] cv,
	output wire signed [30:0] cw
);
	wire rst_inv = !rst_n;

	wire signed [29:0] nu, nv, nw;
	wire signed [46:0] pu, pv, pw;
	wire signed [43:0] qu, qv;
	wire [31:0] u_in = unn ? cw0_un : cw0;
	wire [31:0] v_in = unn ? cw1_un : cw1;
	atg_tu_coord_u #(.LAT(LAT)) u_nu (.clk(clk), .rst_n(rst_n), .en(en), .f(u_in), .mode(mu), .unn(unn), .c(nu));
	atg_tu_coord_u #(.LAT(LAT)) u_nv (.clk(clk), .rst_n(rst_n), .en(en), .f(v_in), .mode(mv), .unn(unn), .c(nv));
	generate
	if (ENABLE_3D_CUBE) begin : g_nw
		atg_tu_coord #(.LAT(LAT)) u_nw (.clk(clk), .rst_n(rst_n), .en(en), .f(cw4), .mode(mw), .c(nw));
	end else begin : g_no_nw
		assign nw = 30'sd0;
	end
	endgenerate

	/* LAT >= 1 pipeline registers */
	reg signed [29:0] r_nu, r_nv, r_nw;
	reg signed [26:0] r_fcs, r_fct;
	reg r_cube, r_cube_d, r_cube_d2;
	reg [6:0] r_unn_p;

	always @(posedge clk) begin
		if (en) begin
			r_nu     <= nu;
			r_nv     <= nv;
			r_nw     <= nw;
			r_fcs    <= fcs;
			r_fct    <= fct;
		end
	end

	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r_cube    <= 1'b0;
			r_cube_d  <= 1'b0;
			r_cube_d2 <= 1'b0;
			r_unn_p   <= 7'd0;
		end else if (en) begin
			r_cube    <= cube;
			r_cube_d  <= r_cube;
			r_cube_d2 <= r_cube_d;
			r_unn_p   <= {r_unn_p[5:0], unn};
		end
	end

	wire signed [29:0] in_nu  = (LAT >= 1) ? r_nu : nu;
	wire signed [29:0] in_nv  = (LAT >= 1) ? r_nv : nv;
	wire signed [29:0] in_nw  = (LAT >= 1) ? r_nw : nw;
	wire signed [26:0] in_fcs = (LAT >= 1) ? r_fcs : fcs;
	wire signed [26:0] in_fct = (LAT >= 1) ? r_fct : fct;
	wire final_cube           = (LAT >= 1) ? r_cube_d2 : cube;
	wire unn_m                = (LAT >= 2) ? r_unn_p[6] : (LAT >= 1) ? r_unn_p[3] : unn;

	wire mclk = (LAT >= 1) ? clk : 1'b0;
	localparam MLAT = (LAT >= 2) ? 3 : (LAT >= 1) ? 2 : 0;

	/*
	 * An unnormalized coordinate is not scaled by the size: it is carried
	 * beside the multiplier, in step with the product, and selected at the
	 * multiplier's output.
	 */
	wire signed [29:0] un_u, un_v;
	generate
	if (MLAT == 0) begin : g_un_comb
		assign un_u = in_nu;
		assign un_v = in_nv;
	end else begin : g_un_pipe
		reg signed [29:0] r_un_u [0:MLAT-1];
		reg signed [29:0] r_un_v [0:MLAT-1];
		integer i;
		always @(posedge clk) begin
			if (en) begin
				r_un_u[0] <= in_nu;
				r_un_v[0] <= in_nv;
				for (i = 1; i < MLAT; i = i + 1) begin
					r_un_u[i] <= r_un_u[i-1];
					r_un_v[i] <= r_un_v[i-1];
				end
			end
		end
		assign un_u = r_un_u[MLAT-1];
		assign un_v = r_un_v[MLAT-1];
	end
	endgenerate

	wire signed [30:0] pu_w, pv_w, pw_w;
`ifdef SYNTH_ASIC
	wire signed [38:0] pu_lo, pu_hi, pv_lo, pv_hi;
	wire [38:0] pu_sum, pv_sum;
	wire pu_sum_co_unused, pv_sum_co_unused;
	am_mul_us #(.AW(30), .BW(9), .SIGNED(1), .LAT(MLAT)) u_pu_lo (.clk(mclk), .en(en), .a(in_nu), .b({1'b0, wl[7:0]}),  .p(pu_lo));
	am_mul_us #(.AW(30), .BW(9), .SIGNED(1), .LAT(MLAT)) u_pu_hi (.clk(mclk), .en(en), .a(in_nu), .b({1'b0, wl[15:8]}), .p(pu_hi));
	am_add #(.W(39)) u_pu_sum (.a({{8{pu_lo[38]}}, pu_lo[38:8]}), .b(pu_hi), .ci(1'b0), .s(pu_sum), .co(pu_sum_co_unused));
	am_mul_us #(.AW(30), .BW(9), .SIGNED(1), .LAT(MLAT)) u_pv_lo (.clk(mclk), .en(en), .a(in_nv), .b({1'b0, hl[7:0]}),  .p(pv_lo));
	am_mul_us #(.AW(30), .BW(9), .SIGNED(1), .LAT(MLAT)) u_pv_hi (.clk(mclk), .en(en), .a(in_nv), .b({1'b0, hl[15:8]}), .p(pv_hi));
	am_add #(.W(39)) u_pv_sum (.a({{8{pv_lo[38]}}, pv_lo[38:8]}), .b(pv_hi), .ci(1'b0), .s(pv_sum), .co(pv_sum_co_unused));
	assign pu_w = unn_m ? {un_u[29], un_u} : pu_sum[38:8];
	assign pv_w = unn_m ? {un_v[29], un_v} : pv_sum[38:8];
	assign pu   = {pu_sum[38:8], pu_sum[7:0], pu_lo[7:0]};
	assign pv   = {pv_sum[38:8], pv_sum[7:0], pv_lo[7:0]};
`else
	am_mul_us #(.AW(30), .BW(17), .SIGNED(1), .LAT(MLAT)) u_pu (.clk(mclk), .en(en), .a(in_nu), .b({1'b0, wl}),
		.p(pu));
	am_mul_us #(.AW(30), .BW(17), .SIGNED(1), .LAT(MLAT)) u_pv (.clk(mclk), .en(en), .a(in_nv), .b({1'b0, hl}),
		.p(pv));
	assign pu_w = unn_m ? {un_u[29], un_u} : pu[46:16];
	assign pv_w = unn_m ? {un_v[29], un_v} : pv[46:16];
`endif
	generate
	if (ENABLE_3D_CUBE) begin : g_mul_3d_cube
`ifdef SYNTH_ASIC
		wire signed [38:0] pw_lo, pw_hi;
		wire [38:0] pw_sum;
		wire pw_sum_co_unused;
		am_mul_us #(.AW(30), .BW(9), .SIGNED(1), .LAT(MLAT)) u_pw_lo (.clk(mclk), .en(en), .a(in_nw), .b({1'b0, dl[7:0]}),  .p(pw_lo));
		am_mul_us #(.AW(30), .BW(9), .SIGNED(1), .LAT(MLAT)) u_pw_hi (.clk(mclk), .en(en), .a(in_nw), .b({1'b0, dl[15:8]}), .p(pw_hi));
		am_add #(.W(39)) u_pw_sum (.a({{8{pw_lo[38]}}, pw_lo[38:8]}), .b(pw_hi), .ci(1'b0), .s(pw_sum), .co(pw_sum_co_unused));
		assign pw_w = pw_sum[38:8];
		assign pw   = {pw_w, pw_sum[7:0], pw_lo[7:0]};
`else
		am_mul_us #(.AW(30), .BW(17), .SIGNED(1), .LAT(MLAT)) u_pw (.clk(mclk), .en(en), .a(in_nw), .b({1'b0, dl}),
			.p(pw));
		assign pw_w = pw[46:16];
`endif
		am_mul_us #(.AW(27), .BW(17), .SIGNED(1), .LAT(MLAT)) u_qu (.clk(mclk), .en(en), .a(in_fcs), .b({1'b0, wl}),
			.p(qu));
		am_mul_us #(.AW(27), .BW(17), .SIGNED(1), .LAT(MLAT)) u_qv (.clk(mclk), .en(en), .a(in_fct), .b({1'b0, wl}),
			.p(qv));
	end else begin : g_no_mul_3d_cube
		assign pw = 47'sd0;
		assign pw_w = 31'sd0;
		assign qu = 44'sd0;
		assign qv = 44'sd0;
	end
	endgenerate

	/* Post-DSP output registers for control and split-mul alignment (when LAT >= 2) */
	(* extract_reset = "no" *) reg signed [30:0] r_s2_pu, r_s2_pv, r_s2_pw;
	(* extract_reset = "no" *) reg signed [27:0] r_s2_qu, r_s2_qv;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [5:0] r_cube_u_b, r_cube_v_b, r_cube_u_b2, r_cube_v_b2;
	always @(posedge clk) begin
		if (en) begin
			r_s2_pu  <= pu_w;
			r_s2_pv  <= pv_w;
			r_s2_pw  <= pw_w;
			r_s2_qu  <= qu[43:16];
			r_s2_qv  <= qv[43:16];
		end
	end
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			r_cube_u_b  <= 6'd0;
			r_cube_v_b  <= 6'd0;
			r_cube_u_b2 <= 6'd0;
			r_cube_v_b2 <= 6'd0;
		end else if (en) begin
			r_cube_u_b  <= {6{r_cube_d2}};
			r_cube_v_b  <= {6{r_cube_d2}};
			r_cube_u_b2 <= r_cube_u_b;
			r_cube_v_b2 <= r_cube_v_b;
		end
	end

	wire signed [30:0] s2_pu    = (LAT >= 2) ? r_s2_pu : pu_w;
	wire signed [30:0] s2_pv    = (LAT >= 2) ? r_s2_pv : pv_w;
	wire signed [30:0] s2_pw    = (LAT >= 2) ? r_s2_pw : pw_w;
	wire signed [27:0] s2_qu    = (LAT >= 2) ? r_s2_qu : qu[43:16];
	wire signed [27:0] s2_qv    = (LAT >= 2) ? r_s2_qv : qv[43:16];
	wire [5:0] s2_cube_u_b = (LAT >= 2) ? r_cube_u_b2 : {6{final_cube}};
	wire [5:0] s2_cube_v_b = (LAT >= 2) ? r_cube_v_b2 : {6{final_cube}};

	wire [30:0] qu_ext  = {{3{s2_qu[27]}}, s2_qu};
	wire [30:0] qv_ext  = {{3{s2_qv[27]}}, s2_qv};

	assign cu[4:0]   = s2_cube_u_b[0] ? qu_ext[4:0]   : s2_pu[4:0];
	assign cu[9:5]   = s2_cube_u_b[1] ? qu_ext[9:5]   : s2_pu[9:5];
	assign cu[14:10] = s2_cube_u_b[2] ? qu_ext[14:10] : s2_pu[14:10];
	assign cu[19:15] = s2_cube_u_b[3] ? qu_ext[19:15] : s2_pu[19:15];
	assign cu[24:20] = s2_cube_u_b[4] ? qu_ext[24:20] : s2_pu[24:20];
	assign cu[30:25] = s2_cube_u_b[5] ? qu_ext[30:25] : s2_pu[30:25];
	assign cv[4:0]   = s2_cube_v_b[0] ? qv_ext[4:0]   : s2_pv[4:0];
	assign cv[9:5]   = s2_cube_v_b[1] ? qv_ext[9:5]   : s2_pv[9:5];
	assign cv[14:10] = s2_cube_v_b[2] ? qv_ext[14:10] : s2_pv[14:10];
	assign cv[19:15] = s2_cube_v_b[3] ? qv_ext[19:15] : s2_pv[19:15];
	assign cv[24:20] = s2_cube_v_b[4] ? qv_ext[24:20] : s2_pv[24:20];
	assign cv[30:25] = s2_cube_v_b[5] ? qv_ext[30:25] : s2_pv[30:25];
	assign cw = s2_pw;

	wire unused_lat0 = (LAT == 0) ? &{1'b0, clk, rst_n, en} : 1'b0;
	wire unused_ok = &{1'b0, pu[14:0], pv[14:0], pw[15:0], qu[15:0], qv[15:0], unused_lat0};
endmodule

`default_nettype wire
