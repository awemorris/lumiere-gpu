/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_ms: the render output's multisample coverage (docs/ghci.md
 * section 12.11), between atg_rop_order and atg_rop_ds: per quad the
 * samples that go on (o_smask, bit 4 l + s: sample s of lane l), the
 * depth of every sample (o_sdepth, at bits 32 (4 l + s)) and the colour
 * (alpha to one).
 *
 * MS_CTRL (0x05E): [3:0] = 2 four samples, else one; [8] alpha to
 * coverage; [9] alpha to one.  i_aux[147:0] = {d_s, zexp, smask}
 * from atg_su_exp (the direct path: every sample of a lane, its depth).
 *   Four samples: smask = i_aux's & the lanes of i_mask & (alpha to
 *   coverage: a mask of COLOR0's alpha: n = the number of 0.125, 0.375,
 *   0.625, 0.875 it reaches; n = 0 none, 1 {0}, 2 {0, 3}, 3 {0, 1, 3},
 *   4 all; NaN and negative alphas none); the depth of sample s of lane l
 *   is the exported depth (zexp) or clamp01(z + d_s) (fadd, RNE, then NaN
 *   and negatives 0, above 1 one), 16 adds one per cycle (24 cycles).
 *   One sample: bit 4 l = i_mask[l] & i_aux[4 l] (& alpha >= 0.5 with alpha
 *   to coverage), the depth i_depth's (no add).
 * Alpha to one sets COLOR0's alpha to 1.0 after alpha to coverage.  Neither
 * applies to the direct path (i_dbg: DEBUG_COLOR later).  A quad whose
 * smask is 0 is dropped.  States: IDLE → (four samples: Z →) OUT → IDLE.
 * CAPS[30]: with DEPTH_CLAMP[1] (0x059, Vulkan's depth clipping in the
 * RX) z + d_s is not clamped to [0, 1]; with DEPTH_CLAMP[0] every
 * sample's depth (exported or not) is clamped to [min(n, f), max(n, f)],
 * n = VIEWPORT z offset (0x055), f = n + z scale (0x054; one fadd when
 * either is written, while the ROP is idle), a NaN to the minimum.  i_aux
 * [148] is the facing, passed on as o_front.
 * Beats (CAPS[30]): a quad comes as one beat per colour attachment; the
 * first (i_aux[150]) gives the coverage, the depths and, for alpha to
 * coverage, the alpha (the lowest attachment exported: attachment 0's
 * when it is); the later beats of the quad keep its o_smask and o_sdepth
 * (dropped with it), and alpha to one applies to every beat.  o_beat =
 * {rt, nocol, first} of i_aux[153:152], [149], [150].
 */

`timescale 1ns / 1ps
`default_nettype none

(* keep_hierarchy = "yes" *)
module atg_rop_ms #(
	parameter ENABLE_MSAA = 1
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	/* From atg_rop_order */
	input wire i_valid,
	output wire i_ready,
	input wire [31:0] i_xy,
	input wire [3:0] i_mask,
	input wire [511:0] i_color,
	input wire [511:0] i_color1,
	input wire [127:0] i_depth,
	input wire i_dbg,
	input wire [154:0] i_aux,	/* {rt[2:0], qlast, qfirst, nocol, front, d_s, zexp, smask} */
	/* To atg_rop_ds */
	output reg o_valid,
	input wire o_ready,
	output reg [31:0] o_xy,
	output reg [15:0] o_smask,
	output reg [511:0] o_color,
	output reg [511:0] o_color1,
	output wire [511:0] o_sdepth,
	output reg o_dbg,
	output reg o_front,
	output reg [4:0] o_beat,	/* {rt[2:0], nocol, first} */
	output wire busy
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	localparam [31:0] ONE = 32'h3F800000;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire rst_sync = !rst_n;
`elsif SYNTH_KINTEX_ULTRASCALE
	(* keep = "true", dont_touch = "true" *) wire rst_sync = !rst_n;
`endif

	(* keep = "true", dont_touch = "true" *) reg [5:0] ms4_rep;
	(* keep = "true", dont_touch = "true" *) reg [5:0] ms2_rep;
	reg a2c, a2one;
	(* keep = "true", dont_touch = "true" *) reg [7:0] a2one_rep;
	reg [1:0] dc;	/* DEPTH_CLAMP */
	(* keep = "true", dont_touch = "true" *) reg [3:0] dc1_rep;
	reg [31:0] vzs, vzo, vzf;	/* VIEWPORT z scale, z offset; f = z offset + z scale */
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] zmin, zmin_b, zmax, zmax_b;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] zmin_d, zmax_d;
	reg [4:0] zt;	/* the fadd's issues of f, by age */
	reg zf_le_r;
	wire vz_we = st_we && (st_idx == GHCI_S_VIEWPORT + 9'd4 || st_idx == GHCI_S_VIEWPORT + 9'd5);
	wire zf_le;
	atg_rop_ms_fle u_fle_vzo (.a(vzo), .b(fa_r), .le(zf_le));

`ifdef SYNTH_KINTEX7
	wire [1:0] zt3_buf;
	wire [7:0] zt4_buf;
	wire [7:0] zf_le_buf;
	wire vzs_we_raw = st_we && (st_idx == GHCI_S_VIEWPORT + 9'd4);
	wire vzo_we_raw = st_we && (st_idx == GHCI_S_VIEWPORT + 9'd5);
	wire [1:0] vzs_we_buf, vzo_we_buf;
	genvar g_zt;
	generate
	for (g_zt = 0; g_zt < 2; g_zt = g_zt + 1) begin : g_buf_zt3
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bzt3 (.I0(zt[3]), .O(zt3_buf[g_zt]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bvzs (.I0(vzs_we_raw), .O(vzs_we_buf[g_zt]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bvzo (.I0(vzo_we_raw), .O(vzo_we_buf[g_zt]));
	end
	for (g_zt = 0; g_zt < 8; g_zt = g_zt + 1) begin : g_buf_zt4
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bzt4 (.I0(zt[4]), .O(zt4_buf[g_zt]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bzl (.I0(zf_le_r), .O(zf_le_buf[g_zt]));
	end
	for (g_zt = 0; g_zt < 2; g_zt = g_zt + 1) begin : g_reg_zbounds
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				vzs[16 * g_zt +: 16] <= 16'd0;
				vzo[16 * g_zt +: 16] <= 16'd0;
				vzf[16 * g_zt +: 16] <= 16'd0;
				zmin[16 * g_zt +: 16] <= 16'd0;
				zmin_b[16 * g_zt +: 16] <= 16'd0;
				zmax[16 * g_zt +: 16] <= ONE[16 * g_zt +: 16];
				zmax_b[16 * g_zt +: 16] <= ONE[16 * g_zt +: 16];
				zmin_d[16 * g_zt +: 16] <= 16'd0;
				zmax_d[16 * g_zt +: 16] <= ONE[16 * g_zt +: 16];
			end else begin
				if (vzs_we_buf[g_zt])
					vzs[16 * g_zt +: 16] <= st_wdata[16 * g_zt +: 16];
				if (vzo_we_buf[g_zt])
					vzo[16 * g_zt +: 16] <= st_wdata[16 * g_zt +: 16];
				if (zt3_buf[g_zt])
					vzf[16 * g_zt +: 16] <= fa_r[16 * g_zt +: 16];
				if (zt4_buf[g_zt]) begin
					zmin[16 * g_zt +: 16] <= zf_le_buf[g_zt] ? vzo[16 * g_zt +: 16] : vzf[16 * g_zt +: 16];
					zmin_b[16 * g_zt +: 16] <= zf_le_buf[g_zt] ? vzo[16 * g_zt +: 16] : vzf[16 * g_zt +: 16];
				end
				if (zt4_buf[2 + g_zt]) begin
					zmax[16 * g_zt +: 16] <= zf_le_buf[2 + g_zt] ? vzf[16 * g_zt +: 16] : vzo[16 * g_zt +: 16];
					zmax_b[16 * g_zt +: 16] <= zf_le_buf[2 + g_zt] ? vzf[16 * g_zt +: 16] : vzo[16 * g_zt +: 16];
				end
				if (zt4_buf[4 + g_zt])
					zmin_d[16 * g_zt +: 16] <= zf_le_buf[4 + g_zt] ? vzo[16 * g_zt +: 16] : vzf[16 * g_zt +: 16];
				if (zt4_buf[6 + g_zt])
					zmax_d[16 * g_zt +: 16] <= zf_le_buf[6 + g_zt] ? vzf[16 * g_zt +: 16] : vzo[16 * g_zt +: 16];
			end
		end
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [1:0] zt3_buf;
	wire [7:0] zt4_buf;
	wire [7:0] zf_le_buf;
	wire vzs_we_raw = st_we && (st_idx == GHCI_S_VIEWPORT + 9'd4);
	wire vzo_we_raw = st_we && (st_idx == GHCI_S_VIEWPORT + 9'd5);
	wire [1:0] vzs_we_buf, vzo_we_buf;
	genvar g_zt;
	generate
	for (g_zt = 0; g_zt < 2; g_zt = g_zt + 1) begin : g_buf_zt3
		assign zt3_buf[g_zt] = zt[3];
		assign vzs_we_buf[g_zt] = vzs_we_raw;
		assign vzo_we_buf[g_zt] = vzo_we_raw;
	end
	for (g_zt = 0; g_zt < 8; g_zt = g_zt + 1) begin : g_buf_zt4
		assign zt4_buf[g_zt] = zt[4];
		assign zf_le_buf[g_zt] = zf_le_r;
	end
	for (g_zt = 0; g_zt < 2; g_zt = g_zt + 1) begin : g_reg_zbounds
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				vzs[16 * g_zt +: 16] <= 16'd0;
				vzo[16 * g_zt +: 16] <= 16'd0;
				vzf[16 * g_zt +: 16] <= 16'd0;
				zmin[16 * g_zt +: 16] <= 16'd0;
				zmin_b[16 * g_zt +: 16] <= 16'd0;
				zmax[16 * g_zt +: 16] <= ONE[16 * g_zt +: 16];
				zmax_b[16 * g_zt +: 16] <= ONE[16 * g_zt +: 16];
				zmin_d[16 * g_zt +: 16] <= 16'd0;
				zmax_d[16 * g_zt +: 16] <= ONE[16 * g_zt +: 16];
			end else begin
				if (vzs_we_buf[g_zt])
					vzs[16 * g_zt +: 16] <= st_wdata[16 * g_zt +: 16];
				if (vzo_we_buf[g_zt])
					vzo[16 * g_zt +: 16] <= st_wdata[16 * g_zt +: 16];
				if (zt3_buf[g_zt])
					vzf[16 * g_zt +: 16] <= fa_r[16 * g_zt +: 16];
				if (zt4_buf[g_zt]) begin
					zmin[16 * g_zt +: 16] <= zf_le_buf[g_zt] ? vzo[16 * g_zt +: 16] : vzf[16 * g_zt +: 16];
					zmin_b[16 * g_zt +: 16] <= zf_le_buf[g_zt] ? vzo[16 * g_zt +: 16] : vzf[16 * g_zt +: 16];
				end
				if (zt4_buf[2 + g_zt]) begin
					zmax[16 * g_zt +: 16] <= zf_le_buf[2 + g_zt] ? vzf[16 * g_zt +: 16] : vzo[16 * g_zt +: 16];
					zmax_b[16 * g_zt +: 16] <= zf_le_buf[2 + g_zt] ? vzf[16 * g_zt +: 16] : vzo[16 * g_zt +: 16];
				end
				if (zt4_buf[4 + g_zt])
					zmin_d[16 * g_zt +: 16] <= zf_le_buf[4 + g_zt] ? vzo[16 * g_zt +: 16] : vzf[16 * g_zt +: 16];
				if (zt4_buf[6 + g_zt])
					zmax_d[16 * g_zt +: 16] <= zf_le_buf[6 + g_zt] ? vzf[16 * g_zt +: 16] : vzo[16 * g_zt +: 16];
			end
		end
	end
	endgenerate
`else
	(* keep = "true", dont_touch = "true" *) reg [3:0] zt3_rep;
	(* keep = "true", dont_touch = "true" *) reg [5:0] zt3_d_rep;
	(* keep = "true", dont_touch = "true" *) reg [15:0] zt4_rep, zf_le_rep;
	wire vzs_we_raw = st_we && (st_idx == GHCI_S_VIEWPORT + 9'd4);
	wire vzo_we_raw = st_we && (st_idx == GHCI_S_VIEWPORT + 9'd5);
	(* keep = "true", dont_touch = "true" *) reg [3:0] vzs_we_r, vzo_we_r;
	reg vz_we_r_a, vz_we_r_b;
	reg [31:0] vz_st_wdata_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			vzs_we_r  <= 4'd0;
			vzo_we_r  <= 4'd0;
			vz_we_r_a <= 1'b0;
			vz_we_r_b <= 1'b0;
		end else begin
			vzs_we_r  <= {4{vzs_we_raw}};
			vzo_we_r  <= {4{vzo_we_raw}};
			vz_we_r_a <= vz_we;
			vz_we_r_b <= vz_we;
		end
	end
	always @(posedge clk) begin
		vz_st_wdata_r <= st_wdata;
	end
	genvar g_zt;
	generate
	for (g_zt = 0; g_zt < 4; g_zt = g_zt + 1) begin : g_reg_zbounds_asic
		always @(posedge clk) begin
			if (vzs_we_r[g_zt])
				vzs[8 * g_zt +: 8] <= vz_st_wdata_r[8 * g_zt +: 8];
			if (vzo_we_r[g_zt])
				vzo[8 * g_zt +: 8] <= vz_st_wdata_r[8 * g_zt +: 8];
			if (zt3_rep[g_zt])
				vzf[8 * g_zt +: 8] <= fa_r[8 * g_zt +: 8];
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				zmin[8 * g_zt +: 8]   <= 8'd0;
				zmin_b[8 * g_zt +: 8] <= 8'd0;
				zmax[8 * g_zt +: 8]   <= ONE[8 * g_zt +: 8];
				zmax_b[8 * g_zt +: 8] <= ONE[8 * g_zt +: 8];
				zmin_d[8 * g_zt +: 8] <= 8'd0;
				zmax_d[8 * g_zt +: 8] <= ONE[8 * g_zt +: 8];
			end else begin
				if (zt4_rep[g_zt]) begin
					zmin[8 * g_zt +: 8]   <= zf_le_rep[g_zt] ? vzo[8 * g_zt +: 8] : vzf[8 * g_zt +: 8];
					zmin_b[8 * g_zt +: 8] <= zf_le_rep[g_zt] ? vzo[8 * g_zt +: 8] : vzf[8 * g_zt +: 8];
				end
				if (zt4_rep[4 + g_zt]) begin
					zmax[8 * g_zt +: 8]   <= zf_le_rep[4 + g_zt] ? vzf[8 * g_zt +: 8] : vzo[8 * g_zt +: 8];
					zmax_b[8 * g_zt +: 8] <= zf_le_rep[4 + g_zt] ? vzf[8 * g_zt +: 8] : vzo[8 * g_zt +: 8];
				end
				if (zt4_rep[8 + g_zt])
					zmin_d[8 * g_zt +: 8] <= zf_le_rep[8 + g_zt] ? vzo[8 * g_zt +: 8] : vzf[8 * g_zt +: 8];
				if (zt4_rep[12 + g_zt])
					zmax_d[8 * g_zt +: 8] <= zf_le_rep[12 + g_zt] ? vzf[8 * g_zt +: 8] : vzo[8 * g_zt +: 8];
			end
		end
	end
	endgenerate
`endif

	(* keep = "true" *) wire we_ms_ctrl_a = st_we && (st_idx == GHCI_S_MS_CTRL);
	(* keep = "true" *) wire we_ms_ctrl_b = st_we && (st_idx == GHCI_S_MS_CTRL);
`ifdef SYNTH_KINTEX7
	wire rst_inv_ms0, rst_inv_ms1;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rims0 (.I0(rst_n), .O(rst_inv_ms0));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rims1 (.I0(rst_n), .O(rst_inv_ms1));
`else
	wire rst_inv_ms0 = !rst_n;
	wire rst_inv_ms1 = !rst_n;
`endif
	always @(posedge clk or posedge rst_inv_ms0)
		if (rst_inv_ms0) begin
			ms4_rep <= 6'd0;
			ms2_rep <= 6'd0;
			a2c <= 1'b0;
			a2one <= 1'b0;
		end else begin
			if (we_ms_ctrl_a) begin
				ms4_rep <= {6{(ENABLE_MSAA != 0) && ((st_wdata[3:0] == 4'd1) || (st_wdata[3:0] == 4'd2))}};
				ms2_rep <= {6{(ENABLE_MSAA != 0) && (st_wdata[3:0] == 4'd1)}};
			end
			if (we_ms_ctrl_b) begin
				a2c <= st_wdata[8];
				a2one <= st_wdata[9];
			end
		end

	always @(posedge clk or posedge rst_inv_ms1)
		if (rst_inv_ms1) begin
			a2one_rep <= 8'd0;
			dc <= 2'd0;
			dc1_rep <= 4'd0;
			zt <= 5'd0;
			zf_le_r <= 1'b0;
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			zt3_rep <= 4'd0;
			zt3_d_rep <= 6'd0;
			zt4_rep <= 16'd0;
			zf_le_rep <= 16'd0;
`endif
`endif
		end else begin
			zt <= {zt[3:0], zf_go};
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			if (zt3_d_rep[0])
				zf_le_r <= zf_le;
			zt3_rep <= {4{zt[2]}};
			zt3_d_rep <= {6{zt[2]}};
			zt4_rep[7:0]  <= {8{zt3_d_rep[0]}};
			zt4_rep[15:8] <= {8{zt3_d_rep[1]}};
			if (zt3_d_rep[2]) zf_le_rep[3:0]   <= {4{zf_le}};
			if (zt3_d_rep[3]) zf_le_rep[7:4]   <= {4{zf_le}};
			if (zt3_d_rep[4]) zf_le_rep[11:8]  <= {4{zf_le}};
			if (zt3_d_rep[5]) zf_le_rep[15:12] <= {4{zf_le}};
`else
			zf_le_r <= zf_le;
`endif
`else
			zf_le_r <= zf_le;
`endif
			if (we_ms_ctrl_b)
				a2one_rep <= {8{st_wdata[9]}};
			if (st_we && st_idx == GHCI_S_DEPTH_CLAMP) begin
				dc <= st_wdata[1:0];
				dc1_rep <= {4{st_wdata[1]}};
			end
		end
	/* f is added the cycle after a write of either word */
	reg zf_prep;
	reg zf_go;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			zf_prep <= 1'b0;
			zf_go <= 1'b0;
		end else begin
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			zf_prep <= vz_we_r_a;
`else
			zf_prep <= vz_we;
`endif
`else
			zf_prep <= vz_we;
`endif
			zf_go <= zf_prep;
		end
	end

	/* Alpha to coverage of one lane (fp32 alpha) - pure LUT, 0 CARRY4s. */
	function [3:0] a2c_mask;
		input [31:0] a;
		input four;
		reg is_nan, pos_ok, hi_ge1, in_band;
		reg [3:0] m4;
		begin
			is_nan = (a[30:23] == 8'hFF) && (a[22:0] != 23'd0);
			pos_ok = !a[31] && !is_nan;
			hi_ge1 = a[30];
			in_band = (a[30:25] == 6'b011111);
			if (hi_ge1)
				m4 = 4'b1111;
			else if (in_band) begin
				if (a[24] && (a[23] || (a[22] && a[21])))
					m4 = 4'b1111;	/* >= 0.875 (32'h3F600000, a[24:21] >= 4'd11) */
				else if (a[24] && (a[23] || a[22] || a[21]))
					m4 = 4'b1011;	/* >= 0.625 (32'h3F200000, a[24:21] >= 4'd9) */
				else if (a[24] || (a[23] && a[22]))
					m4 = 4'b1001;	/* >= 0.375 (32'h3EC00000, a[24:21] >= 4'd6) */
`ifdef MUT_A2C_STEP
				else if (a[24] || a[23])
					m4 = 4'b0001;	/* >= 0.25 (32'h3E800000, a[24:21] >= 4'd4) */
				else
					m4 = 4'b0000;
`else
				else
					m4 = 4'b0001;	/* >= 0.125 (32'h3E000000, a[24:21] >= 4'd0) */
`endif
			end else begin
				m4 = 4'b0000;
			end
			if (!pos_ok)
				a2c_mask = 4'b0000;
			else if (!four)
				a2c_mask = {3'd0, hi_ge1 || (in_band && a[24])};
			else
				a2c_mask = m4;
		end
	endfunction

	/* Registered inputs for S_PREP so S_IDLE has <= 3 LUTs from atg_rop_order */
	reg [15:0] r_smask_in;
	reg [3:0] r_mask;
	reg [15:0] r_a2c_4x;
	reg [3:0] r_a2c_1x;
	wire [15:0] i_a2c_4x_w;
	wire [3:0] i_a2c_1x_w;
	genvar ga;
	generate
	for (ga = 0; ga < 4; ga = ga + 1) begin : g_a2c_in
		wire [3:0] a2c_4 = a2c_mask(i_color[128 * ga + 96 +: 32], 1'b1);
		wire [3:0] a2c_1 = a2c_mask(i_color[128 * ga + 96 +: 32], 1'b0);
		assign i_a2c_4x_w[4 * ga +: 4] = a2c_4;
		assign i_a2c_1x_w[ga] = a2c_1[0];
	end
	endgenerate

	/* The quad's sample mask (evaluated in S_PREP from registered inputs). */
	reg [15:0] sm;
	reg [3:0] am;
	integer l;
	always @(*) begin
		for (l = 0; l < 4; l = l + 1) begin
			am = a2c && !o_dbg ? (ms4_rep[l / 2] ? r_a2c_4x[4 * l +: 4] : {3'b111, r_a2c_1x[l]}) : 4'hF;
			sm[4 * l +: 4] = ms4_rep[l / 2] ? (r_smask_in[4 * l +: 4] & {4{r_mask[l]}} & am & (ms2_rep[l / 2] ? 4'h3 : 4'hF)) :
				{3'd0, r_smask_in[4 * l] & r_mask[l] & am[0]};
		end
	end

	localparam [2:0] S_IDLE = 3'd0, S_Z = 3'd1, S_OUT = 3'd2, S_PREP = 3'd3, S_D1 = 3'd4, S_D1_PRE = 3'd5;
	reg [2:0] st;
	reg [127:0] z;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) reg [127:0] z_d1_lo;
`else
	wire [127:0] z_d1_lo = z;
`endif
	wire [31:0] fa_in_a_w;
	wire [31:0] fa_in_b_w;
	wire fa_sz_ival;
	wire sz_done;

	wire fa_o;
	wire [31:0] fa_r;
	atg_rop_fadd #(.LAT(4)) fadd (.clk(clk), .rst_n(rst_n), .en(1'b1), .i_valid(fa_sz_ival),
		.i_a(fa_in_a_w), .i_b(fa_in_b_w),
		.i_sub(1'b0), .o_valid(fa_o), .o_r(fa_r));

	wire [3:0] d1_cmp_ulo, d1_cmp_uhi;
	wire [4*17-1:0] d1_lo_s1_w, d1_hi_s1_w;
	reg [4*17-1:0] r_d1_lo_s1, r_d1_hi_s1;
	(* equivalent_register_removal = "no" *) reg [7:0] r_d1_ulo;
	(* equivalent_register_removal = "no" *) reg [7:0] r_d1_uhi;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_d1_ulo_asic;
	(* keep = "true", dont_touch = "true" *) reg [15:0] r_d1_uhi_asic;
	wire [127:0] d1c;
	genvar g;
	generate
	for (g = 0; g < 4; g = g + 1) begin : g_d1
		wire [31:0] lo_g = (g == 0) ? zmin : (g == 1) ? zmin_b : zmin_d;
		wire [31:0] hi_g = (g == 0) ? zmax : (g == 1) ? zmax_b : zmax_d;
		atg_rop_ms_fle_s1 u_d1_lo_s1 (.a(z_d1_lo[32 * g +: 32]), .b(lo_g), .s1(d1_lo_s1_w[17 * g +: 17]));
		atg_rop_ms_fle_s1 u_d1_hi_s1 (.a(hi_g), .b(z[32 * g +: 32]), .s1(d1_hi_s1_w[17 * g +: 17]));
		atg_rop_ms_fle_s2 #(.NAN_TRUE(1)) u_d1_lo_s2 (.s1(r_d1_lo_s1[17 * g +: 17]), .le(d1_cmp_ulo[g]));
		atg_rop_ms_fle_s2 #(.NAN_TRUE(0)) u_d1_hi_s2 (.s1(r_d1_hi_s1[17 * g +: 17]), .le(d1_cmp_uhi[g]));
`ifdef SYNTH_KINTEX7
		assign d1c[32 * g +: 16] = r_d1_ulo[2 * g] ? lo_g[15:0] :
			(r_d1_uhi[2 * g] ? hi_g[15:0] : z[32 * g +: 16]);
		assign d1c[32 * g + 16 +: 16] = r_d1_ulo[2 * g + 1] ? lo_g[31:16] :
			(r_d1_uhi[2 * g + 1] ? hi_g[31:16] : z[32 * g + 16 +: 16]);
`elsif SYNTH_KINTEX_ULTRASCALE
		assign d1c[32 * g +: 16] = r_d1_ulo[2 * g] ? lo_g[15:0] :
			(r_d1_uhi[2 * g] ? hi_g[15:0] : z[32 * g +: 16]);
		assign d1c[32 * g + 16 +: 16] = r_d1_ulo[2 * g + 1] ? lo_g[31:16] :
			(r_d1_uhi[2 * g + 1] ? hi_g[31:16] : z[32 * g + 16 +: 16]);
`else
		assign d1c[32 * g +: 8]       = r_d1_ulo_asic[4 * g + 0] ? lo_g[7:0]   : (r_d1_uhi_asic[4 * g + 0] ? hi_g[7:0]   : z[32 * g +: 8]);
		assign d1c[32 * g + 8 +: 8]   = r_d1_ulo_asic[4 * g + 1] ? lo_g[15:8]  : (r_d1_uhi_asic[4 * g + 1] ? hi_g[15:8]  : z[32 * g + 8 +: 8]);
		assign d1c[32 * g + 16 +: 8]  = r_d1_ulo_asic[4 * g + 2] ? lo_g[23:16] : (r_d1_uhi_asic[4 * g + 2] ? hi_g[23:16] : z[32 * g + 16 +: 8]);
		assign d1c[32 * g + 24 +: 8]  = r_d1_ulo_asic[4 * g + 3] ? lo_g[31:24] : (r_d1_uhi_asic[4 * g + 3] ? hi_g[31:24] : z[32 * g + 24 +: 8]);
`endif
	end
	endgenerate

	wire first = i_aux[150];
	reg drop;	/* the quad's first beat had no sample */

	assign i_ready = st == S_IDLE;
	assign busy = st != S_IDLE;

`ifdef SYNTH_KINTEX7
	wire en_idle_only = (st == S_IDLE);
	(* keep = "true", dont_touch = "true" *) wire en_prep_clear_a = (st == S_PREP);
	(* keep = "true", dont_touch = "true" *) wire en_prep_clear_b = (st == S_PREP);
	wire en_prep_clear = en_prep_clear_a;
	wire en_d1_load = (st == S_D1);
	wire [2:0] en_if_mid;
	wire [3:0] en_prep_mid;
	wire [1:0] en_d1_mid;
	wire [17:0] en_zr_buf;
	wire [4:0] en_col_mid;
	wire [65:0] en_col_buf;
	wire [7:0] en_col_alpha_hi;
	wire [7:0] en_col_alpha_hi;
	wire [7:0] a2one_sel_buf;
	genvar g_zds, g_cb;
	generate
	for (g_zds = 0; g_zds < 3; g_zds = g_zds + 1) begin : g_if_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ifm (
			.I0(en_idle_only), .O(en_if_mid[g_zds])
		);
	end
	for (g_zds = 0; g_zds < 4; g_zds = g_zds + 1) begin : g_prep_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pm (.I0(en_prep_clear), .O(en_prep_mid[g_zds]));
	end
	for (g_zds = 0; g_zds < 2; g_zds = g_zds + 1) begin : g_pd_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dm (.I0(en_d1_load), .O(en_d1_mid[g_zds]));
	end
	for (g_zds = 0; g_zds < 13; g_zds = g_zds + 1) begin : g_buf_zr
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bzr (
			.I0(en_if_mid[g_zds / 6]), .O(en_zr_buf[g_zds])
		);
	end
	for (g_zds = 0; g_zds < 8; g_zds = g_zds + 1) begin : g_reg_z
		always @(posedge clk) begin
			if (en_zr_buf[g_zds])
				z[16 * g_zds +: 16] <= i_depth[16 * g_zds +: 16];
		end
	end
	always @(posedge clk) begin
		if (en_zr_buf[8])
			r_a2c_4x[7:0] <= i_a2c_4x_w[7:0];
		if (en_zr_buf[12])
			r_a2c_4x[15:8] <= i_a2c_4x_w[15:8];
		if (en_zr_buf[11])
			r_a2c_1x <= i_a2c_1x_w;
		if (en_zr_buf[9])
			r_smask_in <= i_aux[15:0];
		if (en_zr_buf[10])
			r_mask <= i_mask;
	end

	for (g_zds = 0; g_zds < 5; g_zds = g_zds + 1) begin : g_col_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_cm (
			.I0(en_idle_only), .O(en_col_mid[g_zds])
		);
	end
	for (g_zds = 0; g_zds < 66; g_zds = g_zds + 1) begin : g_col_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_cl (
			.I0(en_col_mid[g_zds / 14]), .O(en_col_buf[g_zds])
		);
	end
	for (g_zds = 0; g_zds < 8; g_zds = g_zds + 1) begin : g_col_ahi
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_cahi (
			.I0(en_col_mid[4]), .O(en_col_alpha_hi[g_zds])
		);
	end
	for (g_zds = 0; g_zds < 8; g_zds = g_zds + 1) begin : g_a2one_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_al (
			.I0(a2one && !i_dbg), .O(a2one_sel_buf[g_zds])
		);
	end
	for (g_zds = 0; g_zds < 32; g_zds = g_zds + 1) begin : g_reg_col
		localparam IS_ALPHA = ((g_zds % 8) == 6) || ((g_zds % 8) == 7);
		localparam ALPHA_IDX = (g_zds / 8) * 2 + ((g_zds % 8) - 6);
		wire [15:0] col_d_in;
		if (IS_ALPHA) begin : g_alpha_d
			for (g_cb = 0; g_cb < 16; g_cb = g_cb + 1) begin : g_ab
				if (ONE[16 * (g_zds % 2) + g_cb]) begin : g_set1
					assign col_d_in[g_cb] = i_color[16 * g_zds + g_cb] || a2one_sel_buf[ALPHA_IDX];
				end else begin : g_clr0
					assign col_d_in[g_cb] = i_color[16 * g_zds + g_cb] && !a2one_sel_buf[ALPHA_IDX];
				end
			end
		end else begin : g_non_alpha_d
			assign col_d_in = i_color[16 * g_zds +: 16];
		end
		if (IS_ALPHA) begin : g_reg_ca
			always @(posedge clk) begin
				if (en_col_buf[g_zds])
					o_color[16 * g_zds +: 8] <= col_d_in[7:0];
				if (en_col_alpha_hi[ALPHA_IDX])
					o_color[16 * g_zds + 8 +: 8] <= col_d_in[15:8];
			end
		end else begin : g_reg_cn
			always @(posedge clk) begin
				if (en_col_buf[g_zds])
					o_color[16 * g_zds +: 16] <= col_d_in;
			end
		end
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync)
				o_color1[16 * g_zds +: 16] <= 16'd0;
			else if (en_col_buf[32 + g_zds])
				o_color1[16 * g_zds +: 16] <= i_color1[16 * g_zds +: 16];
		end
	end
	for (g_zds = 0; g_zds < 2; g_zds = g_zds + 1) begin : g_reg_xy
		always @(posedge clk) begin
			if (en_col_buf[64 + g_zds])
				o_xy[16 * g_zds +: 16] <= i_xy[16 * g_zds +: 16];
		end
	end
	endgenerate
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_d1_ulo <= 8'd0;
			r_d1_uhi <= 8'd0;
			r_d1_lo_s1 <= {4*17{1'b0}};
			r_d1_hi_s1 <= {4*17{1'b0}};
		end else begin
			if (en_prep_mid[2])
				o_smask <= sm;
			if (st == S_D1_PRE) begin
				for (l = 0; l < 4; l = l + 1) begin
					r_d1_ulo[2 * l +: 2] <= {2{dc[0] && d1_cmp_ulo[l]}};
					r_d1_uhi[2 * l +: 2] <= {2{dc[0] && !d1_cmp_ulo[l] && d1_cmp_uhi[l]}};
				end
			end
		end
	end
	generate
	for (g_zds = 0; g_zds < 4; g_zds = g_zds + 1) begin : g_reg_d1s1
		wire en_pm3_lo, en_pm3_hi;
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pm3l (.I0(en_prep_mid[3]), .O(en_pm3_lo));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pm3h (.I0(en_prep_mid[3]), .O(en_pm3_hi));
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				r_d1_lo_s1[17 * g_zds +: 17] <= 17'd0;
				r_d1_hi_s1[17 * g_zds +: 17] <= 17'd0;
			end else begin
				if (en_pm3_lo) r_d1_lo_s1[17 * g_zds +: 17] <= d1_lo_s1_w[17 * g_zds +: 17];
				if (en_pm3_hi) r_d1_hi_s1[17 * g_zds +: 17] <= d1_hi_s1_w[17 * g_zds +: 17];
			end
		end
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire en_idle_only = (st == S_IDLE);
	wire en_prep_clear_a, en_prep_clear_b;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pca (.I0(st == S_PREP), .O(en_prep_clear_a));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pcb (.I0(st == S_PREP), .O(en_prep_clear_b));
	wire en_prep_clear = en_prep_clear_a;
	wire en_d1_load = (st == S_D1);
	wire [2:0] en_if_mid;
	wire [3:0] en_prep_mid;
	wire [1:0] en_d1_mid;
	wire [17:0] en_zr_buf;
	wire [4:0] en_col_mid;
	wire [65:0] en_col_buf;
	wire [7:0] en_col_alpha_hi;
	wire [7:0] a2one_sel_buf;
	genvar g_zds, g_cb;
	generate
	for (g_zds = 0; g_zds < 3; g_zds = g_zds + 1) begin : g_if_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ifm (.I0(en_idle_only), .O(en_if_mid[g_zds]));
	end
	for (g_zds = 0; g_zds < 4; g_zds = g_zds + 1) begin : g_prep_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pm (.I0(en_prep_clear), .O(en_prep_mid[g_zds]));
	end
	for (g_zds = 0; g_zds < 2; g_zds = g_zds + 1) begin : g_pd_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_pdm (.I0(en_d1_load), .O(en_d1_mid[g_zds]));
	end
	for (g_zds = 0; g_zds < 12; g_zds = g_zds + 1) begin : g_buf_zr
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bzr (.I0(en_if_mid[g_zds / 6]), .O(en_zr_buf[g_zds]));
	end
	for (g_zds = 0; g_zds < 8; g_zds = g_zds + 1) begin : g_reg_z
		always @(posedge clk) begin
			if (en_zr_buf[g_zds])
				z[16 * g_zds +: 16] <= i_depth[16 * g_zds +: 16];
		end
	end
	always @(posedge clk) begin
		if (en_zr_buf[8])
			r_a2c_4x <= i_a2c_4x_w;
		if (en_zr_buf[11])
			r_a2c_1x <= i_a2c_1x_w;
		if (en_zr_buf[9])
			r_smask_in <= i_aux[15:0];
		if (en_zr_buf[10])
			r_mask <= i_mask;
	end

	for (g_zds = 0; g_zds < 5; g_zds = g_zds + 1) begin : g_col_mid
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_cm (.I0(en_idle_only), .O(en_col_mid[g_zds]));
	end
	for (g_zds = 0; g_zds < 66; g_zds = g_zds + 1) begin : g_col_leaf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_cl (.I0(en_col_mid[g_zds / 14]), .O(en_col_buf[g_zds]));
	end
	for (g_zds = 0; g_zds < 8; g_zds = g_zds + 1) begin : g_col_alpha_hi
		assign en_col_alpha_hi[g_zds] = en_col_mid[4];
	end
	for (g_zds = 0; g_zds < 8; g_zds = g_zds + 1) begin : g_a2one_leaf
		assign a2one_sel_buf[g_zds] = a2one && !i_dbg;
	end
	for (g_zds = 0; g_zds < 32; g_zds = g_zds + 1) begin : g_reg_col
		localparam IS_ALPHA = ((g_zds % 8) == 6) || ((g_zds % 8) == 7);
		localparam ALPHA_IDX = (g_zds / 8) * 2 + ((g_zds % 8) - 6);
		wire [15:0] col_d_in;
		if (IS_ALPHA) begin : g_alpha_d
			for (g_cb = 0; g_cb < 16; g_cb = g_cb + 1) begin : g_ab
				if (ONE[16 * (g_zds % 2) + g_cb]) begin : g_set1
					assign col_d_in[g_cb] = i_color[16 * g_zds + g_cb] || a2one_sel_buf[ALPHA_IDX];
				end else begin : g_clr0
					assign col_d_in[g_cb] = i_color[16 * g_zds + g_cb] && !a2one_sel_buf[ALPHA_IDX];
				end
			end
		end else begin : g_non_alpha_d
			assign col_d_in = i_color[16 * g_zds +: 16];
		end
		if (IS_ALPHA) begin : g_reg_ca
			always @(posedge clk) begin
				if (en_col_buf[g_zds])
					o_color[16 * g_zds +: 8] <= col_d_in[7:0];
				if (en_col_alpha_hi[ALPHA_IDX])
					o_color[16 * g_zds + 8 +: 8] <= col_d_in[15:8];
			end
		end else begin : g_reg_cn
			always @(posedge clk) begin
				if (en_col_buf[g_zds])
					o_color[16 * g_zds +: 16] <= col_d_in;
			end
		end
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync)
				o_color1[16 * g_zds +: 16] <= 16'd0;
			else if (en_col_buf[32 + g_zds])
				o_color1[16 * g_zds +: 16] <= i_color1[16 * g_zds +: 16];
		end
	end
	for (g_zds = 0; g_zds < 2; g_zds = g_zds + 1) begin : g_reg_xy
		always @(posedge clk) begin
			if (en_col_buf[64 + g_zds])
				o_xy[16 * g_zds +: 16] <= i_xy[16 * g_zds +: 16];
		end
	end
	endgenerate
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_d1_ulo <= 8'd0;
			r_d1_uhi <= 8'd0;
		end else begin
			if (en_prep_mid[2])
				o_smask <= sm;
			if (st == S_D1_PRE) begin
				for (l = 0; l < 4; l = l + 1) begin
					r_d1_ulo[2 * l +: 2] <= {2{dc[0] && d1_cmp_ulo[l]}};
					r_d1_uhi[2 * l +: 2] <= {2{dc[0] && !d1_cmp_ulo[l] && d1_cmp_uhi[l]}};
				end
			end
		end
	end
	generate
	for (g_zds = 0; g_zds < 4; g_zds = g_zds + 1) begin : g_reg_d1s1
		wire en_pm3_lo, en_pm3_hi;
		assign en_pm3_lo = en_prep_mid[3];
		assign en_pm3_hi = en_prep_mid[3];
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				r_d1_lo_s1[17 * g_zds +: 17] <= 17'd0;
				r_d1_hi_s1[17 * g_zds +: 17] <= 17'd0;
			end else begin
				if (en_pm3_lo) r_d1_lo_s1[17 * g_zds +: 17] <= d1_lo_s1_w[17 * g_zds +: 17];
				if (en_pm3_hi) r_d1_hi_s1[17 * g_zds +: 17] <= d1_hi_s1_w[17 * g_zds +: 17];
			end
		end
	end
	endgenerate
`else
	(* keep = "true", dont_touch = "true" *) reg [192:0] is_idle_g;
	(* keep = "true", dont_touch = "true" *) reg [19:0]  is_prep_g;
	(* keep = "true", dont_touch = "true" *) reg [63:0]  is_prep_ms_g;
	(* keep = "true", dont_touch = "true" *) reg [15:0]  is_d1_g;
	(* keep = "true", dont_touch = "true" *) reg [5:0]   is_d1_pre_g;
	(* keep = "true", dont_touch = "true" *) reg [15:0]  is_z_g;
	(* keep = "true", dont_touch = "true" *) reg [15:0]  dp_prep_g, dp_z_g;
	(* keep = "true", dont_touch = "true" *) reg [7:0]   is_z_fa_a_g, is_z_fa_b_g;
	(* keep = "true", dont_touch = "true" *) reg [15:0]  a2one_sel_g;
	wire [12:0] next_idle_w;
	wire [7:0]  next_prep_w;
	wire [3:0]  next_z_w;
	wire zero_sm_w = (sm == 16'd0);

	(* keep = "true", dont_touch = "true" *) reg [7:0] sr_prep;
	(* keep = "true", dont_touch = "true" *) reg [3:0] sr_z;
	(* keep = "true", dont_touch = "true" *) reg [1:0] sr_d1p, sr_d1, sr_out;
	genvar gi_r;
	generate
	for (gi_r = 0; gi_r < 13; gi_r = gi_r + 1) begin : g_st_rep_asic
		(* keep = "true", dont_touch = "true" *) reg sr_idle;
		wire ni_w = (sr_idle && !(i_valid && (first || !drop))) || (sr_prep[gi_r / 2] && zero_sm_w) || (sr_out[gi_r % 2] && o_ready);
		assign next_idle_w[gi_r] = ni_w;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) sr_idle <= 1'b1;
			else        sr_idle <= ni_w;
		end
	end
	for (gi_r = 0; gi_r < 8; gi_r = gi_r + 1) begin : g_st_prep_asic
		wire np_w = g_st_rep_asic[gi_r].sr_idle && i_valid && first;
		assign next_prep_w[gi_r] = np_w;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) sr_prep[gi_r] <= 1'b0;
			else        sr_prep[gi_r] <= np_w;
		end
	end
	for (gi_r = 0; gi_r < 4; gi_r = gi_r + 1) begin : g_st_z_asic
		wire nz_w = (sr_prep[gi_r] && !zero_sm_w && (ENABLE_MSAA != 0) && ms4_rep[3 + (gi_r % 3)]) || (sr_z[gi_r] && !sz_done);
		assign next_z_w[gi_r] = nz_w;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) sr_z[gi_r] <= 1'b0;
			else        sr_z[gi_r] <= nz_w;
		end
	end
	for (gi_r = 0; gi_r < 2; gi_r = gi_r + 1) begin : g_st_rep2_asic
		wire nd1p_w = sr_prep[gi_r] && !zero_sm_w && !(ENABLE_MSAA != 0 && ms4_rep[3 + gi_r]);
		wire nd1_w  = sr_d1p[gi_r];
		wire nout_w = (g_st_rep_asic[gi_r].sr_idle && i_valid && !first && !drop) || sr_d1[gi_r] || (sr_z[gi_r] && sz_done) || (sr_out[gi_r] && !o_ready);
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				sr_d1p[gi_r] <= 1'b0;
				sr_d1[gi_r]  <= 1'b0;
				sr_out[gi_r] <= 1'b0;
			end else begin
				sr_d1p[gi_r] <= nd1p_w;
				sr_d1[gi_r]  <= nd1_w;
				sr_out[gi_r] <= nout_w;
			end
		end
	end
	for (gi_r = 0; gi_r < 193; gi_r = gi_r + 1) begin : g_idle_ff_asic
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) is_idle_g[gi_r] <= 1'b1;
			else        is_idle_g[gi_r] <= next_idle_w[gi_r / 15];
		end
	end
	for (gi_r = 0; gi_r < 20; gi_r = gi_r + 1) begin : g_prep_ff_asic
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) is_prep_g[gi_r] <= 1'b0;
			else        is_prep_g[gi_r] <= next_prep_w[(gi_r * 8) / 20];
		end
	end
	for (gi_r = 0; gi_r < 64; gi_r = gi_r + 1) begin : g_prep_ms_ff_asic
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) is_prep_ms_g[gi_r] <= 1'b0;
			else        is_prep_ms_g[gi_r] <= next_prep_w[gi_r / 8];
		end
	end
	for (gi_r = 0; gi_r < 16; gi_r = gi_r + 1) begin : g_d1z_ff_asic
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				is_d1_g[gi_r]   <= 1'b0;
				is_z_g[gi_r]    <= 1'b0;
				dp_prep_g[gi_r] <= 1'b0;
				dp_z_g[gi_r]    <= 1'b0;
			end else begin
				is_d1_g[gi_r]   <= is_d1_pre_g[gi_r / 8];
				is_z_g[gi_r]    <= next_z_w[gi_r / 4];
				dp_prep_g[gi_r] <= next_prep_w[gi_r / 2];
				dp_z_g[gi_r]    <= next_z_w[gi_r / 4];
			end
		end
	end
	for (gi_r = 0; gi_r < 8; gi_r = gi_r + 1) begin : g_zfa_ff_asic
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				is_z_fa_a_g[gi_r] <= 1'b0;
				is_z_fa_b_g[gi_r] <= 1'b0;
			end else begin
				is_z_fa_a_g[gi_r] <= next_z_w[gi_r / 2];
				is_z_fa_b_g[gi_r] <= next_z_w[gi_r / 2];
			end
		end
	end
`ifdef SYNTH_KINTEX7
	wire rst_inv_ms_d1p;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rimsd1 (.I0(rst_n), .O(rst_inv_ms_d1p));
`else
	wire rst_inv_ms_d1p = !rst_n;
`endif
	always @(posedge clk or posedge rst_inv_ms_d1p) begin
		if (rst_inv_ms_d1p) is_d1_pre_g <= 6'd0;
		else        is_d1_pre_g <= {6{(st == S_PREP) && !zero_sm_w && !(ENABLE_MSAA != 0 && ms4_rep[2])}};
	end

	/* Partitioned datapath flops (<= 8 bits per enable FF, no async reset!) */
	for (gi_r = 0; gi_r < 64; gi_r = gi_r + 1) begin : g_reg_col_asic
		localparam integer LANE_C = gi_r / 16;
		localparam integer BYTE_C = gi_r % 16;
		wire [7:0] col_d;
		if (BYTE_C >= 12) begin : g_col_a
			assign col_d =
				(i_color[8 * gi_r +: 8] & {8{!a2one_sel_g[4 * LANE_C + (BYTE_C - 12)]}}) |
				(ONE[8 * (BYTE_C - 12) +: 8] & {8{a2one_sel_g[4 * LANE_C + (BYTE_C - 12)]}});
		end else begin : g_col_rgb
			assign col_d = i_color[8 * gi_r +: 8];
		end
		always @(posedge clk) begin
			if (is_idle_g[gi_r])
				o_color[8 * gi_r +: 8] <= col_d;
			if (is_idle_g[64 + gi_r])
				o_color1[8 * gi_r +: 8] <= i_color1[8 * gi_r +: 8];
		end
	end
	for (gi_r = 0; gi_r < 4; gi_r = gi_r + 1) begin : g_reg_xy_asic
		always @(posedge clk) begin
			if (is_idle_g[128 + gi_r])
				o_xy[8 * gi_r +: 8] <= i_xy[8 * gi_r +: 8];
		end
	end
	for (gi_r = 0; gi_r < 16; gi_r = gi_r + 1) begin : g_reg_z_asic
		always @(posedge clk) begin
			if (is_idle_g[132 + gi_r]) begin
				z[8 * gi_r +: 8] <= i_depth[8 * gi_r +: 8];
`ifdef SYNTH_KINTEX7
				z_d1_lo[8 * gi_r +: 8] <= i_depth[8 * gi_r +: 8];
`endif
			end
		end
	end
	always @(*) begin : b_a2one_sel_comb
		integer ai;
		for (ai = 0; ai < 16; ai = ai + 1)
			a2one_sel_g[ai] = a2one_rep[ai / 2] && !i_dbg;
	end
	always @(posedge clk) begin
		if (is_idle_g[148]) r_a2c_4x   <= i_a2c_4x_w;
		if (is_idle_g[149]) r_a2c_1x   <= i_a2c_1x_w;
		if (is_idle_g[150]) r_smask_in <= i_aux[15:0];
		if (is_idle_g[151]) r_mask     <= i_mask;
		if (is_prep_g[0])   o_smask    <= sm;
		if (is_d1_pre_g[2]) begin : b_d1_u_asic0
			r_d1_ulo_asic[3:0] <= {4{dc[0] && d1_cmp_ulo[0]}};
			r_d1_ulo_asic[7:4] <= {4{dc[0] && d1_cmp_ulo[1]}};
		end
		if (is_d1_pre_g[3]) begin : b_d1_u_asic1
			r_d1_ulo_asic[11:8]  <= {4{dc[0] && d1_cmp_ulo[2]}};
			r_d1_ulo_asic[15:12] <= {4{dc[0] && d1_cmp_ulo[3]}};
		end
		if (is_d1_pre_g[4]) begin : b_d1_h_asic0
			r_d1_uhi_asic[3:0] <= {4{dc[0] && !d1_cmp_ulo[0] && d1_cmp_uhi[0]}};
			r_d1_uhi_asic[7:4] <= {4{dc[0] && !d1_cmp_ulo[1] && d1_cmp_uhi[1]}};
		end
		if (is_d1_pre_g[5]) begin : b_d1_h_asic1
			r_d1_uhi_asic[11:8]  <= {4{dc[0] && !d1_cmp_ulo[2] && d1_cmp_uhi[2]}};
			r_d1_uhi_asic[15:12] <= {4{dc[0] && !d1_cmp_ulo[3] && d1_cmp_uhi[3]}};
		end
	end
	for (gi_r = 0; gi_r < 16; gi_r = gi_r + 1) begin : g_reg_d1s1_asic
		if (gi_r < 8) begin : g_d1s1_8
			always @(posedge clk) begin
				if (is_prep_g[2 + gi_r])  r_d1_lo_s1[8 * gi_r +: 8] <= d1_lo_s1_w[8 * gi_r +: 8];
				if (is_prep_g[10 + gi_r]) r_d1_hi_s1[8 * gi_r +: 8] <= d1_hi_s1_w[8 * gi_r +: 8];
			end
		end else if (gi_r == 8) begin : g_d1s1_top
			always @(posedge clk) begin
				if (is_prep_g[18]) r_d1_lo_s1[67:64] <= d1_lo_s1_w[67:64];
				if (is_prep_g[19]) r_d1_hi_s1[67:64] <= d1_hi_s1_w[67:64];
			end
		end
	end
	endgenerate
`endif

	(* keep = "true", dont_touch = "true" *) reg [31:0] r_st_prep_ms;
	(* keep = "true", dont_touch = "true" *) wire [3:0] st_prep_nxt = {4{(st == S_IDLE) && i_valid && first}};
	always @(posedge clk) begin
		r_st_prep_ms[7:0]   <= {8{st_prep_nxt[0]}};
		r_st_prep_ms[15:8]  <= {8{st_prep_nxt[1]}};
		r_st_prep_ms[23:16] <= {8{st_prep_nxt[2]}};
		r_st_prep_ms[31:24] <= {8{st_prep_nxt[3]}};
	end

`ifdef SYNTH_KINTEX7
	wire rst_inv_ms_st;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rimsst (.I0(rst_n), .O(rst_inv_ms_st));
`else
	wire rst_inv_ms_st = !rst_n;
`endif
	always @(posedge clk or posedge rst_inv_ms_st) begin
		if (rst_inv_ms_st) begin
			st <= S_IDLE;
			o_valid <= 1'b0;
			o_beat <= 5'd0;
			drop <= 1'b0;
			o_dbg <= 1'b0;
			o_front <= 1'b0;
		end else begin
`ifdef SYNTH_KINTEX7
			case (st)
			S_IDLE:
				if (i_valid && !first) begin
					/* a later beat: the quad's coverage and depths stay */
					o_dbg <= i_dbg;
					o_beat <= {i_aux[154:152], i_aux[149], 1'b0};
					if (!drop) begin
						o_valid <= 1'b1;
						st <= S_OUT;
					end
				end else if (i_valid) begin
					o_dbg <= i_dbg;
					o_front <= i_aux[148];
					o_beat <= {i_aux[154:152], i_aux[149], 1'b1};
					st <= S_PREP;
				end
			S_PREP: begin
				drop <= (sm == 16'd0);
				if (sm == 16'd0)
					st <= S_IDLE;
				else if (ENABLE_MSAA != 0 && ms4_rep[2])
					st <= S_Z;
				else
					st <= S_D1_PRE;
			end
			S_D1_PRE: begin
				st <= S_D1;
			end
			S_D1: begin
				o_valid <= 1'b1;
				st <= S_OUT;
			end
			S_Z: begin
				if (sz_done) begin
					o_valid <= 1'b1;
					st <= S_OUT;
				end
			end
			default:	/* S_OUT */
				if (o_ready) begin
					o_valid <= 1'b0;
					st <= S_IDLE;
				end
			endcase
`elsif SYNTH_KINTEX_ULTRASCALE
			case (st)
			S_IDLE:
				if (i_valid && !first) begin
					/* a later beat: the quad's coverage and depths stay */
					o_dbg <= i_dbg;
					o_beat <= {i_aux[154:152], i_aux[149], 1'b0};
					if (!drop) begin
						o_valid <= 1'b1;
						st <= S_OUT;
					end
				end else if (i_valid) begin
					o_dbg <= i_dbg;
					o_front <= i_aux[148];
					o_beat <= {i_aux[154:152], i_aux[149], 1'b1};
					st <= S_PREP;
				end
			S_PREP: begin
				drop <= (sm == 16'd0);
				if (sm == 16'd0)
					st <= S_IDLE;
				else if (ENABLE_MSAA != 0 && ms4_rep[2])
					st <= S_Z;
				else
					st <= S_D1_PRE;
			end
			S_D1_PRE: begin
				st <= S_D1;
			end
			S_D1: begin
				o_valid <= 1'b1;
				st <= S_OUT;
			end
			S_Z: begin
				if (sz_done) begin
					o_valid <= 1'b1;
					st <= S_OUT;
				end
			end
			default:	/* S_OUT */
				if (o_ready) begin
					o_valid <= 1'b0;
					st <= S_IDLE;
				end
			endcase
`else
			if (g_st_rep_asic[2].sr_idle && i_valid) begin
				o_dbg <= i_dbg;
				o_beat <= {i_aux[154:152], i_aux[149], first};
				if (first)
					o_front <= i_aux[148];
			end
			if (sr_prep[1])
				drop <= (sm == 16'd0);
			if ((g_st_rep_asic[2].sr_idle && i_valid && !first && !drop) || sr_d1[1] || (sr_z[1] && sz_done))
				o_valid <= 1'b1;
			else if (sr_out[1] && o_ready)
				o_valid <= 1'b0;
			st <= S_IDLE;
			if (next_prep_w[0]) st <= S_PREP;
			else if (sr_prep[1] && !zero_sm_w && !(ENABLE_MSAA != 0 && ms4_rep[3])) st <= S_D1_PRE;
			else if (sr_d1p[1]) st <= S_D1;
			else if (next_z_w[0]) st <= S_Z;
			else if ((g_st_rep_asic[2].sr_idle && i_valid && !first && !drop) || sr_d1[1] || (sr_z[1] && sz_done) || (sr_out[1] && !o_ready)) st <= S_OUT;
`endif
		end
	end

	generate
		if (ENABLE_MSAA != 0) begin : g_ms_dp
			reg [4:0] c, c_next;
			reg [3:0] r_co;
			(* keep = "true", dont_touch = "true" *) reg [1:0] r_co_z [0:15];
			(* keep = "true", dont_touch = "true" *) reg [1:0] c_next_a [0:15];
			(* keep = "true", dont_touch = "true" *) reg [1:0] c_next_b [0:15];
			(* keep = "true", dont_touch = "true" *) reg [3:0] r_co_grp [0:3];
			(* keep = "true", dont_touch = "true" *) reg [4:0] c_next_grp [0:3];
			reg fa_sz_ival_r;
			reg [127:0] ds;
			reg [3:0] zexp;
			(* keep = "true", dont_touch = "true" *) reg [3:0] zexp_rep [0:15];
			reg [31:0] zs_pipe;
			reg [3:0] co_pipe;
			reg zs_pipe_en;
			reg [31:0] zs_pipe1b;
			reg [3:0] co_pipe1b;
			reg zs_pipe1b_en;
			reg [16:0] r_zs_lo_s1, r_zs_hi_s1;
			reg [31:0] zs_pipe2;
			(* keep = "true", dont_touch = "true" *) reg [3:0] co_pipe2_rep [0:3];
			reg zs_pipe2_en;
			(* equivalent_register_removal = "no" *) reg [1:0] zs_pipe2_ulo;
			(* equivalent_register_removal = "no" *) reg [1:0] zs_pipe2_uhi;
			(* keep = "true", dont_touch = "true" *) reg [3:0] zs_pipe2_ulo_asic;
			(* keep = "true", dont_touch = "true" *) reg [3:0] zs_pipe2_uhi_asic;
			reg [31:0] r_zs_final;
			(* keep = "true", dont_touch = "true" *) reg [31:0] r_zs_final_a, r_zs_final_b;
			reg [3:0] r_co_final;
			(* keep = "true", dont_touch = "true" *) reg [3:0] r_co_final_rep [0:3];
			reg r_zs_en_final;
			(* keep = "true", dont_touch = "true" *) reg [3:0] zs_pipe2_en_rep;
			(* keep = "true", dont_touch = "true" *) reg [63:0] r_zs_en_final_rep;
			reg [31:0] fa_in_a;
			reg [31:0] fa_in_b;
			reg [511:0] r_sdepth_ms;
			assign o_sdepth = r_sdepth_ms;
			assign fa_in_a_w = fa_in_a;
			assign fa_in_b_w = fa_in_b;
			assign fa_sz_ival = fa_sz_ival_r;
			assign sz_done = (c == 5'd23);

			wire [3:0] r_co_p1;
			wire r_co_p1_co_unused;
			am_add #(.W(4)) u_add_co (.a(r_co), .b(4'd1), .ci(1'b0), .s(r_co_p1), .co(r_co_p1_co_unused));
			wire [3:0] co = r_co;

			wire [4:0] c1_inc;
			wire c1_co_unused;
			am_add #(.W(5)) u_add_c1 (.a(c_next), .b(5'd1), .ci(1'b0), .s(c1_inc), .co(c1_co_unused));
			wire [4:0] c1 = c_next;
`ifdef SYNTH_KINTEX7
			wire [1:0] co_hi_a, co_hi_b, co_hi_c, co_hi_d;
			wire [1:0] c1_hi_a, c1_hi_b, c1_lo_a, c1_lo_b;
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_coh0a (.I0(co[2]), .O(co_hi_a[0]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_coh1a (.I0(co[3]), .O(co_hi_a[1]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_coh0b (.I0(co[2]), .O(co_hi_b[0]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_coh1b (.I0(co[3]), .O(co_hi_b[1]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_coh0c (.I0(co[2]), .O(co_hi_c[0]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_coh1c (.I0(co[3]), .O(co_hi_c[1]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_coh0d (.I0(co[2]), .O(co_hi_d[0]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_coh1d (.I0(co[3]), .O(co_hi_d[1]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_c1h0a (.I0(c1[2]), .O(c1_hi_a[0]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_c1h1a (.I0(c1[3]), .O(c1_hi_a[1]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_c1h0b (.I0(c1[2]), .O(c1_hi_b[0]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_c1h1b (.I0(c1[3]), .O(c1_hi_b[1]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_c1l0a (.I0(c1[0]), .O(c1_lo_a[0]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_c1l1a (.I0(c1[1]), .O(c1_lo_a[1]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_c1l0b (.I0(c1[0]), .O(c1_lo_b[0]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_c1l1b (.I0(c1[1]), .O(c1_lo_b[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
			wire [1:0] co_hi_a, co_hi_b, co_hi_c, co_hi_d;
			wire [1:0] c1_hi_a, c1_hi_b, c1_lo_a, c1_lo_b;
			assign co_hi_a[0] = co[2];
			assign co_hi_a[1] = co[3];
			assign co_hi_b[0] = co[2];
			assign co_hi_b[1] = co[3];
			assign co_hi_c[0] = co[2];
			assign co_hi_c[1] = co[3];
			assign co_hi_d[0] = co[2];
			assign co_hi_d[1] = co[3];
			assign c1_hi_a[0] = c1[2];
			assign c1_hi_a[1] = c1[3];
			assign c1_hi_b[0] = c1[2];
			assign c1_hi_b[1] = c1[3];
			assign c1_lo_a[0] = c1[0];
			assign c1_lo_a[1] = c1[1];
			assign c1_lo_b[0] = c1[0];
			assign c1_lo_b[1] = c1[1];
`else
			wire [1:0] co_hi_a = co[3:2], co_hi_b = co[3:2];
			wire [1:0] c1_hi_a = c1[3:2], c1_hi_b = c1[3:2];
			wire [1:0] c1_lo_a = c1[1:0], c1_lo_b = c1[1:0];
`endif
			(* keep = "true" *) wire fa_m0 = |fa_r[5:0];
			(* keep = "true" *) wire fa_m1 = |fa_r[11:6];
			(* keep = "true" *) wire fa_m2 = |fa_r[17:12];
			(* keep = "true" *) wire fa_m3 = |fa_r[22:18];
			(* keep = "true" *) wire fa_e0 = &fa_r[30:25];
			(* keep = "true" *) wire fa_e24 = &fa_r[24:23];
			(* keep = "true" *) wire fa_e7f = &fa_r[29:24];
			(* keep = "true" *) wire fa_mant_nz = fa_m0 | fa_m1 | fa_m2 | fa_m3;
`ifdef SYNTH_KINTEX7
			(* keep = "true", dont_touch = "true" *) wire zcl_zero_or_gt1_a = fa_r[31] | fa_r[30] | (fa_e7f & fa_r[23] & fa_mant_nz);
			(* keep = "true", dont_touch = "true" *) wire zcl_zero_b = fa_r[31] | (fa_e0 & fa_e24 & fa_mant_nz);
			(* keep = "true", dont_touch = "true" *) wire fa_gt1_b   = fa_r[30] | (fa_e7f & fa_r[23] & fa_mant_nz);
			(* keep = "true" *) wire zexp_sel_a = zexp[co_hi_a];
			(* keep = "true" *) wire zexp_sel_b = zexp[co_hi_b];
			(* keep = "true" *) wire [15:0] z_sel_a = {z[{co_hi_c, 1'b0, 4'b1000} +: 8], z[{co_hi_a, 1'b0, 4'b0000} +: 8]};
			(* keep = "true" *) wire [15:0] z_sel_b = {z[{co_hi_d, 1'b1, 4'b1000} +: 8], z[{co_hi_b, 1'b1, 4'b0000} +: 8]};
			wire [31:0] zs4 = {
				zexp_sel_b ? z_sel_b : (!dc1_rep[1] ? (zcl_zero_b ? 16'd0 : (fa_gt1_b ? ONE[31:16] : fa_r[31:16])) : fa_r[31:16]),
				zexp_sel_a ? z_sel_a : ((!dc1_rep[0] && zcl_zero_or_gt1_a) ? 16'd0 : fa_r[15:0])
			};
`elsif SYNTH_KINTEX_ULTRASCALE
			wire fa_is_nan = fa_e0 & fa_e24 & fa_mant_nz;
			wire fa_gt_one = fa_r[30] | (fa_e7f & fa_r[23] & fa_mant_nz);
			wire zcl_zero_raw = fa_r[31] | fa_is_nan;
			wire [1:0] dc1_buf, zcl_zero_buf, fa_gt1_buf;
			assign dc1_buf[0] = dc[1];
			assign dc1_buf[1] = dc[1];
			assign zcl_zero_buf[0] = zcl_zero_raw;
			assign zcl_zero_buf[1] = zcl_zero_raw;
			assign fa_gt1_buf[0] = fa_gt_one;
			assign fa_gt1_buf[1] = fa_gt_one;
			wire [31:0] zcl = {
				!dc1_buf[1] ? (zcl_zero_buf[1] ? 16'd0 : (fa_gt1_buf[1] ? ONE[31:16] : fa_r[31:16])) : fa_r[31:16],
				!dc1_buf[0] ? (zcl_zero_buf[0] ? 16'd0 : (fa_gt1_buf[0] ? ONE[15:0]  : fa_r[15:0]))  : fa_r[15:0]
			};
			(* keep = "true" *) wire zexp_sel_a = zexp[co_hi_a];
			(* keep = "true" *) wire zexp_sel_b = zexp[co_hi_b];
			(* keep = "true" *) wire [15:0] z_sel_a = {z[{co_hi_c, 1'b0, 4'b1000} +: 8], z[{co_hi_a, 1'b0, 4'b0000} +: 8]};
			(* keep = "true" *) wire [15:0] z_sel_b = {z[{co_hi_d, 1'b1, 4'b1000} +: 8], z[{co_hi_b, 1'b1, 4'b0000} +: 8]};
			wire [31:0] zs4 = {
				zexp_sel_b ? z_sel_b : zcl[31:16],
				zexp_sel_a ? z_sel_a : zcl[15:0]
			};
`else
			wire [2:0] fa_mnz_g;
			assign fa_mnz_g[0] = (fa_r[7:0]   != 8'd0);
			assign fa_mnz_g[1] = (fa_r[15:8]  != 8'd0);
			assign fa_mnz_g[2] = (fa_r[22:16] != 7'd0);
			wire fa_mnz_all = |fa_mnz_g;
			wire fa_e_ff_a = (&fa_r[30:27]) && (&fa_r[26:23]);
			wire fa_e_7f_a = !fa_r[30] && (&fa_r[29:27]) && (&fa_r[26:23]);
			wire fa_is_nan_a = fa_e_ff_a && fa_mnz_all;
			wire fa_gt_one_a = fa_r[30] || (fa_e_7f_a && fa_mnz_all);
			wire zcl_zero_a = fa_r[31] || fa_is_nan_a;
			wire zcl_clamp_lo_w = !dc1_rep[0] && (zcl_zero_a || fa_gt_one_a);
			wire [31:0] zs4;
			genvar gz_c, gz_k;
			for (gz_c = 0; gz_c < 4; gz_c = gz_c + 1) begin : g_zcl_asic
				wire [7:0] zcl_b;
				if (gz_c < 2) begin : g_zcl_b01
					wire clr_b = !dc1_rep[gz_c] && (zcl_zero_a || fa_gt_one_a);
					assign zcl_b = clr_b ? 8'd0 : fa_r[8 * gz_c +: 8];
				end else if (gz_c == 2) begin : g_zcl_b2
					wire g_zero_k = !dc1_rep[2] && zcl_zero_a;
					wire g_gt1_k  = !dc1_rep[2] && fa_gt_one_a;
					assign zcl_b = g_zero_k ? 8'd0 : (g_gt1_k ? ONE[23:16] : fa_r[23:16]);
				end else begin : g_zcl_b3
					wire g_zero_k = !dc1_rep[3] && zcl_zero_a;
					wire g_gt1_k  = !dc1_rep[3] && fa_gt_one_a;
					assign zcl_b = g_zero_k ? 8'd0 : (g_gt1_k ? ONE[31:24] : fa_r[31:24]);
				end
				for (gz_k = 0; gz_k < 4; gz_k = gz_k + 1) begin : g_zs4_2b
					localparam integer ZS_I = 4 * gz_c + gz_k;
					wire [1:0] rco_s = r_co_z[ZS_I];
					assign zs4[2 * ZS_I +: 2] = zexp_rep[ZS_I][rco_s] ? z[{rco_s, 5'd0} + 2 * ZS_I +: 2] : zcl_b[2 * gz_k +: 2];
				end
			end
`endif
			/* 2-stage zclamp: Stage 1 -> r_zs_lo_s1/hi_s1 -> Stage 2 -> zs_pipe2_ulo/uhi -> Stage 3 r_zs_final */
			wire [16:0] zs_lo_s1_w, zs_hi_s1_w;
			wire zs_cmp_ulo, zs_cmp_uhi;
			atg_rop_ms_fle_s1 u_zcl_lo_s1 (.a(zs_pipe), .b(zmin), .s1(zs_lo_s1_w));
			atg_rop_ms_fle_s1 u_zcl_hi_s1 (.a(zmax), .b(zs_pipe), .s1(zs_hi_s1_w));
			atg_rop_ms_fle_s2 #(.NAN_TRUE(1)) u_zcl_lo_s2 (.s1(r_zs_lo_s1), .le(zs_cmp_ulo));
			atg_rop_ms_fle_s2 #(.NAN_TRUE(0)) u_zcl_hi_s2 (.s1(r_zs_hi_s1), .le(zs_cmp_uhi));
`ifdef SYNTH_KINTEX7
			wire [31:0] zs_pipe2_final = {
				zs_pipe2_ulo[1] ? zmin[31:16] : (zs_pipe2_uhi[1] ? zmax[31:16] : zs_pipe2[31:16]),
				zs_pipe2_ulo[0] ? zmin[15:0]  : (zs_pipe2_uhi[0] ? zmax[15:0]  : zs_pipe2[15:0])
			};
`elsif SYNTH_KINTEX_ULTRASCALE
			wire [31:0] zs_pipe2_final = {
				zs_pipe2_ulo[1] ? zmin[31:16] : (zs_pipe2_uhi[1] ? zmax[31:16] : zs_pipe2[31:16]),
				zs_pipe2_ulo[0] ? zmin[15:0]  : (zs_pipe2_uhi[0] ? zmax[15:0]  : zs_pipe2[15:0])
			};
`else
			wire [31:0] zs_pipe2_final = {
				zs_pipe2_ulo_asic[3] ? zmin[31:24] : (zs_pipe2_uhi_asic[3] ? zmax[31:24] : zs_pipe2[31:24]),
				zs_pipe2_ulo_asic[2] ? zmin[23:16] : (zs_pipe2_uhi_asic[2] ? zmax[23:16] : zs_pipe2[23:16]),
				zs_pipe2_ulo_asic[1] ? zmin[15:8]  : (zs_pipe2_uhi_asic[1] ? zmax[15:8]  : zs_pipe2[15:8]),
				zs_pipe2_ulo_asic[0] ? zmin[7:0]   : (zs_pipe2_uhi_asic[0] ? zmax[7:0]   : zs_pipe2[7:0])
			};
`endif

`ifdef SYNTH_KINTEX7
			wire en_sz_raw = (st == S_Z);
			wire en_sz_fa_buf;
			wire [1:0] en_sz_mid;
			wire [8:0] en_ms_buf;
			genvar g_ms;
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_zfa (.I0(en_sz_raw), .O(en_sz_fa_buf));
			for (g_ms = 0; g_ms < 2; g_ms = g_ms + 1) begin : g_sz_mid
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_zm (.I0(en_sz_raw), .O(en_sz_mid[g_ms]));
			end
			for (g_ms = 0; g_ms < 9; g_ms = g_ms + 1) begin : g_buf_ms
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bms (
					.I0(en_if_mid[1]), .O(en_ms_buf[g_ms])
				);
			end
			for (g_ms = 0; g_ms < 8; g_ms = g_ms + 1) begin : g_reg_ds
				always @(posedge clk) begin
					if (en_ms_buf[g_ms])
						ds[16 * g_ms +: 16] <= i_aux[20 + 16 * g_ms +: 16];
				end
			end
			always @(posedge clk) begin
				if (en_ms_buf[8])
					zexp <= i_aux[19:16];
			end

			wire [31:0] fa_sz_a = {z[{c1_hi_b, 1'b1, 4'b0000} +: 16], z[{c1_hi_a, 1'b0, 4'b0000} +: 16]};
			wire [31:0] fa_sz_b = {ds[{c1_lo_b, 1'b1, 4'b0000} +: 16], ds[{c1_lo_a, 1'b0, 4'b0000} +: 16]};
			wire fa_ce_raw = zf_prep || en_if_mid[2] || en_sz_fa_buf;
			for (g_ms = 0; g_ms < 2; g_ms = g_ms + 1) begin : g_reg_fa
				wire fa_ce_a, fa_ce_b, fa_zfp_a, fa_zfp_b, fa_sz_en_a, fa_sz_en_b;
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fca (.I0(fa_ce_raw), .O(fa_ce_a));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fcb (.I0(fa_ce_raw), .O(fa_ce_b));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fpa (.I0(zf_prep),   .O(fa_zfp_a));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fpb (.I0(zf_prep),   .O(fa_zfp_b));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fza (.I0(en_sz_fa_buf), .O(fa_sz_en_a));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_fzb (.I0(en_sz_fa_buf), .O(fa_sz_en_b));
				always @(posedge clk or posedge rst_sync) begin
					if (rst_sync) begin
						fa_in_a[16 * g_ms +: 16] <= 16'd0;
						fa_in_b[16 * g_ms +: 16] <= 16'd0;
					end else begin
						if (fa_ce_a)
							fa_in_a[16 * g_ms +: 16] <= fa_zfp_a ? vzo[16 * g_ms +: 16] :
								(fa_sz_en_a ? fa_sz_a[16 * g_ms +: 16] : i_depth[16 * g_ms +: 16]);
						if (fa_ce_b)
							fa_in_b[16 * g_ms +: 16] <= fa_zfp_b ? vzs[16 * g_ms +: 16] :
								(fa_sz_en_b ? fa_sz_b[16 * g_ms +: 16] : i_aux[20 + 16 * g_ms +: 16]);
					end
				end
			end

			for (g_ms = 0; g_ms < 16; g_ms = g_ms + 1) begin : g_reg_sdepth
				localparam IS_S0 = ((g_ms % 4) == 0);
				localparam LANE_IDX = g_ms / 4;
				(* keep = "true", dont_touch = "true" *) wire w_z_0a = en_sz_mid[g_ms / 8] && r_zs_en_final && (r_co_final == g_ms[3:0]);
				(* keep = "true", dont_touch = "true" *) wire w_z_0b = en_sz_mid[g_ms / 8] && r_zs_en_final && (r_co_final == g_ms[3:0]);
				(* keep = "true", dont_touch = "true" *) wire w_z_1a = en_sz_mid[g_ms / 8] && r_zs_en_final && (r_co_final == g_ms[3:0]);
				(* keep = "true", dont_touch = "true" *) wire w_z_1b = en_sz_mid[g_ms / 8] && r_zs_en_final && (r_co_final == g_ms[3:0]);
				always @(posedge clk) begin
					if (r_st_prep_ms[2 * g_ms])
						r_sdepth_ms[32 * g_ms +: 8] <= 8'd0;
					else if (w_z_0a)
						r_sdepth_ms[32 * g_ms +: 8] <= r_zs_final[7:0];
					else if (IS_S0 && en_d1_mid[g_ms / 8])
						r_sdepth_ms[32 * g_ms +: 8] <= d1c[32 * LANE_IDX +: 8];

					if (r_st_prep_ms[2 * g_ms])
						r_sdepth_ms[32 * g_ms + 8 +: 8] <= 8'd0;
					else if (w_z_0b)
						r_sdepth_ms[32 * g_ms + 8 +: 8] <= r_zs_final[15:8];
					else if (IS_S0 && en_d1_mid[g_ms / 8])
						r_sdepth_ms[32 * g_ms + 8 +: 8] <= d1c[32 * LANE_IDX + 8 +: 8];

					if (r_st_prep_ms[2 * g_ms + 1])
						r_sdepth_ms[32 * g_ms + 16 +: 8] <= 8'd0;
					else if (w_z_1a)
						r_sdepth_ms[32 * g_ms + 16 +: 8] <= r_zs_final[23:16];
					else if (IS_S0 && en_d1_mid[g_ms / 8])
						r_sdepth_ms[32 * g_ms + 16 +: 8] <= d1c[32 * LANE_IDX + 16 +: 8];

					if (r_st_prep_ms[2 * g_ms + 1])
						r_sdepth_ms[32 * g_ms + 24 +: 8] <= 8'd0;
					else if (w_z_1b)
						r_sdepth_ms[32 * g_ms + 24 +: 8] <= r_zs_final[31:24];
					else if (IS_S0 && en_d1_mid[g_ms / 8])
						r_sdepth_ms[32 * g_ms + 24 +: 8] <= d1c[32 * LANE_IDX + 24 +: 8];
				end
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			wire en_sz_raw = (st == S_Z);
			wire en_sz_fa_buf;
			wire [1:0] en_sz_mid;
			wire [8:0] en_ms_buf;
			genvar g_ms;
			assign en_sz_fa_buf = en_sz_raw;
			for (g_ms = 0; g_ms < 2; g_ms = g_ms + 1) begin : g_sz_mid
				assign en_sz_mid[g_ms] = en_sz_raw;
			end
			for (g_ms = 0; g_ms < 9; g_ms = g_ms + 1) begin : g_buf_ms
				assign en_ms_buf[g_ms] = en_if_mid[1];
			end
			for (g_ms = 0; g_ms < 8; g_ms = g_ms + 1) begin : g_reg_ds
				always @(posedge clk) begin
					if (en_ms_buf[g_ms])
						ds[16 * g_ms +: 16] <= i_aux[20 + 16 * g_ms +: 16];
				end
			end
			always @(posedge clk) begin
				if (en_ms_buf[8])
					zexp <= i_aux[19:16];
			end

			wire [31:0] fa_sz_a = {z[{c1_hi_b, 1'b1, 4'b0000} +: 16], z[{c1_hi_a, 1'b0, 4'b0000} +: 16]};
			wire [31:0] fa_sz_b = {ds[{c1_lo_b, 1'b1, 4'b0000} +: 16], ds[{c1_lo_a, 1'b0, 4'b0000} +: 16]};
			wire fa_ce_raw = zf_prep || en_if_mid[2] || en_sz_fa_buf;
			for (g_ms = 0; g_ms < 2; g_ms = g_ms + 1) begin : g_reg_fa
				wire fa_ce_a, fa_ce_b, fa_zfp_a, fa_zfp_b, fa_sz_en_a, fa_sz_en_b;
				assign fa_ce_a = fa_ce_raw;
				assign fa_ce_b = fa_ce_raw;
				assign fa_zfp_a = zf_prep;
				assign fa_zfp_b = zf_prep;
				assign fa_sz_en_a = en_sz_fa_buf;
				assign fa_sz_en_b = en_sz_fa_buf;
				always @(posedge clk or posedge rst_sync) begin
					if (rst_sync) begin
						fa_in_a[16 * g_ms +: 16] <= 16'd0;
						fa_in_b[16 * g_ms +: 16] <= 16'd0;
					end else begin
						if (fa_ce_a)
							fa_in_a[16 * g_ms +: 16] <= fa_zfp_a ? vzo[16 * g_ms +: 16] :
								(fa_sz_en_a ? fa_sz_a[16 * g_ms +: 16] : i_depth[16 * g_ms +: 16]);
						if (fa_ce_b)
							fa_in_b[16 * g_ms +: 16] <= fa_zfp_b ? vzs[16 * g_ms +: 16] :
								(fa_sz_en_b ? fa_sz_b[16 * g_ms +: 16] : i_aux[20 + 16 * g_ms +: 16]);
					end
				end
			end

			for (g_ms = 0; g_ms < 16; g_ms = g_ms + 1) begin : g_reg_sdepth
				localparam IS_S0 = ((g_ms % 4) == 0);
				localparam LANE_IDX = g_ms / 4;
				(* keep = "true" *) wire w_z_hit = en_sz_mid[g_ms / 8] && r_zs_en_final && (r_co_final == g_ms[3:0]);
				wire w_en_raw = w_z_hit || en_prep_mid[g_ms / 8] || (IS_S0 && en_d1_mid[g_ms / 8]);
				wire [1:0] w_en_buf, w_z_buf, w_d1_buf;
				assign w_en_buf[0] = w_en_raw;
				assign w_en_buf[1] = w_en_raw;
				assign w_z_buf[0] = w_z_hit;
				assign w_z_buf[1] = w_z_hit;
				assign w_d1_buf[0] = en_d1_mid[g_ms / 8];
				assign w_d1_buf[1] = en_d1_mid[g_ms / 8];
				always @(posedge clk) begin
					if (w_en_buf[0]) begin
						if (w_z_buf[0])
							r_sdepth_ms[32 * g_ms +: 16] <= r_zs_final[15:0];
						else if (IS_S0 && w_d1_buf[0])
							r_sdepth_ms[32 * g_ms +: 16] <= d1c[32 * LANE_IDX +: 16];
						else
							r_sdepth_ms[32 * g_ms +: 16] <= 16'd0;
					end
					if (w_en_buf[1]) begin
						if (w_z_buf[1])
							r_sdepth_ms[32 * g_ms + 16 +: 16] <= r_zs_final[31:16];
						else if (IS_S0 && w_d1_buf[1])
							r_sdepth_ms[32 * g_ms + 16 +: 16] <= d1c[32 * LANE_IDX + 16 +: 16];
						else
							r_sdepth_ms[32 * g_ms + 16 +: 16] <= 16'd0;
					end
				end
			end
`else
			genvar g_ms, g_mb;
			(* keep = "true", dont_touch = "true" *) reg [7:0] zf_prep_a_rep, zf_prep_b_rep;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					zf_prep_a_rep <= 8'd0;
					zf_prep_b_rep <= 8'd0;
				end else begin
					zf_prep_a_rep <= {8{vz_we_r_a}};
					zf_prep_b_rep <= {8{vz_we_r_b}};
				end
			end
			for (g_ms = 0; g_ms < 16; g_ms = g_ms + 1) begin : g_reg_ds_asic
				always @(posedge clk) begin
					if (is_idle_g[152 + g_ms])
						ds[8 * g_ms +: 8] <= i_aux[20 + 8 * g_ms +: 8];
				end
			end
			always @(posedge clk) begin
				if (is_idle_g[168])
					zexp <= i_aux[19:16];
			end
			for (g_ms = 0; g_ms < 8; g_ms = g_ms + 1) begin : g_zexp_rep_asic
				always @(posedge clk) begin
					if (is_idle_g[185 + g_ms]) begin
						zexp_rep[2 * g_ms]     <= i_aux[19:16];
						zexp_rep[2 * g_ms + 1] <= i_aux[19:16];
					end
				end
			end
			wire [31:0] fa_sz_a, fa_sz_b;
			for (g_ms = 0; g_ms < 16; g_ms = g_ms + 1) begin : g_fa_sz_mux
				assign fa_sz_a[2 * g_ms +: 2] = z[{c_next_a[g_ms], 5'd0} + 2 * g_ms +: 2];
				assign fa_sz_b[2 * g_ms +: 2] = ds[{c_next_b[g_ms], 5'd0} + 2 * g_ms +: 2];
			end
			for (g_ms = 0; g_ms < 8; g_ms = g_ms + 1) begin : g_reg_fa_asic
				always @(posedge clk) begin
					if (zf_prep_a_rep[g_ms])
						fa_in_a[4 * g_ms +: 4] <= vzo[4 * g_ms +: 4];
					else if (is_z_fa_a_g[g_ms])
						fa_in_a[4 * g_ms +: 4] <= fa_sz_a[4 * g_ms +: 4];
					else if (is_idle_g[169 + g_ms])
						fa_in_a[4 * g_ms +: 4] <= i_depth[4 * g_ms +: 4];

					if (zf_prep_b_rep[g_ms])
						fa_in_b[4 * g_ms +: 4] <= vzs[4 * g_ms +: 4];
					else if (is_z_fa_b_g[g_ms])
						fa_in_b[4 * g_ms +: 4] <= fa_sz_b[4 * g_ms +: 4];
					else if (is_idle_g[177 + g_ms])
						fa_in_b[4 * g_ms +: 4] <= i_aux[20 + 4 * g_ms +: 4];
				end
			end
			for (g_ms = 0; g_ms < 16; g_ms = g_ms + 1) begin : g_reg_sdepth_asic
				localparam IS_S0 = ((g_ms % 4) == 0);
				localparam LANE_IDX = g_ms / 4;
				wire [31:0] zs_src = (g_ms < 8) ? r_zs_final_a : r_zs_final_b;
				for (g_mb = 0; g_mb < 4; g_mb = g_mb + 1) begin : g_byte
					wire w_z_hit = is_z_g[g_ms] && r_zs_en_final_rep[4 * g_ms + g_mb] && (r_co_final_rep[g_ms / 4] == g_ms[3:0]);
					always @(posedge clk) begin
						if (w_z_hit)
							r_sdepth_ms[32 * g_ms + 8 * g_mb +: 8] <= zs_src[8 * g_mb +: 8];
						else if (is_prep_ms_g[4 * g_ms + g_mb])
							r_sdepth_ms[32 * g_ms + 8 * g_mb +: 8] <= 8'd0;
						else if (IS_S0 && is_d1_g[4 * LANE_IDX + g_mb])
							r_sdepth_ms[32 * g_ms + 8 * g_mb +: 8] <= d1c[32 * LANE_IDX + 8 * g_mb +: 8];
					end
				end
			end
`endif

			always @(posedge clk) begin
				zs_pipe <= zs4;
				co_pipe <= co;
				zs_pipe1b <= zs_pipe;
				co_pipe1b <= co_pipe;
				r_zs_lo_s1 <= zs_lo_s1_w;
				r_zs_hi_s1 <= zs_hi_s1_w;
				zs_pipe2 <= zs_pipe1b;
				co_pipe2_rep[0] <= co_pipe1b;
				co_pipe2_rep[1] <= co_pipe1b;
				co_pipe2_rep[2] <= co_pipe1b;
				co_pipe2_rep[3] <= co_pipe1b;
				zs_pipe2_ulo <= {2{dc[0] && zs_cmp_ulo}};
				zs_pipe2_uhi <= {2{dc[0] && !zs_cmp_ulo && zs_cmp_uhi}};
				zs_pipe2_ulo_asic <= {4{dc[0] && zs_cmp_ulo}};
				zs_pipe2_uhi_asic <= {4{dc[0] && !zs_cmp_ulo && zs_cmp_uhi}};
				r_zs_final <= zs_pipe2_final;
				r_zs_final_a <= zs_pipe2_final;
				r_zs_final_b <= zs_pipe2_final;
				r_co_final <= co_pipe2_rep[0];
				r_co_final_rep[0] <= co_pipe2_rep[0];
				r_co_final_rep[1] <= co_pipe2_rep[1];
				r_co_final_rep[2] <= co_pipe2_rep[2];
				r_co_final_rep[3] <= co_pipe2_rep[3];
			end

`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			for (g_ms = 0; g_ms < 4; g_ms = g_ms + 1) begin : g_dp_c_grp
				wire [3:0] rco_g_p1;
				wire [4:0] cn_g_p1;
				wire rco_g_co_u, cn_g_co_u;
				am_add #(.W(4)) u_add_rco_g (.a(r_co_grp[g_ms]), .b(4'd1), .ci(1'b0), .s(rco_g_p1), .co(rco_g_co_u));
				am_add #(.W(5)) u_add_cn_g  (.a(c_next_grp[g_ms]), .b(5'd1), .ci(1'b0), .s(cn_g_p1), .co(cn_g_co_u));
				wire unused_cg = &{1'b0, rco_g_co_u, cn_g_co_u};
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						r_co_grp[g_ms]   <= 4'd12;
						c_next_grp[g_ms] <= 5'd1;
					end else if (dp_prep_g[g_ms]) begin
						r_co_grp[g_ms]   <= 4'd12;
						c_next_grp[g_ms] <= 5'd1;
					end else if (dp_z_g[g_ms]) begin
						r_co_grp[g_ms]   <= rco_g_p1;
						c_next_grp[g_ms] <= cn_g_p1;
					end
				end
			end
			for (g_ms = 0; g_ms < 16; g_ms = g_ms + 1) begin : g_dp_c_rep
				always @(posedge clk or negedge rst_n) begin
					if (!rst_n) begin
						r_co_z[g_ms]   <= 2'd3;
						c_next_a[g_ms] <= 2'd0;
						c_next_b[g_ms] <= 2'd1;
					end else if (dp_prep_g[g_ms]) begin
						r_co_z[g_ms]   <= 2'd3;
						c_next_a[g_ms] <= 2'd0;
						c_next_b[g_ms] <= 2'd1;
					end else if (dp_z_g[g_ms]) begin
						r_co_z[g_ms]   <= g_dp_c_grp[g_ms / 4].rco_g_p1[3:2];
						c_next_a[g_ms] <= g_dp_c_grp[g_ms / 4].cn_g_p1[3:2];
						c_next_b[g_ms] <= g_dp_c_grp[g_ms / 4].cn_g_p1[1:0];
					end
				end
			end
`endif
`endif

`ifdef SYNTH_KINTEX7
			wire rst_inv_msc;
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_rimsc (.I0(rst_n), .O(rst_inv_msc));
			wire [3:0] rst_inv_zsen;
			for (g_ms = 0; g_ms < 4; g_ms = g_ms + 1) begin : g_riz
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_riz (.I0(rst_n), .O(rst_inv_zsen[g_ms]));
				always @(posedge clk or posedge rst_inv_zsen[g_ms]) begin
					if (rst_inv_zsen[g_ms])
						r_zs_en_final_rep[16 * g_ms +: 16] <= 16'd0;
					else
						r_zs_en_final_rep[16 * g_ms +: 16] <= {16{zs_pipe2_en_rep[g_ms]}};
				end
			end
`else
			wire rst_inv_msc = !rst_n;
`endif
			integer ml;
			always @(posedge clk or posedge rst_inv_msc) begin
				if (rst_inv_msc) begin
					c <= 5'd0;
					c_next <= 5'd1;
					r_co <= 4'd12;
					fa_sz_ival_r <= 1'b0;
					zs_pipe_en <= 1'b0;
					zs_pipe1b_en <= 1'b0;
					zs_pipe2_en <= 1'b0;
					zs_pipe2_en_rep <= 4'd0;
					r_zs_en_final <= 1'b0;
`ifndef SYNTH_KINTEX7
					r_zs_en_final_rep <= 64'd0;
`endif
				end else begin
`ifdef SYNTH_KINTEX7
					zs_pipe_en <= (st == S_Z) && (c >= 5'd4 && c < 5'd20);
`elsif SYNTH_KINTEX_ULTRASCALE
					zs_pipe_en <= (st == S_Z) && (c >= 5'd4 && c < 5'd20);
`else
					zs_pipe_en <= is_z_g[0] && (c >= 5'd4 && c < 5'd20);
`endif
					zs_pipe1b_en <= zs_pipe_en;
					zs_pipe2_en <= zs_pipe1b_en;
					zs_pipe2_en_rep <= {4{zs_pipe1b_en}};
					r_zs_en_final <= zs_pipe2_en;
`ifndef SYNTH_KINTEX7
					for (ml = 0; ml < 64; ml = ml + 1)
						r_zs_en_final_rep[ml] <= zs_pipe2_en_rep[ml / 16];
`endif

`ifdef SYNTH_KINTEX7
					if (st == S_PREP) begin
						c <= 5'd0;
						r_co <= 4'd12;
					end else if (st == S_Z) begin
						c <= c_next;
						r_co <= r_co_p1;
					end

					if (st == S_PREP) begin
						c_next <= 5'd1;
						fa_sz_ival_r <= (!(sm == 16'd0) && (ENABLE_MSAA != 0 && ms4_rep[0])) || zf_prep;
					end else if (st == S_Z) begin
						c_next <= c1_inc;
						fa_sz_ival_r <= (c_next < 5'd16) || zf_prep;
					end else begin
						fa_sz_ival_r <= zf_prep;
					end
`elsif SYNTH_KINTEX_ULTRASCALE
					if (st == S_PREP) begin
						c <= 5'd0;
						r_co <= 4'd12;
					end else if (st == S_Z) begin
						c <= c_next;
						r_co <= r_co_p1;
					end

					if (st == S_PREP) begin
						c_next <= 5'd1;
						fa_sz_ival_r <= (!(sm == 16'd0) && (ENABLE_MSAA != 0 && ms4_rep[0])) || zf_prep;
					end else if (st == S_Z) begin
						c_next <= c1_inc;
						fa_sz_ival_r <= (c_next < 5'd16) || zf_prep;
					end else begin
						fa_sz_ival_r <= zf_prep;
					end
`else
					if (dp_prep_g[10]) begin
						c <= 5'd0;
						r_co <= 4'd12;
					end else if (dp_z_g[10]) begin
						c <= c_next;
						r_co <= r_co_p1;
					end

					if (is_prep_g[1]) begin
						c_next <= 5'd1;
						fa_sz_ival_r <= (!zero_sm_w && (ENABLE_MSAA != 0 && ms4_rep[0])) || zf_prep;
					end else if (is_z_g[1]) begin
						c_next <= c1_inc;
						fa_sz_ival_r <= (c_next < 5'd16) || zf_prep;
					end else begin
						fa_sz_ival_r <= zf_prep;
					end
`endif
				end
			end

			wire ms_unused_ok = &{1'b0, co_pipe2_rep[0], co_pipe2_rep[1], co_pipe2_rep[2], co_pipe2_rep[3],
				r_co_p1_co_unused, c1_co_unused, zs_pipe2_ulo, zs_pipe2_uhi, r_zs_final, r_co_final, r_zs_en_final,
				r_d1_ulo, r_d1_uhi, c1[4], zf_go,
`ifdef SYNTH_KINTEX_ULTRASCALE
				fa_is_nan, fa_gt_one, zcl_zero_raw,
`endif
				fa_mant_nz, co_hi_a, co_hi_b, c1_hi_a, c1_hi_b, c1_lo_a, c1_lo_b};
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			wire ms_unused_asic_ok = &{1'b0, zcl_clamp_lo_w};
`endif
`endif
		end else begin : g_no_ms_dp
			reg [31:0] fa_in_a;
			reg [31:0] fa_in_b;
			reg [127:0] r_sdepth_s0;
			assign fa_in_a_w = fa_in_a;
			assign fa_in_b_w = fa_in_b;
			assign fa_sz_ival = 1'b0;
			assign sz_done = 1'b1;

			genvar g_s0;
			for (g_s0 = 0; g_s0 < 4; g_s0 = g_s0 + 1) begin : g_s0_out
				assign o_sdepth[128 * g_s0 +: 32] = r_sdepth_s0[32 * g_s0 +: 32];
				assign o_sdepth[128 * g_s0 + 32 +: 96] = 96'd0;
			end

			always @(posedge clk) begin
				if (zf_prep) begin
					fa_in_a <= vzo;
					fa_in_b <= vzs;
				end
			end

`ifdef SYNTH_KINTEX7
			for (g_s0 = 0; g_s0 < 4; g_s0 = g_s0 + 1) begin : g_reg_sdepth_s0
				always @(posedge clk) begin
					if (en_prep_mid[g_s0 / 2])
						r_sdepth_s0[32 * g_s0 +: 32] <= 32'd0;
					else if (en_d1_mid[g_s0 / 2])
						r_sdepth_s0[32 * g_s0 +: 32] <= d1c[32 * g_s0 +: 32];
				end
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			for (g_s0 = 0; g_s0 < 4; g_s0 = g_s0 + 1) begin : g_reg_sdepth_s0
				always @(posedge clk) begin
					if (en_prep_mid[g_s0 / 2])
						r_sdepth_s0[32 * g_s0 +: 32] <= 32'd0;
					else if (en_d1_mid[g_s0 / 2])
						r_sdepth_s0[32 * g_s0 +: 32] <= d1c[32 * g_s0 +: 32];
				end
			end
`else
			for (g_s0 = 0; g_s0 < 16; g_s0 = g_s0 + 1) begin : g_reg_sdepth_s0_asic
				always @(posedge clk) begin
					if (is_prep_ms_g[g_s0])
						r_sdepth_s0[8 * g_s0 +: 8] <= 8'd0;
					else if (is_d1_g[g_s0])
						r_sdepth_s0[8 * g_s0 +: 8] <= d1c[8 * g_s0 +: 8];
				end
			end
`endif
		end
	endgenerate

	wire unused_ok = &{1'b0, st_wdata[31:10], st_wdata[7:4], fa_o};
endmodule

/* Stage 1 of Pure-LUT fp32 <= comparator (4-bit leaves -> 2-level tree, <= 5 cmos3) */
module atg_rop_ms_fle_s1 (
	input wire [31:0] a,
	input wire [31:0] b,
	output wire [16:0] s1
);
	(* keep = "true" *) wire le0_0 = (a[2:0] <= b[2:0]);
	(* keep = "true" *) wire ge0_0 = (a[2:0] >= b[2:0]);
	(* keep = "true" *) wire [6:1] lt0, gt0, eq0;
	genvar i;
	generate
	for (i = 1; i < 6; i = i + 1) begin : g_s0
		wire [3:0] sa = a[4 * i - 1 +: 4];
		wire [3:0] sb = b[4 * i - 1 +: 4];
		assign eq0[i] = (sa == sb);
		assign lt0[i] = (sa < sb);
		assign gt0[i] = (sa > sb);
	end
	endgenerate
	assign eq0[6] = (a[30:23] == b[30:23]);
	assign lt0[6] = (a[30:23] <  b[30:23]);
	assign gt0[6] = (a[30:23] >  b[30:23]);

	(* keep = "true" *) wire a_e0 = (a[30:26] == 5'h1F);
	(* keep = "true" *) wire a_e1 = (a[25:23] == 3'b111);
	(* keep = "true" *) wire a_z0 = (a[30:26] == 5'd0);
	(* keep = "true" *) wire a_z1 = (a[25:23] == 3'd0);
	(* keep = "true" *) wire [3:0] a_mnz;
	assign a_mnz[0] = (a[5:0]   != 6'd0);
	assign a_mnz[1] = (a[11:6]  != 6'd0);
	assign a_mnz[2] = (a[17:12] != 6'd0);
	assign a_mnz[3] = (a[22:18] != 5'd0);

	(* keep = "true" *) wire b_e0 = (b[30:26] == 5'h1F);
	(* keep = "true" *) wire b_e1 = (b[25:23] == 3'b111);
	(* keep = "true" *) wire b_z0 = (b[30:26] == 5'd0);
	(* keep = "true" *) wire b_z1 = (b[25:23] == 3'd0);
	(* keep = "true" *) wire [3:0] b_mnz;
	assign b_mnz[0] = (b[5:0]   != 6'd0);
	assign b_mnz[1] = (b[11:6]  != 6'd0);
	assign b_mnz[2] = (b[17:12] != 6'd0);
	assign b_mnz[3] = (b[22:18] != 5'd0);

	(* keep = "true" *) wire le1_0 = lt0[1] | (eq0[1] & le0_0);
	(* keep = "true" *) wire ge1_0 = gt0[1] | (eq0[1] & ge0_0);
	(* keep = "true" *) wire [2:1] lt1, gt1, eq1;
	assign eq1[1] = eq0[3] & eq0[2];
	assign lt1[1] = lt0[3] | (eq0[3] & lt0[2]);
	assign gt1[1] = gt0[3] | (eq0[3] & gt0[2]);
	assign eq1[2] = eq0[5] & eq0[4];
	assign lt1[2] = lt0[5] | (eq0[5] & lt0[4]);
	assign gt1[2] = gt0[5] | (eq0[5] & gt0[4]);
	(* keep = "true" *) wire eq_top = eq0[6];
	(* keep = "true" *) wire lt_top = lt0[6];
	(* keep = "true" *) wire gt_top = gt0[6];

	(* keep = "true" *) wire a_nan  = a_e0 & a_e1 & (|a_mnz);
	(* keep = "true" *) wire b_nan  = b_e0 & b_e1 & (|b_mnz);
	(* keep = "true" *) wire a_zero = a_z0 & a_z1 & ~(|a_mnz);
	(* keep = "true" *) wire b_zero = b_z0 & b_z1 & ~(|b_mnz);

	assign s1 = {a[31], b[31], a_nan, b_nan, a_zero, b_zero, eq_top, lt_top, gt_top, eq1, lt1, gt1, le1_0, ge1_0};
endmodule

/* Stage 2 of Pure-LUT fp32 <= comparator (<= 2 LUT6 / <= 6 cmos3 levels) */
module atg_rop_ms_fle_s2 #(
	parameter NAN_TRUE = 0
) (
	input wire [16:0] s1,
	output wire le
);
	wire a_sign   = s1[16];
	wire b_sign   = s1[15];
	wire a_nan    = s1[14];
	wire b_nan    = s1[13];
	wire a_zero   = s1[12];
	wire b_zero   = s1[11];
	wire eq_top   = s1[10];
	wire lt_top   = s1[9];
	wire gt_top   = s1[8];
	wire [2:1] eq1 = s1[7:6];
	wire [2:1] lt1 = s1[5:4];
	wire [2:1] gt1 = s1[3:2];
	wire le1_0    = s1[1];
	wire ge1_0    = s1[0];

	(* keep = "true" *) wire le_26_0  = lt1[2] | (eq1[2] & lt1[1]) | (eq1[2] & eq1[1] & le1_0);
	(* keep = "true" *) wire ge_26_0  = gt1[2] | (eq1[2] & gt1[1]) | (eq1[2] & eq1[1] & ge1_0);
	(* keep = "true" *) wire use_le26 = !a_nan && !b_nan && !a_sign && !b_sign && eq_top;
	(* keep = "true" *) wire use_ge26 = !a_nan && !b_nan &&  a_sign &&  b_sign && eq_top;
	(* keep = "true" *) wire force_top = !a_nan && !b_nan && (a_sign ? (b_sign && gt_top) : (!b_sign && lt_top));
	(* keep = "true" *) wire force_sign = (NAN_TRUE != 0 ? a_nan : 1'b0) ||
		(!a_nan && !b_nan && (a_sign ? !b_sign : (b_sign && a_zero && b_zero)));

	assign le = force_sign || force_top || (use_le26 && le_26_0) || (use_ge26 && ge_26_0);
endmodule

/* Combinational wrapper for slow viewport config comparator (3-bit NOR3 leaves -> 9-bit tree, <= 10 cmos3) */
module atg_rop_ms_fle #(
	parameter NAN_TRUE = 0
) (
	input wire [31:0] a,
	input wire [31:0] b,
	output wire le
);
	wire [30:0] d_agt_unused, d_bgt_unused;
	wire a_gt_b, b_gt_a;
	am_sub #(.W(31)) u_agt (.a(b[30:0]), .b(a[30:0]), .bi(1'b0), .d(d_agt_unused), .bo(a_gt_b));
	am_sub #(.W(31)) u_bgt (.a(a[30:0]), .b(b[30:0]), .bi(1'b0), .d(d_bgt_unused), .bo(b_gt_a));
	wire unused_fle_d = &{1'b0, d_agt_unused, d_bgt_unused};

	/* Level 1: 6-input mantissa/exponent reductions */
	(* keep = "true" *) wire a_m0 = |a[5:0];
	(* keep = "true" *) wire a_m1 = |a[11:6];
	(* keep = "true" *) wire a_m2 = |a[17:12];
	(* keep = "true" *) wire a_m3 = |a[22:18];
	(* keep = "true" *) wire b_m0 = |b[5:0];
	(* keep = "true" *) wire b_m1 = |b[11:6];
	(* keep = "true" *) wire b_m2 = |b[17:12];
	(* keep = "true" *) wire b_m3 = |b[22:18];
	(* keep = "true" *) wire a_e0 = &a[30:25];
	(* keep = "true" *) wire a_e24 = &a[24:23];
	(* keep = "true" *) wire b_e0 = &b[30:25];
	(* keep = "true" *) wire b_e24 = &b[24:23];
	(* keep = "true" *) wire a_z0 = |a[5:0];
	(* keep = "true" *) wire a_z1 = |a[11:6];
	(* keep = "true" *) wire a_z2 = |a[17:12];
	(* keep = "true" *) wire a_z3 = |a[23:18];
	(* keep = "true" *) wire a_z4 = |a[30:24];
	(* keep = "true" *) wire b_z0 = |b[5:0];
	(* keep = "true" *) wire b_z1 = |b[11:6];
	(* keep = "true" *) wire b_z2 = |b[17:12];
	(* keep = "true" *) wire b_z3 = |b[23:18];
	(* keep = "true" *) wire b_z4 = |b[30:24];

	/* Level 2: nan and nz in 1 LUT6/LUT5 each (2 LUTs from inputs) */
	(* keep = "true", dont_touch = "true" *) wire a_nan = a_e0 & a_e24 & (a_m0 | a_m1 | a_m2 | a_m3);
	(* keep = "true", dont_touch = "true" *) wire b_nan = b_e0 & b_e24 & (b_m0 | b_m1 | b_m2 | b_m3);
	(* keep = "true", dont_touch = "true" *) wire a_nz  = a_z0 | a_z1 | a_z2 | a_z3 | a_z4;
	(* keep = "true", dont_touch = "true" *) wire b_nz  = b_z0 | b_z1 | b_z2 | b_z3 | b_z4;

	/* Level 3: combine nan + sign-diff non-zero in 1 LUT6 (no CARRY4 output yet) */
	(* keep = "true", dont_touch = "true" *) wire bad_or_s01 = ((NAN_TRUE != 0) ? b_nan : (a_nan | b_nan)) |
		((~a[31]) & b[31] & (a_nz | b_nz));

	/* Level 4: single 6-input LUT (1 post-CARRY4 LUT, <= 4 LUTs total) */
	wire le_core = !(bad_or_s01 | (!(a[31] | b[31]) & a_gt_b) | (a[31] & b[31] & b_gt_a));
	assign le = (NAN_TRUE != 0) ? (a_nan | le_core) : le_core;
endmodule

`default_nettype wire
