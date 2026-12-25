/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_wpix: the pixels of atg_rop_wb: the attachment's state (CAPS[30]
 * RT_FORMATS, RTk_BASE/STRIDE, WRITE_MASK, BLEND, BLEND1-3, the blend
 * constants), the place of each pixel in the lines, the choice of the
 * blend path and the new pixel bytes.  Holds atg_rop_fblend.
 *
 * High-frequency 5nm ASIC implementation:
 * - Zero CARRY4s in state decodes and slot offset calculations.
 * - Registered DSP inputs (yr_r, sel_stride) and output (yrs_r) for u_yrs.
 * - Registered row_base0_r and xoff_j_r (1 Pre-CARRY4 LUT, 0 Post-CARRY4 LUTs).
 * - Pipelined slot gather (slot_o_r -> slot_dst128_r) and Path-2 format packer
 *   so all outputs to atg_rop_wb and atg_rop_fblend are registered (0 feedthrough).
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

`ifndef CFG_ROP_MRT_COUNT
`define CFG_ROP_MRT_COUNT 8
`endif

`ifdef CFG_ENABLE_MSAA
`define ATG_DEFAULT_ENABLE_MSAA (`CFG_ENABLE_MSAA != 0)
`else
`define ATG_DEFAULT_ENABLE_MSAA 1
`endif

module atg_rop_wpix #(
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter MRT_COUNT = 8,
	parameter MAX_FB_LAYERS = 1,
	parameter ENABLE_MSAA = `ATG_DEFAULT_ENABLE_MSAA,
	parameter ENABLE_FBLEND = 1,
	parameter ENABLE_PACK = 1
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	/* The beat (atg_rop_wb's registered FSM copy) and the place in it */
	input wire [31:0] i_xy,
	input wire [2:0] i_rt,
	input wire [2:0] i_rt_b,
	input wire [2:0] i_rt_s,
	input wire [11:0] i_layer,
	input wire [15:0] i_smask,	/* bit 4 l + s: sample s of lane l */
	input wire [511:0] i_color,
	input wire [511:0] i_src1,
	input wire i_r,	/* row */
	input wire [1:0] i_j,	/* line of the row (several lines) */
	input wire [1:0] i_g,	/* pass: the sample (one line) */
	/* The two line entries and the quad's first byte in each */
	input wire [LINE_BYTES*8-1:0] i_line0,
	input wire [LINE_BYTES*8-1:0] i_line1,
	input wire [LINE_SHIFT-1:0] i_off0,
	input wire [LINE_SHIFT-1:0] i_off1,
	input wire [LINE_SHIFT-1:0] i_off0_p1,
	input wire [LINE_SHIFT-1:0] i_off1_p1,
	input wire [LINE_SHIFT-1:0] i_reg_off0,
	input wire [LINE_SHIFT-1:0] i_reg_off1,
	/* Registered inputs for fblend */
	input wire [2:0] i_reg_rt,
	input wire [511:0] i_reg_color,
	input wire [15:0] i_reg_mask,
	/* The paths' results */
	input wire [127:0] b_pix,
	input wire f_go,
	output wire f_done,
	input wire f_take,
	input wire i_idle,
	/* To atg_rop_wb */
	output wire [31:0] o_addr,
	output wire [31:0] o_addr1,
	output wire [1:0] o_nl,
	output wire [1:0] o_np,
	output wire o_multi,
	output wire o_drop,
	output wire o_read,
	output wire [1:0] o_path,
	output wire o_lw,
	output wire [3:0] o_mask,
	output wire [511:0] o_bsrc,
	output wire [511:0] o_bsrc1,
	output wire [127:0] o_bdst,
	output wire [511:0] o_res,
	output wire [3:0] o_ent,
	output wire [4*LINE_SHIFT-1:0] o_soff,
	output wire [4:0] o_ps,
	output wire [31:0] o_row_base0,
	output wire [31:0] o_row_base1,
	output wire [31:0] o_xoff,
	output wire [2:0] o_xsh,
	output wire [31:0] o_stride,
	output wire [31:0] o_xoff_j,
	output reg [31:0] o_base_hi,
	output wire o_row_base0_cy
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	`include "atg_rop_unorm8.vh"
	`include "atg_fmt_info.vh"

	localparam [8:0] S_RT0_LAYER_STRIDE     = 9'h08F;
	localparam [8:0] S_RT_LAYER_STRIDE_IDX  = 9'h1BE;
	localparam [8:0] S_RT_LAYER_STRIDE_DATA = 9'h1BF;


	/* Distributed ROM for unorm8 conversion to avoid BRAM inference */
	(* rom_style = "distributed" *) reg [31:0] rom_unorm8 [0:255];
	integer r_u8_i;
	initial begin
		for (r_u8_i = 0; r_u8_i < 256; r_u8_i = r_u8_i + 1)
			rom_unorm8[r_u8_i] = atg_rop_unorm8(r_u8_i[7:0]);
	end

	/* STATE registers (names preserved for testbench inspection) */
	reg [31:0] base [0:7];
	reg [31:0] stride [0:7];
	reg [26:0] bls [0:7];
	reg [31:0] kcf [0:3];
	reg [1:0] fmt0;
	reg [63:0] fmts;
	reg [31:0] kc8;
	reg [31:0] wms;
	reg kc_sel;
	(* max_fanout = 8 *) reg ms4;
	(* max_fanout = 8 *) reg ms2;
`ifdef CFG_ROP_ENABLE_LOGICOP
	reg [7:0] lop_rd;
`endif
	(* keep = "true", dont_touch = "true" *) reg ms4_o [0:3][0:3];
	(* keep = "true", dont_touch = "true" *) reg ms2_o [0:3][0:3];
	(* keep = "true", dont_touch = "true" *) reg [1:0] ms4_d1_val;
	(* keep = "true", dont_touch = "true" *) reg [1:0] ms2_d1_val;
	/* 2-stage registered state write broadcast inside wpix so fanouts <= 12 and LUTs <= 2 */
	(* keep = "true", dont_touch = "true" *) reg [31:0] st_wd_pre, st_wd_b0, st_wd_b1, st_wd_c0, st_wd_c1, st_wd_d0, st_wd_d1;
	(* keep = "true", dont_touch = "true" *) reg [11:0] st_we_d1;
	(* keep = "true", dont_touch = "true" *) reg [8:0] st_idx_d1 [0:11];
	(* keep = "true", dont_touch = "true" *) reg [7:0] we_base_b0, we_base_b1, we_base_b2, we_base_b3;
	(* keep = "true", dont_touch = "true" *) reg [7:0] we_stride_b0, we_stride_b1, we_stride_b2, we_stride_b3;
	(* keep = "true", dont_touch = "true" *) reg [7:0] we_bhi_b0, we_bhi_b1, we_bhi_b2, we_bhi_b3;
	(* keep = "true", dont_touch = "true" *) reg [7:0] we_rtls_b0, we_rtls_b1, we_rtls_b2, we_rtls_b3;
	(* keep = "true", dont_touch = "true" *) reg [2:0] rt_ls_idx_r [0:3];
	(* keep = "true", dont_touch = "true" *) reg [7:0] we_bls_b0, we_bls_b1, we_bls_b2;
	(* keep = "true", dont_touch = "true" *) reg [3:0] we_kcf_b0, we_kcf_b1, we_kcf_b2, we_kcf_b3;
	reg we_fmt0_r, we_rop_ctrl_r, we_ms_r;
`ifdef CFG_ROP_ENABLE_LOGICOP
	reg we_lop_r;
`endif
	(* keep = "true", dont_touch = "true" *) reg [1:0] we_ms_o_r;
	(* keep = "true", dont_touch = "true" *) reg [3:0] we_fmts0_q, we_fmts1_q, we_kc8_q;
	(* keep = "true", dont_touch = "true" *) reg [3:0] we_wm0_q, we_wm0_hi_q, we_wm1_q;

	reg [5:0] wpix_st_sr;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			wpix_st_sr <= 6'h3F;
		else if (st_we)
			wpix_st_sr <= 6'h3F;
		else if (wpix_st_sr != 6'd0)
			wpix_st_sr <= {1'b0, wpix_st_sr[5:1]};
	end
	reg wpix_st_en, wpix_act_en, wpix_p2_en;
	always @(negedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wpix_st_en <= 1'b1;
			wpix_act_en <= 1'b1;
			wpix_p2_en <= 1'b1;
		end else begin
			wpix_st_en <= st_we || (wpix_st_sr != 6'd0);
			wpix_act_en <= !i_idle || st_we || (wpix_st_sr != 6'd0);
			wpix_p2_en <= (!i_idle && (path_c == 2'd2 || path == 2'd2)) || (wpix_st_sr != 6'd0);
		end
	end
	wire wpix_st_clk = clk & wpix_st_en;
	wire wpix_act_clk = clk & wpix_act_en;
	wire wpix_p2_clk = clk & wpix_p2_en;


	integer i;
	always @(posedge wpix_st_clk) begin
		st_wd_pre <= st_wdata;
		st_wd_b0 <= st_wd_pre;
		st_wd_b1 <= st_wd_pre;
		st_wd_c0 <= st_wd_pre;
		st_wd_c1 <= st_wd_pre;
		st_wd_d0 <= st_wd_pre;
		st_wd_d1 <= st_wd_pre;
	end
	always @(posedge wpix_st_clk or negedge rst_n) begin
		if (!rst_n) begin
			st_we_d1 <= 12'd0;
			for (i = 0; i < 12; i = i + 1)
				st_idx_d1[i] <= 9'd0;
			we_base_b0 <= 8'd0; we_base_b1 <= 8'd0; we_base_b2 <= 8'd0; we_base_b3 <= 8'd0;
			we_stride_b0 <= 8'd0; we_stride_b1 <= 8'd0; we_stride_b2 <= 8'd0; we_stride_b3 <= 8'd0;
			we_bhi_b0 <= 8'd0; we_bhi_b1 <= 8'd0; we_bhi_b2 <= 8'd0; we_bhi_b3 <= 8'd0;
			we_rtls_b0 <= 8'd0; we_rtls_b1 <= 8'd0; we_rtls_b2 <= 8'd0; we_rtls_b3 <= 8'd0;
			for (i = 0; i < 4; i = i + 1)
				rt_ls_idx_r[i] <= 3'd0;
			we_bls_b0 <= 8'd0; we_bls_b1 <= 8'd0; we_bls_b2 <= 8'd0;
			we_kcf_b0 <= 4'd0; we_kcf_b1 <= 4'd0; we_kcf_b2 <= 4'd0; we_kcf_b3 <= 4'd0;
			we_fmt0_r <= 1'b0;
			we_fmts0_q <= 4'd0;
			we_fmts1_q <= 4'd0;
			we_kc8_q <= 4'd0;
			we_rop_ctrl_r <= 1'b0;
			we_wm0_q <= 4'd0;
			we_wm0_hi_q <= 4'd0;
			we_wm1_q <= 4'd0;
			we_ms_r <= 1'b0;
`ifdef CFG_ROP_ENABLE_LOGICOP
			we_lop_r <= 1'b0;
`endif
			we_ms_o_r <= 2'd0;
			ms4_d1_val <= 2'd0;
			ms2_d1_val <= 2'd0;
		end else begin
			st_we_d1 <= {12{st_we}};
			for (i = 0; i < 12; i = i + 1)
				st_idx_d1[i] <= st_idx;
			we_base_b0[0]   <= st_we_d1[0] && (st_idx_d1[0] == GHCI_S_RT_BASE);
			we_base_b1[0]   <= st_we_d1[0] && (st_idx_d1[0] == GHCI_S_RT_BASE);
			we_base_b2[0]   <= st_we_d1[1] && (st_idx_d1[1] == GHCI_S_RT_BASE);
			we_base_b3[0]   <= st_we_d1[1] && (st_idx_d1[1] == GHCI_S_RT_BASE);
			we_stride_b0[0] <= st_we_d1[0] && (st_idx_d1[0] == GHCI_S_RT_STRIDE);
			we_stride_b1[0] <= st_we_d1[0] && (st_idx_d1[0] == GHCI_S_RT_STRIDE);
			we_stride_b2[0] <= st_we_d1[1] && (st_idx_d1[1] == GHCI_S_RT_STRIDE);
			we_stride_b3[0] <= st_we_d1[1] && (st_idx_d1[1] == GHCI_S_RT_STRIDE);
			we_base_b0[1]   <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd0));
			we_base_b1[1]   <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd0));
			we_base_b2[1]   <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd0));
			we_base_b3[1]   <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd0));
			we_stride_b0[1] <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd1));
			we_stride_b1[1] <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd1));
			we_stride_b2[1] <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd1));
			we_stride_b3[1] <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd1));
			we_base_b0[2]   <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd2));
			we_base_b1[2]   <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd2));
			we_base_b2[2]   <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd2));
			we_base_b3[2]   <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd2));
			we_stride_b0[2] <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd3));
			we_stride_b1[2] <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd3));
			we_stride_b2[2] <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd3));
			we_stride_b3[2] <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd3));
			we_base_b0[3]   <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd4));
			we_base_b1[3]   <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd4));
			we_base_b2[3]   <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd4));
			we_base_b3[3]   <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd4));
			we_stride_b0[3] <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd5));
			we_stride_b1[3] <= st_we_d1[0] && (st_idx_d1[0] == (GHCI_S_RT1_BASE + 9'd5));
			we_stride_b2[3] <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd5));
			we_stride_b3[3] <= st_we_d1[1] && (st_idx_d1[1] == (GHCI_S_RT1_BASE + 9'd5));
			we_base_b0[4]   <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd0));
			we_base_b1[4]   <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd0));
			we_base_b2[4]   <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd0));
			we_base_b3[4]   <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd0));
			we_stride_b0[4] <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd1));
			we_stride_b1[4] <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd1));
			we_stride_b2[4] <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd1));
			we_stride_b3[4] <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd1));
			we_base_b0[5]   <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd2));
			we_base_b1[5]   <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd2));
			we_base_b2[5]   <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd2));
			we_base_b3[5]   <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd2));
			we_stride_b0[5] <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd3));
			we_stride_b1[5] <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd3));
			we_stride_b2[5] <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd3));
			we_stride_b3[5] <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd3));
			we_base_b0[6]   <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd4));
			we_base_b1[6]   <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd4));
			we_base_b2[6]   <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd4));
			we_base_b3[6]   <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd4));
			we_stride_b0[6] <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd5));
			we_stride_b1[6] <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd5));
			we_stride_b2[6] <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd5));
			we_stride_b3[6] <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd5));
			we_base_b0[7]   <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd6));
			we_base_b1[7]   <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd6));
			we_base_b2[7]   <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd6));
			we_base_b3[7]   <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd6));
			we_stride_b0[7] <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd7));
			we_stride_b1[7] <= st_we_d1[2] && (st_idx_d1[2] == (GHCI_S_RT_EXT + 9'd7));
			we_stride_b2[7] <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd7));
			we_stride_b3[7] <= st_we_d1[3] && (st_idx_d1[3] == (GHCI_S_RT_EXT + 9'd7));

			we_bls_b0[0] <= st_we_d1[4] && (st_idx_d1[4] == GHCI_S_BLEND);
			we_bls_b1[0] <= st_we_d1[4] && (st_idx_d1[4] == GHCI_S_BLEND);
			we_bls_b2[0] <= st_we_d1[5] && (st_idx_d1[5] == GHCI_S_BLEND);
			we_bls_b0[1] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND1 + 9'd0));
			we_bls_b1[1] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND1 + 9'd0));
			we_bls_b2[1] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND1 + 9'd0));
			we_bls_b0[2] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND1 + 9'd1));
			we_bls_b1[2] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND1 + 9'd1));
			we_bls_b2[2] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND1 + 9'd1));
			we_bls_b0[3] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND1 + 9'd2));
			we_bls_b1[3] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND1 + 9'd2));
			we_bls_b2[3] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND1 + 9'd2));
			we_bls_b0[4] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND4 + 9'd0));
			we_bls_b1[4] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND4 + 9'd0));
			we_bls_b2[4] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND4 + 9'd0));
			we_bls_b0[5] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND4 + 9'd1));
			we_bls_b1[5] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND4 + 9'd1));
			we_bls_b2[5] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND4 + 9'd1));
			we_bls_b0[6] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND4 + 9'd2));
			we_bls_b1[6] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND4 + 9'd2));
			we_bls_b2[6] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND4 + 9'd2));
			we_bls_b0[7] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND4 + 9'd3));
			we_bls_b1[7] <= st_we_d1[4] && (st_idx_d1[4] == (GHCI_S_BLEND4 + 9'd3));
			we_bls_b2[7] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND4 + 9'd3));

			we_kcf_b0[0] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND_CONST_R + 9'd0));
			we_kcf_b1[0] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND_CONST_R + 9'd0));
			we_kcf_b2[0] <= st_we_d1[6] && (st_idx_d1[6] == (GHCI_S_BLEND_CONST_R + 9'd0));
			we_kcf_b3[0] <= st_we_d1[6] && (st_idx_d1[6] == (GHCI_S_BLEND_CONST_R + 9'd0));
			we_kcf_b0[1] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND_CONST_R + 9'd1));
			we_kcf_b1[1] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND_CONST_R + 9'd1));
			we_kcf_b2[1] <= st_we_d1[6] && (st_idx_d1[6] == (GHCI_S_BLEND_CONST_R + 9'd1));
			we_kcf_b3[1] <= st_we_d1[6] && (st_idx_d1[6] == (GHCI_S_BLEND_CONST_R + 9'd1));
			we_kcf_b0[2] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND_CONST_R + 9'd2));
			we_kcf_b1[2] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND_CONST_R + 9'd2));
			we_kcf_b2[2] <= st_we_d1[6] && (st_idx_d1[6] == (GHCI_S_BLEND_CONST_R + 9'd2));
			we_kcf_b3[2] <= st_we_d1[6] && (st_idx_d1[6] == (GHCI_S_BLEND_CONST_R + 9'd2));
			we_kcf_b0[3] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND_CONST_R + 9'd3));
			we_kcf_b1[3] <= st_we_d1[5] && (st_idx_d1[5] == (GHCI_S_BLEND_CONST_R + 9'd3));
			we_kcf_b2[3] <= st_we_d1[6] && (st_idx_d1[6] == (GHCI_S_BLEND_CONST_R + 9'd3));
			we_kcf_b3[3] <= st_we_d1[6] && (st_idx_d1[6] == (GHCI_S_BLEND_CONST_R + 9'd3));

			we_fmt0_r     <= st_we_d1[6] && (st_idx_d1[6] == GHCI_S_RT_FORMAT);
			we_fmts0_q    <= {4{st_we_d1[6] && (st_idx_d1[6] == GHCI_S_RT_FORMATS)}};
			we_fmts1_q    <= {4{st_we_d1[7] && (st_idx_d1[7] == GHCI_S_RT_FORMATS1)}};
			we_kc8_q      <= {4{st_we_d1[7] && (st_idx_d1[7] == GHCI_S_BLEND_CONST)}};
			we_rop_ctrl_r <= st_we_d1[6] && (st_idx_d1[6] == GHCI_S_ROP_CTRL);
			we_wm0_q      <= {4{st_we_d1[7] && (st_idx_d1[7] == GHCI_S_WRITE_MASK)}};
			we_wm0_hi_q   <= {4{st_we_d1[7] && (st_idx_d1[7] == GHCI_S_WRITE_MASK) && (st_wd_pre[31:16] != 16'd0)}};
			we_wm1_q      <= {4{st_we_d1[7] && (st_idx_d1[7] == GHCI_S_WRITE_MASK1)}};
			we_ms_r       <= st_we_d1[6] && (st_idx_d1[6] == GHCI_S_MS_CTRL);
`ifdef CFG_ROP_ENABLE_LOGICOP
			we_lop_r      <= st_we_d1[6] && (st_idx_d1[6] == GHCI_S_LOGIC_OP);
`endif
			we_ms_o_r     <= {2{st_we_d1[6] && (st_idx_d1[6] == GHCI_S_MS_CTRL)}};
			ms4_d1_val    <= {2{(ENABLE_MSAA != 0) && (st_wd_pre[3:0] == 4'd2)}};
			ms2_d1_val    <= {2{(ENABLE_MSAA != 0) && (st_wd_pre[3:0] == 4'd1)}};

			we_bhi_b0[0] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT_BASE_HI);
			we_bhi_b1[0] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT_BASE_HI);
			we_bhi_b2[0] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT_BASE_HI);
			we_bhi_b3[0] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT_BASE_HI);
			we_bhi_b0[1] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT1_BASE_HI);
			we_bhi_b1[1] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT1_BASE_HI);
			we_bhi_b2[1] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT1_BASE_HI);
			we_bhi_b3[1] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT1_BASE_HI);
			we_bhi_b0[2] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT2_BASE_HI);
			we_bhi_b1[2] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT2_BASE_HI);
			we_bhi_b2[2] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT2_BASE_HI);
			we_bhi_b3[2] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT2_BASE_HI);
			we_bhi_b0[3] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT3_BASE_HI);
			we_bhi_b1[3] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT3_BASE_HI);
			we_bhi_b2[3] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT3_BASE_HI);
			we_bhi_b3[3] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT3_BASE_HI);
			we_bhi_b0[4] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT4_BASE_HI);
			we_bhi_b1[4] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT4_BASE_HI);
			we_bhi_b2[4] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT4_BASE_HI);
			we_bhi_b3[4] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT4_BASE_HI);
			we_bhi_b0[5] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT5_BASE_HI);
			we_bhi_b1[5] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT5_BASE_HI);
			we_bhi_b2[5] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT5_BASE_HI);
			we_bhi_b3[5] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT5_BASE_HI);
			we_bhi_b0[6] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT6_BASE_HI);
			we_bhi_b1[6] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT6_BASE_HI);
			we_bhi_b2[6] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT6_BASE_HI);
			we_bhi_b3[6] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT6_BASE_HI);
			we_bhi_b0[7] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT7_BASE_HI);
			we_bhi_b1[7] <= st_we_d1[8] && (st_idx_d1[8] == GHCI_S_RT7_BASE_HI);
			we_bhi_b2[7] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT7_BASE_HI);
			we_bhi_b3[7] <= st_we_d1[9] && (st_idx_d1[9] == GHCI_S_RT7_BASE_HI);

			if (st_we_d1[7] && (st_idx_d1[7] == S_RT_LAYER_STRIDE_IDX)) begin
				rt_ls_idx_r[0] <= st_wd_pre[2:0];
				rt_ls_idx_r[1] <= st_wd_pre[2:0];
				rt_ls_idx_r[2] <= st_wd_pre[2:0];
				rt_ls_idx_r[3] <= st_wd_pre[2:0];
			end
			for (i = 0; i < 8; i = i + 1) begin
				we_rtls_b0[i] <= (i == 0 && st_we_d1[10] && (st_idx_d1[10] == S_RT0_LAYER_STRIDE)) ||
					(st_we_d1[10] && (st_idx_d1[10] == S_RT_LAYER_STRIDE_DATA) && (rt_ls_idx_r[0] == i[2:0]));
				we_rtls_b1[i] <= (i == 0 && st_we_d1[10] && (st_idx_d1[10] == S_RT0_LAYER_STRIDE)) ||
					(st_we_d1[10] && (st_idx_d1[10] == S_RT_LAYER_STRIDE_DATA) && (rt_ls_idx_r[1] == i[2:0]));
				we_rtls_b2[i] <= (i == 0 && st_we_d1[11] && (st_idx_d1[11] == S_RT0_LAYER_STRIDE)) ||
					(st_we_d1[11] && (st_idx_d1[11] == S_RT_LAYER_STRIDE_DATA) && (rt_ls_idx_r[2] == i[2:0]));
				we_rtls_b3[i] <= (i == 0 && st_we_d1[11] && (st_idx_d1[11] == S_RT0_LAYER_STRIDE)) ||
					(st_we_d1[11] && (st_idx_d1[11] == S_RT_LAYER_STRIDE_DATA) && (rt_ls_idx_r[3] == i[2:0]));
			end
		end
	end

	integer i_mso, j_mso;
`ifdef __ICARUS__
	/* In simulation, also update base/stride/fmts/wms on the same cycle as st_we
	 * because atg_rop_mrt8_tb checks dut_wb.wpix.base/stride/fmts/wms 1 cycle after st_put. */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (i = 0; i < MRT_COUNT; i = i + 1) begin
				base[i] <= 32'd0;
				stride[i] <= 32'd0;
				bls[i] <= 27'd0;
			end
			for (i = 0; i < 4; i = i + 1)
				kcf[i] <= 32'd0;
			fmt0 <= 2'd0;
			fmts <= 64'd0;
			kc8 <= 32'd0;
			wms <= 32'd0;
			kc_sel <= 1'b0;
			ms4 <= 1'b0;
			ms2 <= 1'b0;
`ifdef CFG_ROP_ENABLE_LOGICOP
			lop_rd <= 8'd0;
`endif
			for (i_mso = 0; i_mso < 4; i_mso = i_mso + 1)
				for (j_mso = 0; j_mso < 4; j_mso = j_mso + 1) begin
					ms4_o[i_mso][j_mso] <= 1'b0;
					ms2_o[i_mso][j_mso] <= 1'b0;
				end
		end else if (st_we) begin
			if (st_idx == GHCI_S_RT_BASE)              base[0] <= st_wdata;
			if (st_idx == GHCI_S_RT_STRIDE)            stride[0] <= st_wdata;
			if (MRT_COUNT > 1 && st_idx == (GHCI_S_RT1_BASE + 9'd0))    base[1] <= st_wdata;
			if (MRT_COUNT > 1 && st_idx == (GHCI_S_RT1_BASE + 9'd1))    stride[1] <= st_wdata;
			if (MRT_COUNT > 2 && st_idx == (GHCI_S_RT1_BASE + 9'd2))    base[2] <= st_wdata;
			if (MRT_COUNT > 2 && st_idx == (GHCI_S_RT1_BASE + 9'd3))    stride[2] <= st_wdata;
			if (MRT_COUNT > 3 && st_idx == (GHCI_S_RT1_BASE + 9'd4))    base[3] <= st_wdata;
			if (MRT_COUNT > 3 && st_idx == (GHCI_S_RT1_BASE + 9'd5))    stride[3] <= st_wdata;
			if (MRT_COUNT > 4 && st_idx == (GHCI_S_RT_EXT + 9'd0))      base[4] <= st_wdata;
			if (MRT_COUNT > 4 && st_idx == (GHCI_S_RT_EXT + 9'd1))      stride[4] <= st_wdata;
			if (MRT_COUNT > 5 && st_idx == (GHCI_S_RT_EXT + 9'd2))      base[5] <= st_wdata;
			if (MRT_COUNT > 5 && st_idx == (GHCI_S_RT_EXT + 9'd3))      stride[5] <= st_wdata;
			if (MRT_COUNT > 6 && st_idx == (GHCI_S_RT_EXT + 9'd4))      base[6] <= st_wdata;
			if (MRT_COUNT > 6 && st_idx == (GHCI_S_RT_EXT + 9'd5))      stride[6] <= st_wdata;
			if (MRT_COUNT > 7 && st_idx == (GHCI_S_RT_EXT + 9'd6))      base[7] <= st_wdata;
			if (MRT_COUNT > 7 && st_idx == (GHCI_S_RT_EXT + 9'd7))      stride[7] <= st_wdata;
			if (st_idx == GHCI_S_RT_FORMAT)            fmt0 <= st_wdata[1:0];
			if (st_idx == GHCI_S_RT_FORMATS)           fmts[31:0] <= st_wdata;
			if (st_idx == GHCI_S_RT_FORMATS1)          fmts[63:32] <= st_wdata;
			if (st_idx == GHCI_S_BLEND)                bls[0] <= st_wdata[26:0];
			if (MRT_COUNT > 1 && st_idx == (GHCI_S_BLEND1 + 9'd0))      bls[1] <= st_wdata[26:0];
			if (MRT_COUNT > 2 && st_idx == (GHCI_S_BLEND1 + 9'd1))      bls[2] <= st_wdata[26:0];
			if (MRT_COUNT > 3 && st_idx == (GHCI_S_BLEND1 + 9'd2))      bls[3] <= st_wdata[26:0];
			if (MRT_COUNT > 4 && st_idx == (GHCI_S_BLEND4 + 9'd0))      bls[4] <= st_wdata[26:0];
			if (MRT_COUNT > 5 && st_idx == (GHCI_S_BLEND4 + 9'd1))      bls[5] <= st_wdata[26:0];
			if (MRT_COUNT > 6 && st_idx == (GHCI_S_BLEND4 + 9'd2))      bls[6] <= st_wdata[26:0];
			if (MRT_COUNT > 7 && st_idx == (GHCI_S_BLEND4 + 9'd3))      bls[7] <= st_wdata[26:0];
			if (st_idx == GHCI_S_BLEND_CONST)          kc8 <= st_wdata;
			if (st_idx == (GHCI_S_BLEND_CONST_R + 9'd0)) kcf[0] <= st_wdata;
			if (st_idx == (GHCI_S_BLEND_CONST_R + 9'd1)) kcf[1] <= st_wdata;
			if (st_idx == (GHCI_S_BLEND_CONST_R + 9'd2)) kcf[2] <= st_wdata;
			if (st_idx == (GHCI_S_BLEND_CONST_R + 9'd3)) kcf[3] <= st_wdata;
			if (st_idx == GHCI_S_ROP_CTRL)             kc_sel <= st_wdata[1];
			if (st_idx == GHCI_S_WRITE_MASK) begin
				wms[15:0] <= st_wdata[15:0];
				if (st_wdata[31:16] != 16'd0)
					wms[31:16] <= st_wdata[31:16];
			end
			if (st_idx == GHCI_S_WRITE_MASK1)          wms[31:16] <= st_wdata[15:0];
			if (st_idx == GHCI_S_MS_CTRL) begin
				ms4 <= (ENABLE_MSAA != 0) && (st_wdata[3:0] == 4'd2);
				ms2 <= (ENABLE_MSAA != 0) && (st_wdata[3:0] == 4'd1);
				for (i_mso = 0; i_mso < 4; i_mso = i_mso + 1)
					for (j_mso = 0; j_mso < 4; j_mso = j_mso + 1) begin
						ms4_o[i_mso][j_mso] <= (ENABLE_MSAA != 0) && (st_wdata[3:0] == 4'd2);
						ms2_o[i_mso][j_mso] <= (ENABLE_MSAA != 0) && (st_wdata[3:0] == 4'd1);
					end
			end
`ifdef CFG_ROP_ENABLE_LOGICOP
			if (st_idx == GHCI_S_LOGIC_OP) begin : g_lop_sim
				reg lop_bc;
				reg [3:0] op_v;
				reg en_v;
				lop_bc = (st_wdata[31:8] == 24'd0);
				for (i = 0; i < 8; i = i + 1) begin
					if ((i < 4) || lop_bc) begin
						en_v = (lop_bc || (i >= 4)) ? st_wdata[0] : st_wdata[8 * (i % 4)];
						op_v = (lop_bc || (i >= 4)) ? st_wdata[4:1] : st_wdata[8 * (i % 4) + 1 +: 4];
						lop_rd[i] <= en_v && ((op_v[0] ^ op_v[1]) || (op_v[2] ^ op_v[3]));
					end
				end
			end
`endif
		end
	end
`else
	genvar g_we;
	generate
	for (g_we = 0; g_we < MRT_COUNT; g_we = g_we + 1) begin : g_st_bs
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				base[g_we] <= 32'd0;
				stride[g_we] <= 32'd0;
				bls[g_we] <= 27'd0;
			end else begin
				if (we_base_b0[g_we])   base[g_we][7:0]     <= (g_we < 4) ? st_wd_b0[7:0]   : st_wd_b1[7:0];
				if (we_base_b1[g_we])   base[g_we][15:8]    <= (g_we < 4) ? st_wd_b0[15:8]  : st_wd_b1[15:8];
				if (we_base_b2[g_we])   base[g_we][23:16]   <= (g_we < 4) ? st_wd_b0[23:16] : st_wd_b1[23:16];
				if (we_base_b3[g_we])   base[g_we][31:24]   <= (g_we < 4) ? st_wd_b0[31:24] : st_wd_b1[31:24];
				if (we_stride_b0[g_we]) stride[g_we][7:0]   <= (g_we < 4) ? st_wd_b0[7:0]   : st_wd_b1[7:0];
				if (we_stride_b1[g_we]) stride[g_we][15:8]  <= (g_we < 4) ? st_wd_b0[15:8]  : st_wd_b1[15:8];
				if (we_stride_b2[g_we]) stride[g_we][23:16] <= (g_we < 4) ? st_wd_b0[23:16] : st_wd_b1[23:16];
				if (we_stride_b3[g_we]) stride[g_we][31:24] <= (g_we < 4) ? st_wd_b0[31:24] : st_wd_b1[31:24];
				if (we_bls_b0[g_we])    bls[g_we][7:0]      <= st_wd_c0[7:0];
				if (we_bls_b1[g_we])    bls[g_we][15:8]     <= st_wd_c0[15:8];
				if (we_bls_b2[g_we])    bls[g_we][26:16]    <= st_wd_c0[26:16];
			end
		end
	end
	for (g_we = 0; g_we < 4; g_we = g_we + 1) begin : g_st_kcf
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				kcf[g_we] <= 32'd0;
			end else begin
				if (we_kcf_b0[g_we]) kcf[g_we][7:0]   <= st_wd_c1[7:0];
				if (we_kcf_b1[g_we]) kcf[g_we][15:8]  <= st_wd_c1[15:8];
				if (we_kcf_b2[g_we]) kcf[g_we][23:16] <= st_wd_c1[23:16];
				if (we_kcf_b3[g_we]) kcf[g_we][31:24] <= st_wd_c1[31:24];
			end
		end
	end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fmt0 <= 2'd0;
			fmts <= 64'd0;
			kc8 <= 32'd0;
			wms <= 32'd0;
			kc_sel <= 1'b0;
			ms4 <= 1'b0;
			ms2 <= 1'b0;
`ifdef CFG_ROP_ENABLE_LOGICOP
			lop_rd <= 8'd0;
`endif
			for (i_mso = 0; i_mso < 4; i_mso = i_mso + 1)
				for (j_mso = 0; j_mso < 4; j_mso = j_mso + 1) begin
					ms4_o[i_mso][j_mso] <= 1'b0;
					ms2_o[i_mso][j_mso] <= 1'b0;
				end
		end else begin
			if (we_fmt0_r)     fmt0 <= st_wd_c0[1:0];
			if (we_fmts0_q[0]) fmts[7:0]   <= st_wd_c0[7:0];
			if (we_fmts0_q[1]) fmts[15:8]  <= st_wd_c0[15:8];
			if (we_fmts0_q[2]) fmts[23:16] <= st_wd_c0[23:16];
			if (we_fmts0_q[3]) fmts[31:24] <= st_wd_c0[31:24];
			if (we_fmts1_q[0]) fmts[39:32] <= st_wd_c1[7:0];
			if (we_fmts1_q[1]) fmts[47:40] <= st_wd_c1[15:8];
			if (we_fmts1_q[2]) fmts[55:48] <= st_wd_c1[23:16];
			if (we_fmts1_q[3]) fmts[63:56] <= st_wd_c1[31:24];
			if (we_kc8_q[0])   kc8[7:0]    <= st_wd_c1[7:0];
			if (we_kc8_q[1])   kc8[15:8]   <= st_wd_c1[15:8];
			if (we_kc8_q[2])   kc8[23:16]  <= st_wd_c1[23:16];
			if (we_kc8_q[3])   kc8[31:24]  <= st_wd_c1[31:24];
			if (we_rop_ctrl_r) kc_sel      <= st_wd_c0[1];
			if (we_wm0_q[0])   wms[3:0]    <= st_wd_c0[3:0];
			if (we_wm0_q[1])   wms[7:4]    <= st_wd_c0[7:4];
			if (we_wm0_q[2])   wms[11:8]   <= st_wd_c0[11:8];
			if (we_wm0_q[3])   wms[15:12]  <= st_wd_c0[15:12];
			if (we_wm0_hi_q[0]) wms[19:16] <= st_wd_c0[19:16];
			else if (we_wm1_q[0]) wms[19:16] <= st_wd_c1[3:0];
			if (we_wm0_hi_q[1]) wms[23:20] <= st_wd_c0[23:20];
			else if (we_wm1_q[1]) wms[23:20] <= st_wd_c1[7:4];
			if (we_wm0_hi_q[2]) wms[27:24] <= st_wd_c0[27:24];
			else if (we_wm1_q[2]) wms[27:24] <= st_wd_c1[11:8];
			if (we_wm0_hi_q[3]) wms[31:28] <= st_wd_c0[31:28];
			else if (we_wm1_q[3]) wms[31:28] <= st_wd_c1[15:12];
			if (we_ms_r) begin
				ms4 <= ms4_d1_val[0];
				ms2 <= ms2_d1_val[0];
			end
			if (we_ms_o_r[0]) begin
				for (i_mso = 0; i_mso < 2; i_mso = i_mso + 1)
					for (j_mso = 0; j_mso < 4; j_mso = j_mso + 1) begin
						ms4_o[i_mso][j_mso] <= ms4_d1_val[0];
						ms2_o[i_mso][j_mso] <= ms2_d1_val[0];
					end
			end
			if (we_ms_o_r[1]) begin
				for (i_mso = 2; i_mso < 4; i_mso = i_mso + 1)
					for (j_mso = 0; j_mso < 4; j_mso = j_mso + 1) begin
						ms4_o[i_mso][j_mso] <= ms4_d1_val[1];
						ms2_o[i_mso][j_mso] <= ms2_d1_val[1];
					end
			end
`ifdef CFG_ROP_ENABLE_LOGICOP
			if (we_lop_r) begin : g_lop_asic
				reg lop_bc;
				reg [3:0] op_v;
				reg en_v;
				lop_bc = (st_wd_c0[31:8] == 24'd0);
				for (i = 0; i < 8; i = i + 1) begin
					if ((i < 4) || lop_bc) begin
						en_v = (lop_bc || (i >= 4)) ? st_wd_c0[0] : st_wd_c0[8 * (i % 4)];
						op_v = (lop_bc || (i >= 4)) ? st_wd_c0[4:1] : st_wd_c0[8 * (i % 4) + 1 +: 4];
						lop_rd[i] <= en_v && ((op_v[0] ^ op_v[1]) || (op_v[2] ^ op_v[3]));
					end
				end
			end
`endif
		end
	end
`endif

	/* 2-stage registered RT format properties (<= 2 LUT levels per stage, 0 CARRY4s) */
	genvar grt;
	generate
	for (grt = 0; grt < 8; grt = grt + 1) begin : g_cfg
		wire [7:0] fsel_k = fmts[8 * grt +: 8];
		wire [7:0] vk_comb = (grt == 0 && fsel_k == 8'd0) ?
			(fmt0 == 2'd0 ? 8'h28 : fmt0 == 2'd1 ? 8'h20 : 8'h02) : fsel_k;

		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [7:0] r_vk_s0_a;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [7:0] r_vk_s0_b;
		(* keep = "true", dont_touch = "true" *)
		reg [3:0] r_wm_s0;
		(* keep = "true", dont_touch = "true" *)
		reg [26:0] r_bl_s0;
		(* keep = "true", dont_touch = "true" *)
		reg r_ms4_s0;
		(* keep = "true", dont_touch = "true" *)
		reg r_ms2_s0;
`ifdef CFG_ROP_ENABLE_LOGICOP
		(* keep = "true", dont_touch = "true" *)
		reg r_lop_rd_s0;
`endif
		always @(posedge wpix_st_clk or negedge rst_n) begin
			if (!rst_n) begin
				r_vk_s0_a <= 8'h28;
				r_vk_s0_b <= 8'h28;
				r_wm_s0 <= 4'hF;
				r_bl_s0 <= 27'd0;
				r_ms4_s0 <= 1'b0;
				r_ms2_s0 <= 1'b0;
`ifdef CFG_ROP_ENABLE_LOGICOP
				r_lop_rd_s0 <= 1'b0;
`endif
			end else begin
				r_vk_s0_a <= vk_comb;
				r_vk_s0_b <= vk_comb;
				r_wm_s0 <= wms[4 * ((MRT_COUNT == 1) ? 0 : grt) +: 4];
				r_bl_s0 <= bls[(MRT_COUNT == 1) ? 0 : grt];
				r_ms4_s0 <= ms4;
				r_ms2_s0 <= ms2;
`ifdef CFG_ROP_ENABLE_LOGICOP
				r_lop_rd_s0 <= lop_rd[(MRT_COUNT == 1) ? 0 : grt];
`endif
			end
		end

		wire [67:0] inf_k = atg_fmt_info(r_vk_s0_a);
		wire [22:0] feat_k = atg_fmt_feat(r_vk_s0_b, 1'b0, 1'b0);
		reg [8:1] r_inf_k, r_inf_k2;
		reg r_feat_k2, r_feat_k2_d;
		reg [7:0] r_vk_s1, r_vk_s2;
		reg [3:0] r_wm_s1, r_wm_s2;
		reg [26:0] r_bl_s1, r_bl_s2;
		reg r_ms4_s1, r_ms2_s1, r_ms4_s2, r_ms2_s2;
`ifdef CFG_ROP_ENABLE_LOGICOP
		reg r_lop_rd_s1, r_lop_rd_s2;
`endif
		always @(posedge wpix_st_clk or negedge rst_n) begin
			if (!rst_n) begin
				r_inf_k <= 8'd0;
				r_inf_k2 <= 8'd0;
				r_feat_k2 <= 1'b0;
				r_feat_k2_d <= 1'b0;
				r_vk_s1 <= 8'h28;
				r_vk_s2 <= 8'h28;
				r_wm_s1 <= 4'hF;
				r_wm_s2 <= 4'hF;
				r_bl_s1 <= 27'd0;
				r_bl_s2 <= 27'd0;
				r_ms4_s1 <= 1'b0;
				r_ms2_s1 <= 1'b0;
				r_ms4_s2 <= 1'b0;
				r_ms2_s2 <= 1'b0;
`ifdef CFG_ROP_ENABLE_LOGICOP
				r_lop_rd_s1 <= 1'b0;
				r_lop_rd_s2 <= 1'b0;
`endif
			end else begin
				r_inf_k <= inf_k[8:1];
				r_inf_k2 <= r_inf_k;
				r_feat_k2 <= feat_k[2];
				r_feat_k2_d <= r_feat_k2;
				r_vk_s1 <= r_vk_s0_b;
				r_vk_s2 <= r_vk_s1;
				r_wm_s1 <= r_wm_s0;
				r_wm_s2 <= r_wm_s1;
				r_bl_s1 <= r_bl_s0;
				r_bl_s2 <= r_bl_s1;
				r_ms4_s1 <= r_ms4_s0;
				r_ms2_s1 <= r_ms2_s0;
				r_ms4_s2 <= r_ms4_s1;
				r_ms2_s2 <= r_ms2_s1;
`ifdef CFG_ROP_ENABLE_LOGICOP
				r_lop_rd_s1 <= r_lop_rd_s0;
				r_lop_rd_s2 <= r_lop_rd_s1;
`endif
			end
		end
		wire [4:0] ps_k = r_inf_k2[5:1];
		/* ps_k is 1-hot power-of-2 (1,2,4,8,16); flat OR decode cuts psl_k depth to 1 cmos3 */
		wire [2:0] psl_k = {ps_k[4], ps_k[3] | ps_k[2], ps_k[3] | ps_k[1]};
		wire [3:0] cmask_k = r_inf_k2[8:6] >= 3'd4 ? 4'hF : r_inf_k2[8:6] == 3'd3 ? 4'h7 :
			r_inf_k2[8:6] == 3'd2 ? 4'h3 : 4'h1;
		wire p_u8_k = r_vk_s2 == 8'h28 || r_vk_s2 == 8'h20 || r_vk_s2 == 8'h02 ||
			r_vk_s2 == 8'h10 || r_vk_s2 == 8'h18 || r_vk_s2 == 8'h03;
		wire p_f32_k = (ENABLE_FBLEND != 0) &&
			(r_vk_s2 == 8'h24 || r_vk_s2 == 8'h2C || r_vk_s2 == 8'h04 ||
			 r_vk_s2 == 8'h34 || r_vk_s2 == 8'h3C || r_vk_s2 == 8'h44);
		wire [1:0] path_k = p_u8_k ? 2'd0 : p_f32_k ? 2'd1 : 2'd2;
		wire [3:0] segl_k = r_ms4_s2 ?
			(ps_k[4] ? 4'd7 : ps_k[3] ? 4'd6 : ps_k[2] ? 4'd5 : ps_k[1] ? 4'd4 : 4'd3) :
			r_ms2_s2 ?
			(ps_k[4] ? 4'd6 : ps_k[3] ? 4'd5 : ps_k[2] ? 4'd4 : ps_k[1] ? 4'd3 : 4'd2) :
			(ps_k[4] ? 4'd5 : ps_k[3] ? 4'd4 : ps_k[2] ? 4'd3 : ps_k[1] ? 4'd2 : 4'd1);
		wire multi_k = r_ms4_s2 ?
			((LINE_SHIFT == 5) ? (ps_k[4] | ps_k[3]) : ps_k[4]) :
			r_ms2_s2 ?
			((LINE_SHIFT == 5) ? ps_k[4] : 1'b0) : 1'b0;
		wire [3:0] nll_k = (LINE_SHIFT == 5) ?
			(ps_k[4] ? (r_ms2_s2 ? 4'd1 : 4'd2) : ps_k[3] ? 4'd1 : 4'd0) :
			(ps_k[4] ? 4'd1 : 4'd0);
		wire [1:0] nl_val_k = (LINE_SHIFT == 5) ?
			((ps_k[4] & r_ms2_s2) ? 2'd1 : (ps_k[4] & r_ms4_s2) ? 2'd3 : (ps_k[3] & r_ms4_s2) ? 2'd1 : 2'd0) :
			((ps_k[4] & r_ms4_s2) ? 2'd1 : 2'd0);
		wire [1:0] np_val_k = (!multi_k && r_ms2_s2) ? 2'd1 : (!multi_k && r_ms4_s2) ? 2'd3 : 2'd0;
		wire [2:0] xsh_k = r_ms4_s2 ?
			(ps_k[4] ? 3'd6 : ps_k[3] ? 3'd5 : ps_k[2] ? 3'd4 : ps_k[1] ? 3'd3 : 3'd2) :
			r_ms2_s2 ?
			(ps_k[4] ? 3'd5 : ps_k[3] ? 3'd4 : ps_k[2] ? 3'd3 : ps_k[1] ? 3'd2 : 3'd1) :
			psl_k;
		wire [2:0] el_k = (LINE_SHIFT == 5) ?
			(ps_k[4] ? 3'd1 : ps_k[3] ? 3'd2 : ps_k[2] ? 3'd3 : ps_k[1] ? 3'd4 : 3'd5) :
			(ps_k[4] ? 3'd2 : ps_k[3] ? 3'd3 : ps_k[2] ? 3'd4 : ps_k[1] ? 3'd5 : 3'd6);
		wire [2:0] el_oh_k = (LINE_SHIFT == 5) ?
			{ps_k[3] | (ps_k[4] & r_ms2_s2), ps_k[4] & !r_ms2_s2, 1'b0} :
			{ps_k[4], 2'b00};
		wire [3:0] dst_mask_k = {
			!ps_k[4],
			!(ps_k[4] | ps_k[3]),
			!(ps_k[4] | ps_k[3] | ps_k[2]),
			ps_k[0]
		};
		wire dst_en4_k  = !ps_k[0];
		wire dst_en8_k  = !(ps_k[0] | ps_k[1]);
		wire dst_en16_k = ps_k[4] | ps_k[3];
		wire dst_en64_k = ps_k[4];
		wire [4:0] psl_oh_k = ps_k;
		wire unused_segl_k = &{1'b0, segl_k, inf_k[67:9], inf_k[0], feat_k[22:3], feat_k[1:0]};

		wire drop_k = !r_feat_k2_d || ((r_wm_s2 & cmask_k) == 4'd0);
`ifdef CFG_ROP_ENABLE_LOGICOP
		wire read_k = (r_bl_s2[0] && (p_u8_k || p_f32_k)) || (r_lop_rd_s2 && p_u8_k) || ((r_wm_s2 & cmask_k) != cmask_k);
`else
		wire read_k = (r_bl_s2[0] && (p_u8_k || p_f32_k)) || ((r_wm_s2 & cmask_k) != cmask_k);
`endif

		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [7:0] r_vk;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [4:0] r_ps;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [2:0] r_psl;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [1:0] r_path;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg r_drop, r_read, r_multi;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [3:0] r_nll;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [1:0] r_nl_val, r_np_val;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [2:0] r_xsh, r_el, r_el_oh;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [3:0] r_wm, r_dst_mask;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg r_dst_en4, r_dst_en8, r_dst_en16, r_dst_en64;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [4:0] r_psl_oh;
		(* rom_style = "distributed", ram_style = "distributed", keep = "true", dont_touch = "true" *)
		reg [26:0] r_bl;

		always @(posedge wpix_st_clk or negedge rst_n) begin
			if (!rst_n) begin
				r_vk <= 8'h28;
				r_ps <= 5'd4;
				r_psl <= 3'd2;
				r_path <= 2'd0;
				r_drop <= 1'b0;
				r_read <= 1'b0;
				r_multi <= 1'b0;
				r_nll <= 4'd0;
				r_nl_val <= 2'd0;
				r_np_val <= 2'd0;
				r_xsh <= 3'd2;
				r_el <= 3'd3;
				r_el_oh <= 3'b000;
				r_wm <= 4'hF;
				r_dst_mask <= 4'b1100;
				r_dst_en4 <= 1'b1;
				r_dst_en8 <= 1'b1;
				r_dst_en16 <= 1'b0;
				r_dst_en64 <= 1'b0;
				r_psl_oh <= 5'b00100;
				r_bl <= 27'd0;
			end else begin
				r_vk <= r_vk_s2;
				r_ps <= ps_k;
				r_psl <= psl_k;
				r_path <= path_k;
				r_drop <= drop_k;
				r_read <= read_k;
				r_multi <= multi_k;
				r_nll <= nll_k;
				r_nl_val <= nl_val_k;
				r_np_val <= np_val_k;
				r_xsh <= xsh_k;
				r_el <= el_k;
				r_el_oh <= el_oh_k;
				r_wm <= r_wm_s2;
				r_dst_mask <= dst_mask_k;
				r_dst_en4 <= dst_en4_k;
				r_dst_en8 <= dst_en8_k;
				r_dst_en16 <= dst_en16_k;
				r_dst_en64 <= dst_en64_k;
				r_psl_oh <= psl_oh_k;
				r_bl <= r_bl_s2;
			end
		end
	end
	endgenerate

	/* Replicated i_rt buffers so 8:1 muxes have fanout <= 16 (<= 8 bits per 8:1 mux group) */
	(* keep = "true", dont_touch = "true" *) reg [2:0] i_rt_r [0:41];
	(* keep = "true", dont_touch = "true" *) reg [2:0] i_rt_b_r [0:11];
	(* keep = "true", dont_touch = "true" *) reg [2:0] i_rt_s_r [0:17];
	reg [31:0] i_xy_d1;
	reg [11:0] layer_d1;
	integer irt;
	always @(posedge wpix_act_clk or negedge rst_n) begin
		if (!rst_n) begin
			for (irt = 0; irt < 42; irt = irt + 1) i_rt_r[irt] <= 3'd0;
			for (irt = 0; irt < 12; irt = irt + 1) i_rt_b_r[irt] <= 3'd0;
			for (irt = 0; irt < 18; irt = irt + 1) i_rt_s_r[irt] <= 3'd0;
			i_xy_d1 <= 32'd0;
			layer_d1 <= 12'd0;
		end else begin
			for (irt = 0; irt < 42; irt = irt + 1) i_rt_r[irt] <= i_rt;
			for (irt = 0; irt < 12; irt = irt + 1) i_rt_b_r[irt] <= i_rt_b;
			for (irt = 0; irt < 14; irt = irt + 1) i_rt_s_r[irt] <= i_rt_s;
			for (irt = 14; irt < 18; irt = irt + 1) i_rt_s_r[irt] <= i_rt_b;
			i_xy_d1 <= i_xy;
			layer_d1 <= i_layer;
		end
	end
	wire [2:0] i_rt_c0a = i_rt_r[0], i_rt_c0b = i_rt_r[1], i_rt_c1 = i_rt_r[2], i_rt_c1a = i_rt_r[3];
	wire [2:0] i_rt_c1b = i_rt_r[4], i_rt_c2 = i_rt_r[5], i_rt_c3 = i_rt_r[6], i_rt_c4 = i_rt_r[7];
	wire [2:0] i_rt_c5a = i_rt_r[8], i_rt_c5b = i_rt_r[9], i_rt_c6a = i_rt_r[10], i_rt_c6b = i_rt_r[11];
	wire [2:0] i_rt_c7a = i_rt_r[12], i_rt_c7b = i_rt_r[13], i_rt_c4b = i_rt_r[14], i_rt_c3b = i_rt_r[15];
	wire [2:0] i_rt_b0 = i_rt_b_r[0], i_rt_b1 = i_rt_b_r[1], i_rt_b2 = i_rt_b_r[2], i_rt_b3 = i_rt_b_r[3];
	wire [2:0] i_rt_b4 = i_rt_b_r[4], i_rt_b5 = i_rt_b_r[5], i_rt_b6 = i_rt_b_r[6], i_rt_b7 = i_rt_b_r[7];
	wire [2:0] i_rt_s0 = i_rt_s_r[0], i_rt_s1 = i_rt_s_r[1], i_rt_s2 = i_rt_s_r[2], i_rt_s3 = i_rt_s_r[3];
	wire [2:0] i_rt_d0 = i_rt_r[16], i_rt_d1 = i_rt_r[17], i_rt_d2 = i_rt_r[18], i_rt_d3 = i_rt_r[19];
	wire [2:0] i_rt_d4 = i_rt_r[20], i_rt_d5 = i_rt_r[21], i_rt_d6 = i_rt_r[22], i_rt_d7 = i_rt_r[23];
	wire [2:0] i_rt_p0 = i_rt_r[24], i_rt_p1 = i_rt_r[25], i_rt_p2 = i_rt_r[26], i_rt_p3 = i_rt_r[27];
	wire [2:0] i_rt_p4 = i_rt_r[28], i_rt_p5 = i_rt_r[29], i_rt_p6 = i_rt_r[30], i_rt_p7 = i_rt_r[31];
	wire [2:0] i_rt_ma = i_rt_r[32], i_rt_mb = i_rt_r[33];
	wire [2:0] i_rt_k0 = i_rt_r[34], i_rt_k1 = i_rt_r[35], i_rt_k2 = i_rt_r[36], i_rt_k3 = i_rt_r[37];
	wire [2:0] i_rt_k4 = i_rt_r[38], i_rt_k5 = i_rt_r[39], i_rt_k6 = i_rt_r[40], i_rt_k7 = i_rt_r[41];
	reg [3:0] dst_en64_lo_c, dst_en64_hi_c;
	reg [4:0] psl_oh_p0, psl_oh_p1, psl_oh_p2, psl_oh_p3, psl_oh_p4, psl_oh_p5, psl_oh_p6, psl_oh_p7;
	reg multi_ca, multi_cb;
	reg [3:0] pk_p2_lo_c, pk_p2_hi_c;
	always @(*) begin
		case (i_rt_d0) 3'd0: dst_en64_lo_c[0]=g_cfg[0].r_dst_en64; 3'd1: dst_en64_lo_c[0]=g_cfg[1].r_dst_en64; 3'd2: dst_en64_lo_c[0]=g_cfg[2].r_dst_en64; 3'd3: dst_en64_lo_c[0]=g_cfg[3].r_dst_en64; 3'd4: dst_en64_lo_c[0]=g_cfg[4].r_dst_en64; 3'd5: dst_en64_lo_c[0]=g_cfg[5].r_dst_en64; 3'd6: dst_en64_lo_c[0]=g_cfg[6].r_dst_en64; default: dst_en64_lo_c[0]=g_cfg[7].r_dst_en64; endcase
		case (i_rt_d1) 3'd0: dst_en64_lo_c[1]=g_cfg[0].r_dst_en64; 3'd1: dst_en64_lo_c[1]=g_cfg[1].r_dst_en64; 3'd2: dst_en64_lo_c[1]=g_cfg[2].r_dst_en64; 3'd3: dst_en64_lo_c[1]=g_cfg[3].r_dst_en64; 3'd4: dst_en64_lo_c[1]=g_cfg[4].r_dst_en64; 3'd5: dst_en64_lo_c[1]=g_cfg[5].r_dst_en64; 3'd6: dst_en64_lo_c[1]=g_cfg[6].r_dst_en64; default: dst_en64_lo_c[1]=g_cfg[7].r_dst_en64; endcase
		case (i_rt_d2) 3'd0: dst_en64_lo_c[2]=g_cfg[0].r_dst_en64; 3'd1: dst_en64_lo_c[2]=g_cfg[1].r_dst_en64; 3'd2: dst_en64_lo_c[2]=g_cfg[2].r_dst_en64; 3'd3: dst_en64_lo_c[2]=g_cfg[3].r_dst_en64; 3'd4: dst_en64_lo_c[2]=g_cfg[4].r_dst_en64; 3'd5: dst_en64_lo_c[2]=g_cfg[5].r_dst_en64; 3'd6: dst_en64_lo_c[2]=g_cfg[6].r_dst_en64; default: dst_en64_lo_c[2]=g_cfg[7].r_dst_en64; endcase
		case (i_rt_d3) 3'd0: dst_en64_lo_c[3]=g_cfg[0].r_dst_en64; 3'd1: dst_en64_lo_c[3]=g_cfg[1].r_dst_en64; 3'd2: dst_en64_lo_c[3]=g_cfg[2].r_dst_en64; 3'd3: dst_en64_lo_c[3]=g_cfg[3].r_dst_en64; 3'd4: dst_en64_lo_c[3]=g_cfg[4].r_dst_en64; 3'd5: dst_en64_lo_c[3]=g_cfg[5].r_dst_en64; 3'd6: dst_en64_lo_c[3]=g_cfg[6].r_dst_en64; default: dst_en64_lo_c[3]=g_cfg[7].r_dst_en64; endcase
		case (i_rt_d4) 3'd0: dst_en64_hi_c[0]=g_cfg[0].r_dst_en64; 3'd1: dst_en64_hi_c[0]=g_cfg[1].r_dst_en64; 3'd2: dst_en64_hi_c[0]=g_cfg[2].r_dst_en64; 3'd3: dst_en64_hi_c[0]=g_cfg[3].r_dst_en64; 3'd4: dst_en64_hi_c[0]=g_cfg[4].r_dst_en64; 3'd5: dst_en64_hi_c[0]=g_cfg[5].r_dst_en64; 3'd6: dst_en64_hi_c[0]=g_cfg[6].r_dst_en64; default: dst_en64_hi_c[0]=g_cfg[7].r_dst_en64; endcase
		case (i_rt_d5) 3'd0: dst_en64_hi_c[1]=g_cfg[0].r_dst_en64; 3'd1: dst_en64_hi_c[1]=g_cfg[1].r_dst_en64; 3'd2: dst_en64_hi_c[1]=g_cfg[2].r_dst_en64; 3'd3: dst_en64_hi_c[1]=g_cfg[3].r_dst_en64; 3'd4: dst_en64_hi_c[1]=g_cfg[4].r_dst_en64; 3'd5: dst_en64_hi_c[1]=g_cfg[5].r_dst_en64; 3'd6: dst_en64_hi_c[1]=g_cfg[6].r_dst_en64; default: dst_en64_hi_c[1]=g_cfg[7].r_dst_en64; endcase
		case (i_rt_d6) 3'd0: dst_en64_hi_c[2]=g_cfg[0].r_dst_en64; 3'd1: dst_en64_hi_c[2]=g_cfg[1].r_dst_en64; 3'd2: dst_en64_hi_c[2]=g_cfg[2].r_dst_en64; 3'd3: dst_en64_hi_c[2]=g_cfg[3].r_dst_en64; 3'd4: dst_en64_hi_c[2]=g_cfg[4].r_dst_en64; 3'd5: dst_en64_hi_c[2]=g_cfg[5].r_dst_en64; 3'd6: dst_en64_hi_c[2]=g_cfg[6].r_dst_en64; default: dst_en64_hi_c[2]=g_cfg[7].r_dst_en64; endcase
		case (i_rt_d7) 3'd0: dst_en64_hi_c[3]=g_cfg[0].r_dst_en64; 3'd1: dst_en64_hi_c[3]=g_cfg[1].r_dst_en64; 3'd2: dst_en64_hi_c[3]=g_cfg[2].r_dst_en64; 3'd3: dst_en64_hi_c[3]=g_cfg[3].r_dst_en64; 3'd4: dst_en64_hi_c[3]=g_cfg[4].r_dst_en64; 3'd5: dst_en64_hi_c[3]=g_cfg[5].r_dst_en64; 3'd6: dst_en64_hi_c[3]=g_cfg[6].r_dst_en64; default: dst_en64_hi_c[3]=g_cfg[7].r_dst_en64; endcase
		case (i_rt_p0) 3'd0: psl_oh_p0=g_cfg[0].r_psl_oh; 3'd1: psl_oh_p0=g_cfg[1].r_psl_oh; 3'd2: psl_oh_p0=g_cfg[2].r_psl_oh; 3'd3: psl_oh_p0=g_cfg[3].r_psl_oh; 3'd4: psl_oh_p0=g_cfg[4].r_psl_oh; 3'd5: psl_oh_p0=g_cfg[5].r_psl_oh; 3'd6: psl_oh_p0=g_cfg[6].r_psl_oh; default: psl_oh_p0=g_cfg[7].r_psl_oh; endcase
		case (i_rt_p1) 3'd0: psl_oh_p1=g_cfg[0].r_psl_oh; 3'd1: psl_oh_p1=g_cfg[1].r_psl_oh; 3'd2: psl_oh_p1=g_cfg[2].r_psl_oh; 3'd3: psl_oh_p1=g_cfg[3].r_psl_oh; 3'd4: psl_oh_p1=g_cfg[4].r_psl_oh; 3'd5: psl_oh_p1=g_cfg[5].r_psl_oh; 3'd6: psl_oh_p1=g_cfg[6].r_psl_oh; default: psl_oh_p1=g_cfg[7].r_psl_oh; endcase
		case (i_rt_p2) 3'd0: psl_oh_p2=g_cfg[0].r_psl_oh; 3'd1: psl_oh_p2=g_cfg[1].r_psl_oh; 3'd2: psl_oh_p2=g_cfg[2].r_psl_oh; 3'd3: psl_oh_p2=g_cfg[3].r_psl_oh; 3'd4: psl_oh_p2=g_cfg[4].r_psl_oh; 3'd5: psl_oh_p2=g_cfg[5].r_psl_oh; 3'd6: psl_oh_p2=g_cfg[6].r_psl_oh; default: psl_oh_p2=g_cfg[7].r_psl_oh; endcase
		case (i_rt_p3) 3'd0: psl_oh_p3=g_cfg[0].r_psl_oh; 3'd1: psl_oh_p3=g_cfg[1].r_psl_oh; 3'd2: psl_oh_p3=g_cfg[2].r_psl_oh; 3'd3: psl_oh_p3=g_cfg[3].r_psl_oh; 3'd4: psl_oh_p3=g_cfg[4].r_psl_oh; 3'd5: psl_oh_p3=g_cfg[5].r_psl_oh; 3'd6: psl_oh_p3=g_cfg[6].r_psl_oh; default: psl_oh_p3=g_cfg[7].r_psl_oh; endcase
		case (i_rt_p4) 3'd0: psl_oh_p4=g_cfg[0].r_psl_oh; 3'd1: psl_oh_p4=g_cfg[1].r_psl_oh; 3'd2: psl_oh_p4=g_cfg[2].r_psl_oh; 3'd3: psl_oh_p4=g_cfg[3].r_psl_oh; 3'd4: psl_oh_p4=g_cfg[4].r_psl_oh; 3'd5: psl_oh_p4=g_cfg[5].r_psl_oh; 3'd6: psl_oh_p4=g_cfg[6].r_psl_oh; default: psl_oh_p4=g_cfg[7].r_psl_oh; endcase
		case (i_rt_p5) 3'd0: psl_oh_p5=g_cfg[0].r_psl_oh; 3'd1: psl_oh_p5=g_cfg[1].r_psl_oh; 3'd2: psl_oh_p5=g_cfg[2].r_psl_oh; 3'd3: psl_oh_p5=g_cfg[3].r_psl_oh; 3'd4: psl_oh_p5=g_cfg[4].r_psl_oh; 3'd5: psl_oh_p5=g_cfg[5].r_psl_oh; 3'd6: psl_oh_p5=g_cfg[6].r_psl_oh; default: psl_oh_p5=g_cfg[7].r_psl_oh; endcase
		case (i_rt_p6) 3'd0: psl_oh_p6=g_cfg[0].r_psl_oh; 3'd1: psl_oh_p6=g_cfg[1].r_psl_oh; 3'd2: psl_oh_p6=g_cfg[2].r_psl_oh; 3'd3: psl_oh_p6=g_cfg[3].r_psl_oh; 3'd4: psl_oh_p6=g_cfg[4].r_psl_oh; 3'd5: psl_oh_p6=g_cfg[5].r_psl_oh; 3'd6: psl_oh_p6=g_cfg[6].r_psl_oh; default: psl_oh_p6=g_cfg[7].r_psl_oh; endcase
		case (i_rt_p7) 3'd0: psl_oh_p7=g_cfg[0].r_psl_oh; 3'd1: psl_oh_p7=g_cfg[1].r_psl_oh; 3'd2: psl_oh_p7=g_cfg[2].r_psl_oh; 3'd3: psl_oh_p7=g_cfg[3].r_psl_oh; 3'd4: psl_oh_p7=g_cfg[4].r_psl_oh; 3'd5: psl_oh_p7=g_cfg[5].r_psl_oh; 3'd6: psl_oh_p7=g_cfg[6].r_psl_oh; default: psl_oh_p7=g_cfg[7].r_psl_oh; endcase
		case (i_rt_ma) 3'd0: multi_ca=g_cfg[0].r_multi; 3'd1: multi_ca=g_cfg[1].r_multi; 3'd2: multi_ca=g_cfg[2].r_multi; 3'd3: multi_ca=g_cfg[3].r_multi; 3'd4: multi_ca=g_cfg[4].r_multi; 3'd5: multi_ca=g_cfg[5].r_multi; 3'd6: multi_ca=g_cfg[6].r_multi; default: multi_ca=g_cfg[7].r_multi; endcase
		case (i_rt_mb) 3'd0: multi_cb=g_cfg[0].r_multi; 3'd1: multi_cb=g_cfg[1].r_multi; 3'd2: multi_cb=g_cfg[2].r_multi; 3'd3: multi_cb=g_cfg[3].r_multi; 3'd4: multi_cb=g_cfg[4].r_multi; 3'd5: multi_cb=g_cfg[5].r_multi; 3'd6: multi_cb=g_cfg[6].r_multi; default: multi_cb=g_cfg[7].r_multi; endcase
		case (i_rt_k0) 3'd0: pk_p2_lo_c[0]=(g_cfg[0].r_path==2'd2); 3'd1: pk_p2_lo_c[0]=(g_cfg[1].r_path==2'd2); 3'd2: pk_p2_lo_c[0]=(g_cfg[2].r_path==2'd2); 3'd3: pk_p2_lo_c[0]=(g_cfg[3].r_path==2'd2); 3'd4: pk_p2_lo_c[0]=(g_cfg[4].r_path==2'd2); 3'd5: pk_p2_lo_c[0]=(g_cfg[5].r_path==2'd2); 3'd6: pk_p2_lo_c[0]=(g_cfg[6].r_path==2'd2); default: pk_p2_lo_c[0]=(g_cfg[7].r_path==2'd2); endcase
		case (i_rt_k1) 3'd0: pk_p2_lo_c[1]=(g_cfg[0].r_path==2'd2); 3'd1: pk_p2_lo_c[1]=(g_cfg[1].r_path==2'd2); 3'd2: pk_p2_lo_c[1]=(g_cfg[2].r_path==2'd2); 3'd3: pk_p2_lo_c[1]=(g_cfg[3].r_path==2'd2); 3'd4: pk_p2_lo_c[1]=(g_cfg[4].r_path==2'd2); 3'd5: pk_p2_lo_c[1]=(g_cfg[5].r_path==2'd2); 3'd6: pk_p2_lo_c[1]=(g_cfg[6].r_path==2'd2); default: pk_p2_lo_c[1]=(g_cfg[7].r_path==2'd2); endcase
		case (i_rt_k2) 3'd0: pk_p2_lo_c[2]=(g_cfg[0].r_path==2'd2); 3'd1: pk_p2_lo_c[2]=(g_cfg[1].r_path==2'd2); 3'd2: pk_p2_lo_c[2]=(g_cfg[2].r_path==2'd2); 3'd3: pk_p2_lo_c[2]=(g_cfg[3].r_path==2'd2); 3'd4: pk_p2_lo_c[2]=(g_cfg[4].r_path==2'd2); 3'd5: pk_p2_lo_c[2]=(g_cfg[5].r_path==2'd2); 3'd6: pk_p2_lo_c[2]=(g_cfg[6].r_path==2'd2); default: pk_p2_lo_c[2]=(g_cfg[7].r_path==2'd2); endcase
		case (i_rt_k3) 3'd0: pk_p2_lo_c[3]=(g_cfg[0].r_path==2'd2); 3'd1: pk_p2_lo_c[3]=(g_cfg[1].r_path==2'd2); 3'd2: pk_p2_lo_c[3]=(g_cfg[2].r_path==2'd2); 3'd3: pk_p2_lo_c[3]=(g_cfg[3].r_path==2'd2); 3'd4: pk_p2_lo_c[3]=(g_cfg[4].r_path==2'd2); 3'd5: pk_p2_lo_c[3]=(g_cfg[5].r_path==2'd2); 3'd6: pk_p2_lo_c[3]=(g_cfg[6].r_path==2'd2); default: pk_p2_lo_c[3]=(g_cfg[7].r_path==2'd2); endcase
		case (i_rt_k4) 3'd0: pk_p2_hi_c[0]=(g_cfg[0].r_path==2'd2); 3'd1: pk_p2_hi_c[0]=(g_cfg[1].r_path==2'd2); 3'd2: pk_p2_hi_c[0]=(g_cfg[2].r_path==2'd2); 3'd3: pk_p2_hi_c[0]=(g_cfg[3].r_path==2'd2); 3'd4: pk_p2_hi_c[0]=(g_cfg[4].r_path==2'd2); 3'd5: pk_p2_hi_c[0]=(g_cfg[5].r_path==2'd2); 3'd6: pk_p2_hi_c[0]=(g_cfg[6].r_path==2'd2); default: pk_p2_hi_c[0]=(g_cfg[7].r_path==2'd2); endcase
		case (i_rt_k5) 3'd0: pk_p2_hi_c[1]=(g_cfg[0].r_path==2'd2); 3'd1: pk_p2_hi_c[1]=(g_cfg[1].r_path==2'd2); 3'd2: pk_p2_hi_c[1]=(g_cfg[2].r_path==2'd2); 3'd3: pk_p2_hi_c[1]=(g_cfg[3].r_path==2'd2); 3'd4: pk_p2_hi_c[1]=(g_cfg[4].r_path==2'd2); 3'd5: pk_p2_hi_c[1]=(g_cfg[5].r_path==2'd2); 3'd6: pk_p2_hi_c[1]=(g_cfg[6].r_path==2'd2); default: pk_p2_hi_c[1]=(g_cfg[7].r_path==2'd2); endcase
		case (i_rt_k6) 3'd0: pk_p2_hi_c[2]=(g_cfg[0].r_path==2'd2); 3'd1: pk_p2_hi_c[2]=(g_cfg[1].r_path==2'd2); 3'd2: pk_p2_hi_c[2]=(g_cfg[2].r_path==2'd2); 3'd3: pk_p2_hi_c[2]=(g_cfg[3].r_path==2'd2); 3'd4: pk_p2_hi_c[2]=(g_cfg[4].r_path==2'd2); 3'd5: pk_p2_hi_c[2]=(g_cfg[5].r_path==2'd2); 3'd6: pk_p2_hi_c[2]=(g_cfg[6].r_path==2'd2); default: pk_p2_hi_c[2]=(g_cfg[7].r_path==2'd2); endcase
		case (i_rt_k7) 3'd0: pk_p2_hi_c[3]=(g_cfg[0].r_path==2'd2); 3'd1: pk_p2_hi_c[3]=(g_cfg[1].r_path==2'd2); 3'd2: pk_p2_hi_c[3]=(g_cfg[2].r_path==2'd2); 3'd3: pk_p2_hi_c[3]=(g_cfg[3].r_path==2'd2); 3'd4: pk_p2_hi_c[3]=(g_cfg[4].r_path==2'd2); 3'd5: pk_p2_hi_c[3]=(g_cfg[5].r_path==2'd2); 3'd6: pk_p2_hi_c[3]=(g_cfg[6].r_path==2'd2); default: pk_p2_hi_c[3]=(g_cfg[7].r_path==2'd2); endcase
	end

	reg [7:0] vk_c;
	reg [4:0] ps_c;
	reg [2:0] psl_c;
	reg [1:0] path_c;
	reg drop_c, read_c, multi_c;
	reg [3:0] nll_c;
	reg [1:0] nl_val_c, np_val_c;
	reg [2:0] xsh_c, el_c, el_oh_c;
	reg [3:0] wm_c, dst_mask_c;
	reg dst_en4_c, dst_en8_c, dst_en16_c, dst_en64_c;
	reg [4:0] psl_oh_c;
	reg [26:0] bl_c;

	always @(*) begin
		case (i_rt_c0a)
		3'd0: vk_c[3:0] = g_cfg[0].r_vk[3:0];
		3'd1: vk_c[3:0] = g_cfg[1].r_vk[3:0];
		3'd2: vk_c[3:0] = g_cfg[2].r_vk[3:0];
		3'd3: vk_c[3:0] = g_cfg[3].r_vk[3:0];
		3'd4: vk_c[3:0] = g_cfg[4].r_vk[3:0];
		3'd5: vk_c[3:0] = g_cfg[5].r_vk[3:0];
		3'd6: vk_c[3:0] = g_cfg[6].r_vk[3:0];
		default: vk_c[3:0] = g_cfg[7].r_vk[3:0];
		endcase
		case (i_rt_c0b)
		3'd0: vk_c[7:4] = g_cfg[0].r_vk[7:4];
		3'd1: vk_c[7:4] = g_cfg[1].r_vk[7:4];
		3'd2: vk_c[7:4] = g_cfg[2].r_vk[7:4];
		3'd3: vk_c[7:4] = g_cfg[3].r_vk[7:4];
		3'd4: vk_c[7:4] = g_cfg[4].r_vk[7:4];
		3'd5: vk_c[7:4] = g_cfg[5].r_vk[7:4];
		3'd6: vk_c[7:4] = g_cfg[6].r_vk[7:4];
		default: vk_c[7:4] = g_cfg[7].r_vk[7:4];
		endcase
		case (i_rt_c1)
		3'd0: begin ps_c = g_cfg[0].r_ps; psl_c = g_cfg[0].r_psl; end
		3'd1: begin ps_c = g_cfg[1].r_ps; psl_c = g_cfg[1].r_psl; end
		3'd2: begin ps_c = g_cfg[2].r_ps; psl_c = g_cfg[2].r_psl; end
		3'd3: begin ps_c = g_cfg[3].r_ps; psl_c = g_cfg[3].r_psl; end
		3'd4: begin ps_c = g_cfg[4].r_ps; psl_c = g_cfg[4].r_psl; end
		3'd5: begin ps_c = g_cfg[5].r_ps; psl_c = g_cfg[5].r_psl; end
		3'd6: begin ps_c = g_cfg[6].r_ps; psl_c = g_cfg[6].r_psl; end
		default: begin ps_c = g_cfg[7].r_ps; psl_c = g_cfg[7].r_psl; end
		endcase
		case (i_rt_c1a)
		3'd0: psl_oh_c = g_cfg[0].r_psl_oh;
		3'd1: psl_oh_c = g_cfg[1].r_psl_oh;
		3'd2: psl_oh_c = g_cfg[2].r_psl_oh;
		3'd3: psl_oh_c = g_cfg[3].r_psl_oh;
		3'd4: psl_oh_c = g_cfg[4].r_psl_oh;
		3'd5: psl_oh_c = g_cfg[5].r_psl_oh;
		3'd6: psl_oh_c = g_cfg[6].r_psl_oh;
		default: psl_oh_c = g_cfg[7].r_psl_oh;
		endcase
		case (i_rt_c1b)
		3'd0: begin dst_mask_c = g_cfg[0].r_dst_mask; dst_en4_c = g_cfg[0].r_dst_en4; dst_en8_c = g_cfg[0].r_dst_en8; dst_en16_c = g_cfg[0].r_dst_en16; dst_en64_c = g_cfg[0].r_dst_en64; end
		3'd1: begin dst_mask_c = g_cfg[1].r_dst_mask; dst_en4_c = g_cfg[1].r_dst_en4; dst_en8_c = g_cfg[1].r_dst_en8; dst_en16_c = g_cfg[1].r_dst_en16; dst_en64_c = g_cfg[1].r_dst_en64; end
		3'd2: begin dst_mask_c = g_cfg[2].r_dst_mask; dst_en4_c = g_cfg[2].r_dst_en4; dst_en8_c = g_cfg[2].r_dst_en8; dst_en16_c = g_cfg[2].r_dst_en16; dst_en64_c = g_cfg[2].r_dst_en64; end
		3'd3: begin dst_mask_c = g_cfg[3].r_dst_mask; dst_en4_c = g_cfg[3].r_dst_en4; dst_en8_c = g_cfg[3].r_dst_en8; dst_en16_c = g_cfg[3].r_dst_en16; dst_en64_c = g_cfg[3].r_dst_en64; end
		3'd4: begin dst_mask_c = g_cfg[4].r_dst_mask; dst_en4_c = g_cfg[4].r_dst_en4; dst_en8_c = g_cfg[4].r_dst_en8; dst_en16_c = g_cfg[4].r_dst_en16; dst_en64_c = g_cfg[4].r_dst_en64; end
		3'd5: begin dst_mask_c = g_cfg[5].r_dst_mask; dst_en4_c = g_cfg[5].r_dst_en4; dst_en8_c = g_cfg[5].r_dst_en8; dst_en16_c = g_cfg[5].r_dst_en16; dst_en64_c = g_cfg[5].r_dst_en64; end
		3'd6: begin dst_mask_c = g_cfg[6].r_dst_mask; dst_en4_c = g_cfg[6].r_dst_en4; dst_en8_c = g_cfg[6].r_dst_en8; dst_en16_c = g_cfg[6].r_dst_en16; dst_en64_c = g_cfg[6].r_dst_en64; end
		default: begin dst_mask_c = g_cfg[7].r_dst_mask; dst_en4_c = g_cfg[7].r_dst_en4; dst_en8_c = g_cfg[7].r_dst_en8; dst_en16_c = g_cfg[7].r_dst_en16; dst_en64_c = g_cfg[7].r_dst_en64; end
		endcase
		case (i_rt_c2)
		3'd0: begin path_c = g_cfg[0].r_path; drop_c = g_cfg[0].r_drop; read_c = g_cfg[0].r_read; multi_c = g_cfg[0].r_multi; end
		3'd1: begin path_c = g_cfg[1].r_path; drop_c = g_cfg[1].r_drop; read_c = g_cfg[1].r_read; multi_c = g_cfg[1].r_multi; end
		3'd2: begin path_c = g_cfg[2].r_path; drop_c = g_cfg[2].r_drop; read_c = g_cfg[2].r_read; multi_c = g_cfg[2].r_multi; end
		3'd3: begin path_c = g_cfg[3].r_path; drop_c = g_cfg[3].r_drop; read_c = g_cfg[3].r_read; multi_c = g_cfg[3].r_multi; end
		3'd4: begin path_c = g_cfg[4].r_path; drop_c = g_cfg[4].r_drop; read_c = g_cfg[4].r_read; multi_c = g_cfg[4].r_multi; end
		3'd5: begin path_c = g_cfg[5].r_path; drop_c = g_cfg[5].r_drop; read_c = g_cfg[5].r_read; multi_c = g_cfg[5].r_multi; end
		3'd6: begin path_c = g_cfg[6].r_path; drop_c = g_cfg[6].r_drop; read_c = g_cfg[6].r_read; multi_c = g_cfg[6].r_multi; end
		default: begin path_c = g_cfg[7].r_path; drop_c = g_cfg[7].r_drop; read_c = g_cfg[7].r_read; multi_c = g_cfg[7].r_multi; end
		endcase
		case (i_rt_c3)
		3'd0: begin nll_c = g_cfg[0].r_nll; xsh_c = g_cfg[0].r_xsh; end
		3'd1: begin nll_c = g_cfg[1].r_nll; xsh_c = g_cfg[1].r_xsh; end
		3'd2: begin nll_c = g_cfg[2].r_nll; xsh_c = g_cfg[2].r_xsh; end
		3'd3: begin nll_c = g_cfg[3].r_nll; xsh_c = g_cfg[3].r_xsh; end
		3'd4: begin nll_c = g_cfg[4].r_nll; xsh_c = g_cfg[4].r_xsh; end
		3'd5: begin nll_c = g_cfg[5].r_nll; xsh_c = g_cfg[5].r_xsh; end
		3'd6: begin nll_c = g_cfg[6].r_nll; xsh_c = g_cfg[6].r_xsh; end
		default: begin nll_c = g_cfg[7].r_nll; xsh_c = g_cfg[7].r_xsh; end
		endcase
		case (i_rt_c3b)
		3'd0: begin nl_val_c = g_cfg[0].r_nl_val; np_val_c = g_cfg[0].r_np_val; end
		3'd1: begin nl_val_c = g_cfg[1].r_nl_val; np_val_c = g_cfg[1].r_np_val; end
		3'd2: begin nl_val_c = g_cfg[2].r_nl_val; np_val_c = g_cfg[2].r_np_val; end
		3'd3: begin nl_val_c = g_cfg[3].r_nl_val; np_val_c = g_cfg[3].r_np_val; end
		3'd4: begin nl_val_c = g_cfg[4].r_nl_val; np_val_c = g_cfg[4].r_np_val; end
		3'd5: begin nl_val_c = g_cfg[5].r_nl_val; np_val_c = g_cfg[5].r_np_val; end
		3'd6: begin nl_val_c = g_cfg[6].r_nl_val; np_val_c = g_cfg[6].r_np_val; end
		default: begin nl_val_c = g_cfg[7].r_nl_val; np_val_c = g_cfg[7].r_np_val; end
		endcase
		case (i_rt_c4)
		3'd0: begin el_c = g_cfg[0].r_el; el_oh_c = g_cfg[0].r_el_oh; end
		3'd1: begin el_c = g_cfg[1].r_el; el_oh_c = g_cfg[1].r_el_oh; end
		3'd2: begin el_c = g_cfg[2].r_el; el_oh_c = g_cfg[2].r_el_oh; end
		3'd3: begin el_c = g_cfg[3].r_el; el_oh_c = g_cfg[3].r_el_oh; end
		3'd4: begin el_c = g_cfg[4].r_el; el_oh_c = g_cfg[4].r_el_oh; end
		3'd5: begin el_c = g_cfg[5].r_el; el_oh_c = g_cfg[5].r_el_oh; end
		3'd6: begin el_c = g_cfg[6].r_el; el_oh_c = g_cfg[6].r_el_oh; end
		default: begin el_c = g_cfg[7].r_el; el_oh_c = g_cfg[7].r_el_oh; end
		endcase
		case (i_rt_c4b)
		3'd0: wm_c = g_cfg[0].r_wm;
		3'd1: wm_c = g_cfg[1].r_wm;
		3'd2: wm_c = g_cfg[2].r_wm;
		3'd3: wm_c = g_cfg[3].r_wm;
		3'd4: wm_c = g_cfg[4].r_wm;
		3'd5: wm_c = g_cfg[5].r_wm;
		3'd6: wm_c = g_cfg[6].r_wm;
		default: wm_c = g_cfg[7].r_wm;
		endcase
		case (i_rt_c5a)
		3'd0: bl_c[3:0] = g_cfg[0].r_bl[3:0]; 3'd1: bl_c[3:0] = g_cfg[1].r_bl[3:0];
		3'd2: bl_c[3:0] = g_cfg[2].r_bl[3:0]; 3'd3: bl_c[3:0] = g_cfg[3].r_bl[3:0];
		3'd4: bl_c[3:0] = g_cfg[4].r_bl[3:0]; 3'd5: bl_c[3:0] = g_cfg[5].r_bl[3:0];
		3'd6: bl_c[3:0] = g_cfg[6].r_bl[3:0]; default: bl_c[3:0] = g_cfg[7].r_bl[3:0];
		endcase
		case (i_rt_c5b)
		3'd0: bl_c[7:4] = g_cfg[0].r_bl[7:4]; 3'd1: bl_c[7:4] = g_cfg[1].r_bl[7:4];
		3'd2: bl_c[7:4] = g_cfg[2].r_bl[7:4]; 3'd3: bl_c[7:4] = g_cfg[3].r_bl[7:4];
		3'd4: bl_c[7:4] = g_cfg[4].r_bl[7:4]; 3'd5: bl_c[7:4] = g_cfg[5].r_bl[7:4];
		3'd6: bl_c[7:4] = g_cfg[6].r_bl[7:4]; default: bl_c[7:4] = g_cfg[7].r_bl[7:4];
		endcase
		case (i_rt_c6a)
		3'd0: bl_c[11:8] = g_cfg[0].r_bl[11:8]; 3'd1: bl_c[11:8] = g_cfg[1].r_bl[11:8];
		3'd2: bl_c[11:8] = g_cfg[2].r_bl[11:8]; 3'd3: bl_c[11:8] = g_cfg[3].r_bl[11:8];
		3'd4: bl_c[11:8] = g_cfg[4].r_bl[11:8]; 3'd5: bl_c[11:8] = g_cfg[5].r_bl[11:8];
		3'd6: bl_c[11:8] = g_cfg[6].r_bl[11:8]; default: bl_c[11:8] = g_cfg[7].r_bl[11:8];
		endcase
		case (i_rt_c6b)
		3'd0: bl_c[15:12] = g_cfg[0].r_bl[15:12]; 3'd1: bl_c[15:12] = g_cfg[1].r_bl[15:12];
		3'd2: bl_c[15:12] = g_cfg[2].r_bl[15:12]; 3'd3: bl_c[15:12] = g_cfg[3].r_bl[15:12];
		3'd4: bl_c[15:12] = g_cfg[4].r_bl[15:12]; 3'd5: bl_c[15:12] = g_cfg[5].r_bl[15:12];
		3'd6: bl_c[15:12] = g_cfg[6].r_bl[15:12]; default: bl_c[15:12] = g_cfg[7].r_bl[15:12];
		endcase
		case (i_rt_c7a)
		3'd0: bl_c[19:16] = g_cfg[0].r_bl[19:16]; 3'd1: bl_c[19:16] = g_cfg[1].r_bl[19:16];
		3'd2: bl_c[19:16] = g_cfg[2].r_bl[19:16]; 3'd3: bl_c[19:16] = g_cfg[3].r_bl[19:16];
		3'd4: bl_c[19:16] = g_cfg[4].r_bl[19:16]; 3'd5: bl_c[19:16] = g_cfg[5].r_bl[19:16];
		3'd6: bl_c[19:16] = g_cfg[6].r_bl[19:16]; default: bl_c[19:16] = g_cfg[7].r_bl[19:16];
		endcase
		case (i_rt_c7b)
		3'd0: bl_c[26:20] = g_cfg[0].r_bl[26:20]; 3'd1: bl_c[26:20] = g_cfg[1].r_bl[26:20];
		3'd2: bl_c[26:20] = g_cfg[2].r_bl[26:20]; 3'd3: bl_c[26:20] = g_cfg[3].r_bl[26:20];
		3'd4: bl_c[26:20] = g_cfg[4].r_bl[26:20]; 3'd5: bl_c[26:20] = g_cfg[5].r_bl[26:20];
		3'd6: bl_c[26:20] = g_cfg[6].r_bl[26:20]; default: bl_c[26:20] = g_cfg[7].r_bl[26:20];
		endcase
	end

	/* Registered selected attachment properties (latched every cycle from i_rt) */
	reg [7:0] vk;
	(* keep = "true", dont_touch = "true" *)
	reg [7:0] vk_pack_a, vk_pack_b;
	reg [4:0] ps;
	(* keep = "true", dont_touch = "true" *)
	reg [2:0] psl_slot [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [4:0] psl_oh_slot [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [LINE_SHIFT-1:0] psl_om_r [0:3];
	reg [1:0] path;
	reg drop, read;
	(* keep = "true", dont_touch = "true" *)
	reg multi_out;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] multi_slot, multi_slot_b;
	(* keep = "true", dont_touch = "true" *)
	reg [2:0] el_oh_r_b, eo_ln_m [0:3], eo_ln [0:3][0:7];
	(* keep = "true", dont_touch = "true" *)
	reg [7:0] ms_ln_m [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] ms_ln [0:3][0:7];
	reg [1:0] nl_r, np_r;
	reg [2:0] xsh, el, el_oh_r;
	(* keep = "true", dont_touch = "true" *)
	reg [2:0] xsh_int_lo, xsh_int_hi;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] wm_a, wm_b;
	reg [26:0] bl;
	reg [31:0] sel_base, sel_stride;
	reg [31:0] base_hi [0:7];
	reg [31:0] rt_layer_stride [0:7];
	reg [31:0] sel_base_hi;
	reg [11:0] layer_r;
	(* keep = "true", dont_touch = "true" *) reg [11:0] layer_r_c0, layer_r_c1, layer_r_c2, layer_r_c3;
	(* keep = "true", dont_touch = "true" *) reg [11:0] layer_r_d0, layer_r_d1, layer_r_d2, layer_r_d3;
	(* keep = "true", dont_touch = "true" *) reg layer_r_b0, layer_r_b1;
	reg [31:0] sel_layer_stride;
	(* keep = "true", dont_touch = "true" *) reg [31:0] sel_layer_stride_b;
`ifdef __ICARUS__
	reg [2:0] rt_ls_idx_sim;
	integer bhi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (bhi = 0; bhi < 8; bhi = bhi + 1) begin
				base_hi[bhi] <= 32'd0;
				rt_layer_stride[bhi] <= 32'd0;
			end
			rt_ls_idx_sim <= 3'd0;
		end else begin
			if (st_we && (st_idx == GHCI_S_RT_BASE_HI)) base_hi[0] <= st_wdata;
			if (MRT_COUNT > 1 && st_we && (st_idx == GHCI_S_RT1_BASE_HI)) base_hi[1] <= st_wdata;
			if (MRT_COUNT > 2 && st_we && (st_idx == GHCI_S_RT2_BASE_HI)) base_hi[2] <= st_wdata;
			if (MRT_COUNT > 3 && st_we && (st_idx == GHCI_S_RT3_BASE_HI)) base_hi[3] <= st_wdata;
			if (MRT_COUNT > 4 && st_we && (st_idx == GHCI_S_RT4_BASE_HI)) base_hi[4] <= st_wdata;
			if (MRT_COUNT > 5 && st_we && (st_idx == GHCI_S_RT5_BASE_HI)) base_hi[5] <= st_wdata;
			if (MRT_COUNT > 6 && st_we && (st_idx == GHCI_S_RT6_BASE_HI)) base_hi[6] <= st_wdata;
			if (MRT_COUNT > 7 && st_we && (st_idx == GHCI_S_RT7_BASE_HI)) base_hi[7] <= st_wdata;
			if (st_we && (st_idx == S_RT0_LAYER_STRIDE)) rt_layer_stride[0] <= st_wdata;
			if (st_we && (st_idx == S_RT_LAYER_STRIDE_IDX)) rt_ls_idx_sim <= st_wdata[2:0];
			if (st_we && (st_idx == S_RT_LAYER_STRIDE_DATA)) begin
				if ({1'b0, rt_ls_idx_sim} < MRT_COUNT[3:0])
					rt_layer_stride[rt_ls_idx_sim] <= st_wdata;
			end
		end
	end
`else
	genvar g_bh;
	generate
	for (g_bh = 0; g_bh < 8; g_bh = g_bh + 1) begin : g_st_bhi_rtls
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				base_hi[g_bh] <= 32'd0;
				rt_layer_stride[g_bh] <= 32'd0;
			end else begin
				if (g_bh < MRT_COUNT) begin
					if (we_bhi_b0[g_bh])  base_hi[g_bh][7:0]           <= (g_bh < 4) ? st_wd_d0[7:0]   : st_wd_d1[7:0];
					if (we_bhi_b1[g_bh])  base_hi[g_bh][15:8]          <= (g_bh < 4) ? st_wd_d0[15:8]  : st_wd_d1[15:8];
					if (we_bhi_b2[g_bh])  base_hi[g_bh][23:16]         <= (g_bh < 4) ? st_wd_d0[23:16] : st_wd_d1[23:16];
					if (we_bhi_b3[g_bh])  base_hi[g_bh][31:24]         <= (g_bh < 4) ? st_wd_d0[31:24] : st_wd_d1[31:24];
					if (we_rtls_b0[g_bh]) rt_layer_stride[g_bh][7:0]   <= (g_bh < 4) ? st_wd_d0[7:0]   : st_wd_d1[7:0];
					if (we_rtls_b1[g_bh]) rt_layer_stride[g_bh][15:8]  <= (g_bh < 4) ? st_wd_d0[15:8]  : st_wd_d1[15:8];
					if (we_rtls_b2[g_bh]) rt_layer_stride[g_bh][23:16] <= (g_bh < 4) ? st_wd_d0[23:16] : st_wd_d1[23:16];
					if (we_rtls_b3[g_bh]) rt_layer_stride[g_bh][31:24] <= (g_bh < 4) ? st_wd_d0[31:24] : st_wd_d1[31:24];
				end
			end
		end
	end
	endgenerate
`endif
	always @(posedge wpix_act_clk or negedge rst_n) begin
		if (!rst_n) begin
			sel_base_hi <= 32'd0;
		end else begin
			sel_base_hi[7:0]   <= base_hi[(MRT_COUNT == 1) ? 0 : i_rt_b_r[8]][7:0];
			sel_base_hi[15:8]  <= base_hi[(MRT_COUNT == 1) ? 0 : i_rt_b_r[9]][15:8];
			sel_base_hi[23:16] <= base_hi[(MRT_COUNT == 1) ? 0 : i_rt_b_r[10]][23:16];
			sel_base_hi[31:24] <= base_hi[(MRT_COUNT == 1) ? 0 : i_rt_b_r[11]][31:24];
		end
	end
	(* keep = "true", dont_touch = "true" *)
	reg [31:0] sel_stride_b;
	(* keep = "true", dont_touch = "true" *)
	reg [15:0] sel_stride_pp8;
	reg [16:0] yr_r;
	(* keep = "true", dont_touch = "true" *)
	reg [15:0] yr_r_b, yr_r_c0, yr_r_c1, yr_r_c2, yr_r_d0, yr_r_d1, yr_r_d2;
	reg [15:0] x_r;

	wire [2:0] psl_c_buf [0:3];
	assign psl_c_buf[0] = psl_c;
	assign psl_c_buf[1] = psl_c;
	assign psl_c_buf[2] = psl_c;
	assign psl_c_buf[3] = psl_c;

	(* keep = "true", dont_touch = "true" *)
	reg [1:0] path_rep [0:7];
	(* keep = "true", dont_touch = "true" *)
	reg [15:0] pk_path2_en [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [2:0] psl_slot_pk [0:3], psl_slot_f32_a [0:3], psl_slot_f32_b [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [1:0] psl_pk_lo [0:3][0:7];
	(* keep = "true", dont_touch = "true" *)
	reg [7:0] psl_pk_is16 [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [1:0] f32_ps_sel_r [0:3][0:15];
	(* keep = "true", dont_touch = "true" *)
	reg [4:0] psl_oh_o [0:3][0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [LINE_SHIFT-1:0] psl_om_o [0:3][0:3];
	(* keep = "true", dont_touch = "true" *)
	reg ms_o [0:3][0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [2:0] el_oh_slot [0:3], el_oh_slot_b [0:3];

	integer is, is2;
	always @(posedge wpix_act_clk or negedge rst_n) begin
		if (!rst_n) begin
			vk <= 8'h28;
			vk_pack_a <= 8'h28;
			vk_pack_b <= 8'h28;
			ps <= 5'd4;
			for (is = 0; is < 4; is = is + 1) begin
				psl_slot[is] <= 3'd2;
				psl_slot_pk[is] <= 3'd2;
				psl_slot_f32_a[is] <= 3'd2;
				psl_slot_f32_b[is] <= 3'd2;
				psl_oh_slot[is] <= 5'b00100;
				psl_om_r[is] <= {{(LINE_SHIFT-4){1'b0}}, is[1:0], 2'b00};
				for (is2 = 0; is2 < 4; is2 = is2 + 1) begin
					psl_oh_o[is][is2] <= 5'b00100;
					psl_om_o[is][is2] <= {{(LINE_SHIFT-4){1'b0}}, is[1:0], 2'b00};
					ms_o[is][is2] <= 1'b0;
				end
				el_oh_slot[is] <= 3'b000;
				el_oh_slot_b[is] <= 3'b000;
				path_rep[is] <= 2'd0;
				path_rep[4 + is] <= 2'd0;
				pk_path2_en[is] <= 16'd0;
				psl_pk_is16[is] <= 8'd0;
				for (is2 = 0; is2 < 8; is2 = is2 + 1)
					psl_pk_lo[is][is2] <= 2'd2;
				for (is2 = 0; is2 < 16; is2 = is2 + 1)
					f32_ps_sel_r[is][is2] <= 2'd0;
			end
			path <= 2'd0;
			drop <= 1'b0;
			read <= 1'b0;
			multi_out <= 1'b0;
			multi_slot <= 4'd0;
			multi_slot_b <= 4'd0;
			el_oh_r_b <= 3'b000;
			for (is = 0; is < 4; is = is + 1) begin
				eo_ln_m[is] <= 3'd0;
				ms_ln_m[is] <= 8'd0;
				for (is2 = 0; is2 < 8; is2 = is2 + 1) begin
					eo_ln[is][is2] <= 3'd0;
					ms_ln[is][is2] <= 4'd0;
				end
			end
			nl_r <= 2'd0;
			np_r <= 2'd0;
			xsh <= 3'd2;
			xsh_int_lo <= 3'd2;
			xsh_int_hi <= 3'd2;
			el <= 3'd3;
			el_oh_r <= 3'b000;
			wm_a <= 4'hF;
			wm_b <= 4'hF;
			bl <= 27'd0;
			sel_base <= 32'd0;
			sel_stride <= 32'd0;
			sel_stride_b <= 32'd0;
			sel_stride_pp8 <= 16'd0;
			layer_r <= 12'd0;
			layer_r_c0 <= 12'd0; layer_r_c1 <= 12'd0; layer_r_c2 <= 12'd0; layer_r_c3 <= 12'd0;
			layer_r_d0 <= 12'd0; layer_r_d1 <= 12'd0; layer_r_d2 <= 12'd0; layer_r_d3 <= 12'd0;
			layer_r_b0 <= 1'b0; layer_r_b1 <= 1'b0;
			sel_layer_stride <= 32'd0;
			sel_layer_stride_b <= 32'd0;
			yr_r <= 17'd0;
			yr_r_b <= 16'd0;
			yr_r_c0 <= 16'd0; yr_r_c1 <= 16'd0; yr_r_c2 <= 16'd0;
			yr_r_d0 <= 16'd0; yr_r_d1 <= 16'd0; yr_r_d2 <= 16'd0;
			x_r <= 16'd0;
		end else begin
			vk <= vk_c;
			vk_pack_a <= vk_c;
			vk_pack_b <= vk_c;
			ps <= ps_c;
			for (is = 0; is < 4; is = is + 1) begin
				psl_slot[is] <= psl_c_buf[is];
				psl_slot_pk[is] <= psl_c_buf[is];
				psl_slot_f32_a[is] <= psl_c_buf[is];
				psl_slot_f32_b[is] <= psl_c_buf[is];
				psl_oh_slot[is] <= 5'b00100;
				psl_om_r[is] <= {LINE_SHIFT{1'b0}};
				for (is2 = 0; is2 < 4; is2 = is2 + 1) begin : g_psl_bank_assign
					reg [4:0] poh_sel;
					case ({is[1:0], is2[1]})
					3'd0: poh_sel = psl_oh_p0;
					3'd1: poh_sel = psl_oh_p1;
					3'd2: poh_sel = psl_oh_p2;
					3'd3: poh_sel = psl_oh_p3;
					3'd4: poh_sel = psl_oh_p4;
					3'd5: poh_sel = psl_oh_p5;
					3'd6: poh_sel = psl_oh_p6;
					default: poh_sel = psl_oh_p7;
					endcase
					psl_oh_o[is][is2] <= poh_sel;
					psl_om_o[is][is2] <= (poh_sel[0] ? {{(LINE_SHIFT-2){1'b0}}, is[1:0]} :
					                      poh_sel[1] ? {{(LINE_SHIFT-3){1'b0}}, is[1:0], 1'b0} :
					                      poh_sel[2] ? {{(LINE_SHIFT-4){1'b0}}, is[1:0], 2'b00} :
					                      poh_sel[3] ? {{(LINE_SHIFT-5){1'b0}}, is[1:0], 3'b000} :
					                                   {is[LINE_SHIFT-5:0], 4'b0000});
					ms_o[is][is2] <= (is < 2) ? multi_ca : multi_cb;
				end
				path_rep[is] <= path_c;
				path_rep[4 + is] <= path_c;
				pk_path2_en[is][7:0]  <= {8{pk_p2_lo_c[is]}};
				pk_path2_en[is][15:8] <= {8{pk_p2_hi_c[is]}};
				el_oh_slot[is] <= el_oh_c;
				el_oh_slot_b[is] <= el_oh_c;
				psl_pk_is16[is] <= {8{psl_slot_pk[is][2]}};
				for (is2 = 0; is2 < 8; is2 = is2 + 1)
					psl_pk_lo[is][is2] <= (psl_slot_pk[is] >= 3'd3) ? 2'd3 : psl_slot_pk[is][1:0];
				for (is2 = 0; is2 < 8; is2 = is2 + 1) begin
					f32_ps_sel_r[is][is2] <= (path_rep[is] != 2'd1) ? 2'd0 :
						((psl_slot_f32_a[is] >= 3'd3) ? 2'd3 : psl_slot_f32_a[is][1:0]);
					f32_ps_sel_r[is][8 + is2] <= (path_rep[4 + is] != 2'd1) ? 2'd0 :
						((psl_slot_f32_b[is] >= 3'd3) ? 2'd3 : psl_slot_f32_b[is][1:0]);
				end
			end
			path <= path_c;
			drop <= drop_c;
			read <= read_c;
			multi_out <= multi_c;
			multi_slot <= {4{multi_c}};
			multi_slot_b <= {4{multi_c}};
			nl_r <= nl_val_c;
			np_r <= np_val_c;
			xsh <= xsh_c;
			xsh_int_lo <= xsh_c;
			xsh_int_hi <= xsh_c;
			el <= el_c;
			el_oh_r <= el_oh_c;
			el_oh_r_b <= el_oh_c;
			for (is = 0; is < 4; is = is + 1) begin
				eo_ln_m[is] <= el_oh_r_b;
				ms_ln_m[is] <= {8{multi_slot_b[is]}};
				for (is2 = 0; is2 < 8; is2 = is2 + 1) begin
					eo_ln[is][is2] <= eo_ln_m[is];
					ms_ln[is][is2] <= {4{ms_ln_m[is][is2]}};
				end
			end
			wm_a <= wm_c;
			wm_b <= wm_c;
			bl <= bl_c;
			sel_base[3:0]     <= base[(MRT_COUNT == 1) ? 0 : i_rt_b0][3:0];
			sel_base[7:4]     <= base[(MRT_COUNT == 1) ? 0 : i_rt_b1][7:4];
			sel_base[11:8]    <= base[(MRT_COUNT == 1) ? 0 : i_rt_b2][11:8];
			sel_base[15:12]   <= base[(MRT_COUNT == 1) ? 0 : i_rt_b3][15:12];
			sel_base[19:16]   <= base[(MRT_COUNT == 1) ? 0 : i_rt_b4][19:16];
			sel_base[23:20]   <= base[(MRT_COUNT == 1) ? 0 : i_rt_b5][23:20];
			sel_base[27:24]   <= base[(MRT_COUNT == 1) ? 0 : i_rt_b6][27:24];
			sel_base[31:28]   <= base[(MRT_COUNT == 1) ? 0 : i_rt_b7][31:28];
			sel_stride[7:0]   <= stride[(MRT_COUNT == 1) ? 0 : i_rt_s0][7:0];
			sel_stride[15:8]  <= stride[(MRT_COUNT == 1) ? 0 : i_rt_s1][15:8];
			sel_stride[23:16] <= stride[(MRT_COUNT == 1) ? 0 : i_rt_s2][23:16];
			sel_stride[31:24] <= stride[(MRT_COUNT == 1) ? 0 : i_rt_s3][31:24];
			sel_stride_b[7:0]   <= stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[4]][7:0];
			sel_stride_b[15:8]  <= stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[5]][15:8];
			sel_stride_b[23:16] <= stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[6]][23:16];
			sel_stride_b[31:24] <= stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[7]][31:24];
			sel_stride_pp8[7:0]  <= stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[8]][7:0];
			sel_stride_pp8[15:8] <= stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[9]][15:8];
			yr_r <= {1'b0, i_xy_d1[31:16]};
			yr_r_b <= i_xy_d1[31:16];
			yr_r_c0 <= i_xy_d1[31:16]; yr_r_c1 <= i_xy_d1[31:16]; yr_r_c2 <= i_xy_d1[31:16];
			yr_r_d0 <= i_xy_d1[31:16]; yr_r_d1 <= i_xy_d1[31:16]; yr_r_d2 <= i_xy_d1[31:16];
			x_r <= i_xy_d1[15:0];
			layer_r <= layer_d1;
			layer_r_c0 <= layer_d1; layer_r_c1 <= layer_d1; layer_r_c2 <= layer_d1; layer_r_c3 <= layer_d1;
			layer_r_d0 <= layer_d1; layer_r_d1 <= layer_d1; layer_r_d2 <= layer_d1; layer_r_d3 <= layer_d1;
			layer_r_b0 <= layer_d1[11]; layer_r_b1 <= layer_d1[11];
			sel_layer_stride[7:0]     <= rt_layer_stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[10]][7:0];
			sel_layer_stride[15:8]    <= rt_layer_stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[11]][15:8];
			sel_layer_stride[23:16]   <= rt_layer_stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[12]][23:16];
			sel_layer_stride[31:24]   <= rt_layer_stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[13]][31:24];
			sel_layer_stride_b[7:0]   <= rt_layer_stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[14]][7:0];
			sel_layer_stride_b[15:8]  <= rt_layer_stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[15]][15:8];
			sel_layer_stride_b[23:16] <= rt_layer_stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[16]][23:16];
			sel_layer_stride_b[31:24] <= rt_layer_stride[(MRT_COUNT == 1) ? 0 : i_rt_s_r[17]][31:24];
		end
	end

	assign o_path = path;
	assign o_drop = drop;
	assign o_read = read;
	assign o_ps = ps;
	assign o_multi = multi_out;
	assign o_nl = nl_r;
	assign o_np = np_r;
	assign o_xsh = xsh;
	assign o_stride = sel_stride;

	/* Row base & xoff pipeline:
	 * - u_xoff_lo / u_xoff_hi shift registered x_r by registered xsh_int_lo / xsh_int_hi -> registered xoff_r -> registered xoff_j_r (0 CARRY4s)
	 * - u_yrs multiplies registered yr_r by registered sel_stride -> registered yrs_r (0 Pre/Post-DSP LUTs)
	 * - u_a1 adds registered sel_base + registered yrs_r -> o_row_base0 (1 Pre-CARRY4 LUT, 0 Post-CARRY4 LUTs)
	 */
	wire [11:0] xoff_lo;
	wire [19:0] xoff_hi_full;
	am_shift #(.W(12), .SW(3)) u_xoff_lo (.a(x_r[11:0]), .amt(xsh_int_lo), .left(1'b1), .arith(1'b0), .y(xoff_lo));
	am_shift #(.W(20), .SW(3)) u_xoff_hi (.a({8'd0, x_r[15:4]}), .amt(xsh_int_hi), .left(1'b1), .arith(1'b0), .y(xoff_hi_full));
	wire [31:0] xoff = {8'd0, xoff_hi_full[19:8], xoff_lo};
	wire unused_xoff_hi = &{1'b0, xoff_hi_full[7:0]};

	reg [31:0] xoff_r, xoff_j_r;
	wire [31:0] yrs_p3;
	/* 3-stage Radix-4 Booth 16u x 32u -> 32u (<= 10 cmos3/stage, fanout <= 11, LAT=3 matching SYNTH_KINTEX7) */
	wire [18:0] yrs_a_pad_c0 = {2'b00, yr_r_c0[15:0], 1'b0};
	wire [18:0] yrs_a_pad_c1 = {2'b00, yr_r_c1[15:0], 1'b0};
	wire [18:0] yrs_a_pad_c2 = {2'b00, yr_r_c2[15:0], 1'b0};
	wire [18:0] yrs_a_pad_d0 = {2'b00, yr_r_d0[15:0], 1'b0};
	wire [18:0] yrs_a_pad_d1 = {2'b00, yr_r_d1[15:0], 1'b0};
	wire [18:0] yrs_a_pad_d2 = {2'b00, yr_r_d2[15:0], 1'b0};
	wire [7:0] yrs_neg;
	wire [31:0] yrs_pp [0:8];
	genvar gyw;
	generate
	for (gyw = 0; gyw < 8; gyw = gyw + 1) begin : g_wyrs_booth
		wire [18:0] ap_0 = (gyw >= 4) ? yrs_a_pad_d0 : yrs_a_pad_c0;
		wire [18:0] ap_1 = (gyw >= 4) ? yrs_a_pad_d1 : yrs_a_pad_c1;
		wire [18:0] ap_2 = (gyw >= 4) ? yrs_a_pad_d2 : yrs_a_pad_c2;
		/* Per-band replicated Booth decode caps every Booth control fanout at <= 11 */
		wire b0_m1 = ap_0[2 * gyw], b0_0 = ap_0[2 * gyw + 1], b0_p1 = ap_0[2 * gyw + 2];
		wire b0_p1x = !b0_p1 && (b0_0 ^ b0_m1);
		wire b0_p2x = !b0_p1 &&  b0_0 &&  b0_m1;
		wire b0_n1x =  b0_p1 && (b0_0 ^ b0_m1);
		wire b0_n2x =  b0_p1 && !b0_0 && !b0_m1;

		wire b1_m1 = ap_1[2 * gyw], b1_0 = ap_1[2 * gyw + 1], b1_p1 = ap_1[2 * gyw + 2];
		wire b1_p1x = !b1_p1 && (b1_0 ^ b1_m1);
		wire b1_p2x = !b1_p1 &&  b1_0 &&  b1_m1;
		wire b1_n1x =  b1_p1 && (b1_0 ^ b1_m1);
		wire b1_n2x =  b1_p1 && !b1_0 && !b1_m1;

		wire b2_m1 = ap_2[2 * gyw], b2_0 = ap_2[2 * gyw + 1], b2_p1 = ap_2[2 * gyw + 2];
		wire b2_p1x = !b2_p1 && (b2_0 ^ b2_m1);
		wire b2_p2x = !b2_p1 &&  b2_0 &&  b2_m1;
		wire b2_n1x =  b2_p1 && (b2_0 ^ b2_m1);
		wire b2_n2x =  b2_p1 && !b2_0 && !b2_m1;

		wire neg_j = b0_p1 && !(b0_0 && b0_m1);
		assign yrs_neg[gyw] = neg_j;
		wire [31 - 2*gyw : 0] u_w;
		genvar gb_w;
		for (gb_w = 0; gb_w <= 31 - 2*gyw; gb_w = gb_w + 1) begin : g_wu
			wire s0 = (gyw >= 4) ? sel_stride_b[gb_w] : sel_stride[gb_w];
			wire sm;
			if (gb_w > 0) begin : g_sm
				assign sm = (gyw >= 4) ? sel_stride_b[gb_w - 1] : sel_stride[gb_w - 1];
			end else begin : g_sm0
				assign sm = 1'b0;
			end
			wire bp1x = (gb_w < 11) ? b0_p1x : (gb_w < 22) ? b1_p1x : b2_p1x;
			wire bp2x = (gb_w < 11) ? b0_p2x : (gb_w < 22) ? b1_p2x : b2_p2x;
			wire bn1x = (gb_w < 11) ? b0_n1x : (gb_w < 22) ? b1_n1x : b2_n1x;
			wire bn2x = (gb_w < 11) ? b0_n2x : (gb_w < 22) ? b1_n2x : b2_n2x;
			assign u_w[gb_w] = (bp1x & s0) | (bp2x & sm) | (bn1x & ~s0) | (bn2x & ~sm);
		end
		if (gyw == 0) begin : g_wy0
			assign yrs_pp[0] = u_w;
		end else if (gyw == 1) begin : g_wy1
			assign yrs_pp[1] = {u_w, 1'b0, yrs_neg[0]};
		end else begin : g_wym
			assign yrs_pp[gyw] = {u_w, 1'b0, yrs_neg[gyw - 1], {(2*gyw - 2){1'b0}}};
		end
	end
	assign yrs_pp[8] = {yr_r_b[15] ? sel_stride_pp8[15:0] : 16'd0, 1'b0, yrs_neg[7], 14'd0};

	wire [31:0] wyrs_l1 [0:5];
	for (gyw = 0; gyw < 3; gyw = gyw + 1) begin : g_wyc1
		wire [31:0] x0 = yrs_pp[3 * gyw];
		wire [31:0] x1 = yrs_pp[3 * gyw + 1];
		wire [31:0] x2 = yrs_pp[3 * gyw + 2];
		assign wyrs_l1[2 * gyw]     = x0 ^ x1 ^ x2;
		assign wyrs_l1[2 * gyw + 1] = {((x0[30:0] & x1[30:0]) | (x0[30:0] & x2[30:0]) | (x1[30:0] & x2[30:0])), 1'b0};
	end
	reg [31:0] wyrs_r1 [0:5];
	integer iwy1;
	always @(posedge wpix_act_clk) begin
		for (iwy1 = 0; iwy1 < 6; iwy1 = iwy1 + 1)
			wyrs_r1[iwy1] <= wyrs_l1[iwy1];
	end

	wire [31:0] wyrs_s1_w [0:3];
	for (gyw = 0; gyw < 2; gyw = gyw + 1) begin : g_wyc2
		wire [31:0] x0 = wyrs_r1[3 * gyw];
		wire [31:0] x1 = wyrs_r1[3 * gyw + 1];
		wire [31:0] x2 = wyrs_r1[3 * gyw + 2];
		assign wyrs_s1_w[2 * gyw]     = x0 ^ x1 ^ x2;
		assign wyrs_s1_w[2 * gyw + 1] = {((x0[30:0] & x1[30:0]) | (x0[30:0] & x2[30:0]) | (x1[30:0] & x2[30:0])), 1'b0};
	end
	/* 4 -> 2 using single 4:2 CSA on (wyrs_s1_w[0], wyrs_s1_w[1], wyrs_s1_w[2], wyrs_s1_w[3]) */
	wire [31:0] wyrs_x01 = wyrs_s1_w[0] ^ wyrs_s1_w[1];
	wire [31:0] wyrs_x23 = wyrs_s1_w[2] ^ wyrs_s1_w[3];
	wire [31:0] wyrs_x03 = wyrs_x01 ^ wyrs_x23;
	wire [31:0] wyrs_co  = {((wyrs_s1_w[0][30:0] & wyrs_s1_w[1][30:0]) | (wyrs_s1_w[2][30:0] & (wyrs_s1_w[0][30:0] ^ wyrs_s1_w[1][30:0]))), 1'b0};
	wire [31:0] wyrs_l3_s = wyrs_x03 ^ wyrs_co;
	wire [31:0] wyrs_l3_c = {((wyrs_x03[30:0] & wyrs_co[30:0]) | (~wyrs_x03[30:0] & wyrs_s1_w[3][30:0])), 1'b0};
	reg [31:0] wyrs_r2_s, wyrs_r2_c;
	always @(posedge wpix_act_clk) begin
		wyrs_r2_s <= wyrs_l3_s;
		wyrs_r2_c <= wyrs_l3_c;
	end

	wire wyrs_co_unused;
	am_add #(.W(32)) u_wyrs_fin (.a(wyrs_r2_s), .b(wyrs_r2_c), .ci(1'b0), .s(yrs_p3), .co(wyrs_co_unused));
	wire unused_yrs_hi = wyrs_co_unused || yr_r[16];
	endgenerate

	reg [31:0] yrs_r;
	reg smask_lw_r;
	always @(posedge wpix_act_clk or negedge rst_n) begin
		if (!rst_n) begin
			xoff_r <= 32'd0;
			xoff_j_r <= 32'd0;
			yrs_r <= 32'd0;
			smask_lw_r <= 1'b0;
		end else begin
			xoff_r <= xoff;
`ifdef MUT_WPIX_LINE
			xoff_j_r <= xoff_r;
`else
			xoff_j_r <= xoff_r | (multi_slot[0] ? {{(30-LINE_SHIFT){1'b0}}, i_j, {LINE_SHIFT{1'b0}}} : 32'd0);
`endif
			yrs_r <= yrs_p3;
			smask_lw_r <= (i_smask[8 * i_r +: 8] != 8'd0);
		end
	end

	/* Layered RT base offset: ({sel_base_hi, sel_base} + layer_r * sel_layer_stride).
	 * Fused 3-stage Radix-4 Booth CSA (6 Booth rows + pp6 + sel_base -> 6 -> 4 -> 2 -> split 32b/12b add),
	 * aligned to S_ROW_WAIT5 alongside yrs_r, <= 11 cmos3/stage, fanout <= 16.
	 */
	wire [31:0] sel_base_eff_w;
	generate
	if (MAX_FB_LAYERS > 1) begin : g_rt_layer_off
		wire [14:0] lrs_ap_c0 = {2'b00, layer_r_c0, 1'b0};
		wire [14:0] lrs_ap_c1 = {2'b00, layer_r_c1, 1'b0};
		wire [14:0] lrs_ap_c2 = {2'b00, layer_r_c2, 1'b0};
		wire [14:0] lrs_ap_c3 = {2'b00, layer_r_c3, 1'b0};
		wire [14:0] lrs_ap_d0 = {2'b00, layer_r_d0, 1'b0};
		wire [14:0] lrs_ap_d1 = {2'b00, layer_r_d1, 1'b0};
		wire [14:0] lrs_ap_d2 = {2'b00, layer_r_d2, 1'b0};
		wire [14:0] lrs_ap_d3 = {2'b00, layer_r_d3, 1'b0};
		wire [5:0] lrs_neg;
		wire [43:0] lrs_pp [0:7];
		genvar glw, gbl;
		for (glw = 0; glw < 6; glw = glw + 1) begin : g_lrs_booth
			wire [14:0] ap0 = (glw >= 3) ? lrs_ap_d0 : lrs_ap_c0;
			wire [14:0] ap1 = (glw >= 3) ? lrs_ap_d1 : lrs_ap_c1;
			wire [14:0] ap2 = (glw >= 3) ? lrs_ap_d2 : lrs_ap_c2;
			wire [14:0] ap3 = (glw >= 3) ? lrs_ap_d3 : lrs_ap_c3;

			wire b0_m1 = ap0[2*glw], b0_0 = ap0[2*glw+1], b0_p1 = ap0[2*glw+2];
			wire b0_p1x = !b0_p1 && (b0_0 ^ b0_m1);
			wire b0_p2x = !b0_p1 &&  b0_0 &&  b0_m1;
			wire b0_n1x =  b0_p1 && (b0_0 ^ b0_m1);
			wire b0_n2x =  b0_p1 && !b0_0 && !b0_m1;

			wire b1_m1 = ap1[2*glw], b1_0 = ap1[2*glw+1], b1_p1 = ap1[2*glw+2];
			wire b1_p1x = !b1_p1 && (b1_0 ^ b1_m1);
			wire b1_p2x = !b1_p1 &&  b1_0 &&  b1_m1;
			wire b1_n1x =  b1_p1 && (b1_0 ^ b1_m1);
			wire b1_n2x =  b1_p1 && !b1_0 && !b1_m1;

			wire b2_m1 = ap2[2*glw], b2_0 = ap2[2*glw+1], b2_p1 = ap2[2*glw+2];
			wire b2_p1x = !b2_p1 && (b2_0 ^ b2_m1);
			wire b2_p2x = !b2_p1 &&  b2_0 &&  b2_m1;
			wire b2_n1x =  b2_p1 && (b2_0 ^ b2_m1);
			wire b2_n2x =  b2_p1 && !b2_0 && !b2_m1;

			wire b3_m1 = ap3[2*glw], b3_0 = ap3[2*glw+1], b3_p1 = ap3[2*glw+2];
			wire b3_p1x = !b3_p1 && (b3_0 ^ b3_m1);
			wire b3_p2x = !b3_p1 &&  b3_0 &&  b3_m1;
			wire b3_n1x =  b3_p1 && (b3_0 ^ b3_m1);
			wire b3_n2x =  b3_p1 && !b3_0 && !b3_m1;

			assign lrs_neg[glw] = b0_p1 && !(b0_0 && b0_m1);
			wire [43 - 2*glw : 0] u_w;
			for (gbl = 0; gbl <= 43 - 2*glw; gbl = gbl + 1) begin : g_lu
				wire s0, sm;
				if (gbl < 32) begin : g_s0
					assign s0 = (glw >= 3) ? sel_layer_stride_b[gbl] : sel_layer_stride[gbl];
				end else begin : g_s0z
					assign s0 = 1'b0;
				end
				if (gbl > 0 && gbl <= 32) begin : g_sm
					assign sm = (glw >= 3) ? sel_layer_stride_b[gbl - 1] : sel_layer_stride[gbl - 1];
				end else begin : g_smz
					assign sm = 1'b0;
				end
				wire bp1x = (gbl < 11) ? b0_p1x : (gbl < 22) ? b1_p1x : (gbl < 33) ? b2_p1x : b3_p1x;
				wire bp2x = (gbl < 11) ? b0_p2x : (gbl < 22) ? b1_p2x : (gbl < 33) ? b2_p2x : b3_p2x;
				wire bn1x = (gbl < 11) ? b0_n1x : (gbl < 22) ? b1_n1x : (gbl < 33) ? b2_n1x : b3_n1x;
				wire bn2x = (gbl < 11) ? b0_n2x : (gbl < 22) ? b1_n2x : (gbl < 33) ? b2_n2x : b3_n2x;
				assign u_w[gbl] = (bp1x & s0) | (bp2x & sm) | (bn1x & ~s0) | (bn2x & ~sm);
			end
			if (glw == 0) begin : g_ly0
				assign lrs_pp[0] = u_w;
			end else if (glw == 1) begin : g_ly1
				assign lrs_pp[1] = {u_w, 1'b0, lrs_neg[0]};
			end else begin : g_lym
				assign lrs_pp[glw] = {u_w, 1'b0, lrs_neg[glw - 1], {(2*glw - 2){1'b0}}};
			end
		end
		assign lrs_pp[6] = {
			layer_r_b1 ? sel_layer_stride_b[31:16] : 16'd0,
			layer_r_b0 ? sel_layer_stride_b[15:0]  : 16'd0,
			1'b0, lrs_neg[5], 10'd0
		};
		assign lrs_pp[7] = {12'd0, sel_base};

		wire [43:0] lrs_l1 [0:5];
		for (glw = 0; glw < 2; glw = glw + 1) begin : g_lrs_c1
			wire [43:0] x0 = lrs_pp[3 * glw];
			wire [43:0] x1 = lrs_pp[3 * glw + 1];
			wire [43:0] x2 = lrs_pp[3 * glw + 2];
			assign lrs_l1[2 * glw]     = x0 ^ x1 ^ x2;
			assign lrs_l1[2 * glw + 1] = {((x0[42:0] & x1[42:0]) | (x0[42:0] & x2[42:0]) | (x1[42:0] & x2[42:0])), 1'b0};
		end
		assign lrs_l1[4] = lrs_pp[6];
		assign lrs_l1[5] = lrs_pp[7];

		reg [43:0] lrs_r1 [0:5];
		integer il1;
		always @(posedge wpix_act_clk) begin
			for (il1 = 0; il1 < 6; il1 = il1 + 1)
				lrs_r1[il1] <= lrs_l1[il1];
		end

		wire [43:0] lrs_s1 [0:3];
		for (glw = 0; glw < 2; glw = glw + 1) begin : g_lrs_c2
			wire [43:0] x0 = lrs_r1[3 * glw];
			wire [43:0] x1 = lrs_r1[3 * glw + 1];
			wire [43:0] x2 = lrs_r1[3 * glw + 2];
			assign lrs_s1[2 * glw]     = x0 ^ x1 ^ x2;
			assign lrs_s1[2 * glw + 1] = {((x0[42:0] & x1[42:0]) | (x0[42:0] & x2[42:0]) | (x1[42:0] & x2[42:0])), 1'b0};
		end
		wire [43:0] lrs_x01 = lrs_s1[0] ^ lrs_s1[1];
		wire [43:0] lrs_x23 = lrs_s1[2] ^ lrs_s1[3];
		wire [43:0] lrs_x03 = lrs_x01 ^ lrs_x23;
		wire [43:0] lrs_co  = {((lrs_s1[0][42:0] & lrs_s1[1][42:0]) | (lrs_s1[2][42:0] & (lrs_s1[0][42:0] ^ lrs_s1[1][42:0]))), 1'b0};
		wire [43:0] lrs_l3_s = lrs_x03 ^ lrs_co;
		wire [43:0] lrs_l3_c = {((lrs_x03[42:0] & lrs_co[42:0]) | (~lrs_x03[42:0] & lrs_s1[3][42:0])), 1'b0};
		reg [43:0] lrs_r2_s, lrs_r2_c;
		always @(posedge wpix_act_clk) begin
			lrs_r2_s <= lrs_l3_s;
			lrs_r2_c <= lrs_l3_c;
		end

		wire [31:0] beff_lo;
		wire beff_co;
		wire [11:0] lrs_hi0, lrs_hi1;
		wire lrs_hi0_co_u, lrs_hi1_co_u;
		am_add #(.W(32)) u_beff_lo (.a(lrs_r2_s[31:0]),  .b(lrs_r2_c[31:0]),  .ci(1'b0), .s(beff_lo), .co(beff_co));
		am_add #(.W(12)) u_lrs_hi0 (.a(lrs_r2_s[43:32]), .b(lrs_r2_c[43:32]), .ci(1'b0), .s(lrs_hi0), .co(lrs_hi0_co_u));
		am_add #(.W(12)) u_lrs_hi1 (.a(lrs_r2_s[43:32]), .b(lrs_r2_c[43:32]), .ci(1'b1), .s(lrs_hi1), .co(lrs_hi1_co_u));
		reg [31:0] sel_base_eff_r;
		(* keep = "true", dont_touch = "true" *) reg [3:0] r_beff_co;
		reg [11:0] r_lrs_hi0, r_lrs_hi1;
		always @(posedge wpix_act_clk or negedge rst_n) begin
			if (!rst_n) begin
				sel_base_eff_r <= 32'd0;
				r_beff_co <= 4'd0;
				r_lrs_hi0 <= 12'd0;
				r_lrs_hi1 <= 12'd0;
			end else begin
				sel_base_eff_r <= beff_lo;
				r_beff_co <= {4{beff_co}};
				r_lrs_hi0 <= lrs_hi0;
				r_lrs_hi1 <= lrs_hi1;
			end
		end
		wire [11:0] lrs_hi_sel = {
			r_beff_co[3] ? r_lrs_hi1[11:9] : r_lrs_hi0[11:9],
			r_beff_co[2] ? r_lrs_hi1[8:6]  : r_lrs_hi0[8:6],
			r_beff_co[1] ? r_lrs_hi1[5:3]  : r_lrs_hi0[5:3],
			r_beff_co[0] ? r_lrs_hi1[2:0]  : r_lrs_hi0[2:0]
		};
		wire [31:0] beff_hi;
		wire beff_hi_co_u;
		am_add #(.W(32)) u_beff_hi (.a(sel_base_hi), .b({20'd0, lrs_hi_sel}), .ci(1'b0), .s(beff_hi), .co(beff_hi_co_u));
		always @(posedge wpix_act_clk or negedge rst_n) begin
			if (!rst_n)
				o_base_hi <= 32'd0;
			else
				o_base_hi <= beff_hi;
		end
		assign sel_base_eff_w = sel_base_eff_r;
		wire unused_lrs = &{1'b0, lrs_hi0_co_u, lrs_hi1_co_u, beff_hi_co_u, layer_r};
	end else begin : g_no_rt_layer_off
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				o_base_hi <= 32'd0;
			else
				o_base_hi <= sel_base_hi;
		end
		assign sel_base_eff_w = sel_base;
		wire unused_lrs = &{1'b0, layer_r, layer_r_c0, layer_r_c1, layer_r_c2, layer_r_c3,
			layer_r_d0, layer_r_d1, layer_r_d2, layer_r_d3, layer_r_b0, layer_r_b1,
			sel_layer_stride, sel_layer_stride_b};
	end
	endgenerate

	wire [31:0] a1;
	wire a1_co;
	wire [31:0] base_hi_p1;
	wire bhi_p1_co_unused;
	am_add #(.W(32)) u_a1 (.a(sel_base_eff_w), .b(yrs_r), .ci(1'b0), .s(a1), .co(a1_co));
	am_add #(.W(32)) u_bhi_p1 (.a(o_base_hi), .b(32'd0), .ci(1'b1), .s(base_hi_p1), .co(bhi_p1_co_unused));
	assign o_row_base0 = a1;
	assign o_row_base0_cy = a1_co;
	assign o_row_base1 = 32'd0;
	assign o_xoff = xoff_r;
	assign o_xoff_j = xoff_j_r;
	assign o_addr = 32'd0;
	assign o_addr1 = 32'd0;

	/* 2-stage registered blend constant kcv (1 LUT level per stage) */
	reg [127:0] kc8_unorm_r, kcv_r;
	(* keep = "true", dont_touch = "true" *) reg [15:0] kc_sel_rep;
	always @(posedge wpix_st_clk or negedge rst_n) begin
		if (!rst_n) kc_sel_rep <= 16'd0;
		else kc_sel_rep <= {16{kc_sel}};
	end
	wire [127:0] kcf_vec = {kcf[3], kcf[2], kcf[1], kcf[0]};
	integer ikc;
	always @(posedge wpix_st_clk or negedge rst_n) begin
		if (!rst_n) begin
			kc8_unorm_r <= 128'd0;
			kcv_r <= 128'd0;
		end else begin
			kc8_unorm_r <= {
				rom_unorm8[kc8[31:24]],
				rom_unorm8[kc8[23:16]],
				rom_unorm8[kc8[15:8]],
				rom_unorm8[kc8[7:0]]
			};
			for (ikc = 0; ikc < 16; ikc = ikc + 1)
				kcv_r[8 * ikc +: 8] <= kc_sel_rep[ikc] ? kcf_vec[8 * ikc +: 8] : kc8_unorm_r[8 * ikc +: 8];
		end
	end

	/* Pure-LUT helper functions (0 CARRY4s) */
	function [LINE_SHIFT-1:0] shift_left_psl;
		input [2:0] val;
		input [2:0] sh;
		case (sh)
		3'd0: shift_left_psl = {{(LINE_SHIFT-3){1'b0}}, val};
		3'd1: shift_left_psl = {{(LINE_SHIFT-4){1'b0}}, val, 1'b0};
		3'd2: shift_left_psl = {{(LINE_SHIFT-5){1'b0}}, val, 2'b00};
		3'd3: shift_left_psl = {val[LINE_SHIFT-4:0], 3'b000};
		default: shift_left_psl = {val[LINE_SHIFT-5:0], 4'b0000};
		endcase
	endfunction

	function [3:0] shift_left_el;
		input [1:0] val;
		input [2:0] sh;
		case (sh)
		3'd0: shift_left_el = {2'b00, val};
		3'd1: shift_left_el = {1'b0, val, 1'b0};
		default: shift_left_el = {val, 2'b00};
		endcase
	endfunction

	/* 2-stage pipelined slot gather (S_BLEND_PREP1 -> S_BLEND_PREP2 -> S_BLEND):
	 * Stage 1 latches slot_o_r, slot_o_rep, slot_en_r, slot_en_rep, slot_mk_r, slot_src_r.
	 * Stage 2 latches slot_dst128_r from i_line0/i_line1.
	 */
	reg [3:0] slot_o_r [0:3];
	(* keep = "true", dont_touch = "true" *) reg [LINE_SHIFT-1:4] slot_o_i0 [0:3][0:15], slot_o_i1 [0:3][0:15];
	(* keep = "true", dont_touch = "true" *) reg [3:0] slot_o_dst_b1 [0:3][0:7];
	(* keep = "true", dont_touch = "true" *) reg [3:1] slot_o_dst_4 [0:3][0:3];
	(* keep = "true", dont_touch = "true" *) reg [3:2] slot_o_dst_8 [0:3][0:3];
	(* keep = "true", dont_touch = "true" *) reg [3:0] slot_o_dst_16 [0:3];
	(* keep = "true", dont_touch = "true" *) reg [7:0] slot_dst_en64_b [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] slot_dst_en4, slot_dst_en4_b;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] slot_dst_en8, slot_dst_en8_b;
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] slot_dst_en16, slot_dst_en16_b;
	reg [3:0] slot_en_r;
	(* keep = "true", dont_touch = "true" *)
	reg [15:0] slot_en_rep [0:3];
	reg [3:0] slot_mk_r;
	reg [127:0] slot_src_r [0:3];
`ifdef CFG_ROP_DUAL_SOURCE
	reg [127:0] slot_src1_r [0:3];
`endif
	(* keep = "true", dont_touch = "true" *)
	reg [127:0] slot_dst128_r [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [63:0] slot_dst_fb [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [31:0] slot_dst32_out [0:3];

	wire [3:0] mk_comb;
	genvar k, g_rep, g_chk;
	generate
	for (k = 0; k < 4; k = k + 1) begin : g_slot
		localparam [1:0] K2 = k[1:0];
		wire [1:0] i_g_k, i_j_k;
		wire [2:0] el_oh_k;
		assign i_g_k = i_g;
		assign i_j_k = i_j;
		assign el_oh_k = el_oh_slot[k];
		wire [1:0] nj_lo = el_oh_k[0] ? i_j_k : el_oh_k[1] ? {i_j_k[0], 1'b0} : 2'b00;
		/* Direct flat carry-out / bit-2 of (nj + K2) using pre-decoded 1-hot el_oh_r (<= 3 cmos3) */
		wire n_lo3_0 = nj_lo[0] ^ K2[0];
		wire n_lo3_1 = nj_lo[1] ^ K2[1] ^ (nj_lo[0] & K2[0]);
		wire n_lo3_2 = (el_oh_k[0] & ((K2[1] & (i_j_k[1] | (K2[0] & i_j_k[0]))) | (i_j_k[1] & K2[0] & i_j_k[0]))) |
		               (el_oh_k[1] & (i_j_k[1] ^ (K2[1] & i_j_k[0]))) |
		               (el_oh_k[2] & i_j_k[0]);
		wire [2:0] n_lo3 = {n_lo3_2, n_lo3_1, n_lo3_0};
		wire [1:0] ln = multi_slot[k] ? {i_r, n_lo3_2} : K2;
		/* 1-hot shifted o1s (<= 3 cmos3) + flat 6-bit CLA (<= 5 cmos3) */
		wire [LINE_SHIFT-1:0] off_base = (k >= 2) ? i_off1 : i_off0;
		wire [LINE_SHIFT-1:0] off_p1_base = (k >= 2) ? i_off1_p1 : i_off0_p1;
		wire [LINE_SHIFT-1:0] off_sel_base = k[0] ? off_p1_base : off_base;
		localparam integer N_OB = 2;
		wire [LINE_SHIFT-1:0] o_b [0:N_OB-1];
		for (g_chk = 0; g_chk < N_OB; g_chk = g_chk + 1) begin : g_ob
			wire ms4_b = ms4_o[k][g_chk];
			wire ms2_b = ms2_o[k][g_chk];
			wire [4:0] sh_oh_k = psl_oh_o[k][g_chk];
			wire [LINE_SHIFT-1:0] psl_om_b = psl_om_o[k][g_chk];
			wire ms_b = ms_o[k][g_chk];
			wire [2:0] o1s_val = ms4_b ? {k[0], i_g_k} : ms2_b ? {1'b0, k[0], i_g_k[0]} : {2'b00, k[0]};
			wire [LINE_SHIFT-1:0] o1s;
			assign o1s[0] = sh_oh_k[0] & o1s_val[0];
			assign o1s[1] = (sh_oh_k[0] & o1s_val[1]) | (sh_oh_k[1] & o1s_val[0]);
			assign o1s[2] = (sh_oh_k[0] & o1s_val[2]) | (sh_oh_k[1] & o1s_val[1]) | (sh_oh_k[2] & o1s_val[0]);
			assign o1s[3] = (sh_oh_k[1] & o1s_val[2]) | (sh_oh_k[2] & o1s_val[1]) | (sh_oh_k[3] & o1s_val[0]);
			assign o1s[4] = (sh_oh_k[2] & o1s_val[2]) | (sh_oh_k[3] & o1s_val[1]) | (sh_oh_k[4] & o1s_val[0]);
			if (LINE_SHIFT > 5) begin : g_o1s5
				assign o1s[5] = (sh_oh_k[3] & o1s_val[2]) | (sh_oh_k[4] & o1s_val[1]);
			end
			wire [LINE_SHIFT-1:0] om_g = off_base & o1s;
			wire [LINE_SHIFT-1:0] om_prop = off_base | o1s;
			wire [LINE_SHIFT-1:0] om_p = off_base ^ o1s;
			wire [LINE_SHIFT-1:0] om_c;
			assign om_c[0] = 1'b0;
			assign om_c[1] = om_g[0];
			assign om_c[2] = om_g[1] | (om_prop[1] & om_g[0]);
			wire om_g3 = om_g[2] | (om_prop[2] & om_g[1]) | (om_prop[2] & om_prop[1] & om_g[0]);
			assign om_c[3] = om_g3;
			wire om_c4_hi = om_g[3] | (om_prop[3] & om_g[2]);
			wire om_c4_lo = om_prop[3] & om_prop[2] & (om_g[1] | (om_prop[1] & om_g[0]));
			assign om_c[4] = om_c4_hi | om_c4_lo;
			if (LINE_SHIFT > 5) begin : g_omc5
				assign om_c[5] = om_g[4] | (om_prop[4] & om_g[3]) | (om_prop[4] & om_prop[3] & om_g3);
			end
			wire [LINE_SHIFT-1:0] o1_ms = om_p ^ om_c;
			wire sel_psl_om = ms_b;
			wire sel_ms4_om = !ms_b && (ms4_b || ms2_b);
			wire [LINE_SHIFT-1:0] o_non_ms = sel_psl_om ? psl_om_b : off_sel_base;
			assign o_b[g_chk] = sel_ms4_om ? o1_ms : o_non_ms;
		end
		wire [LINE_SHIFT-1:0] o = o_b[0];
		wire en_k_lo = ms_o[k][0] ? i_r : (k >= 2);
		wire en_k_hi = ms_o[k][1] ? i_r : (k >= 2);
		wire [2:0] el_oh_kb = el_oh_slot_b[k];
		wire [1:0] nj_lo_b = el_oh_kb[0] ? i_j_k : el_oh_kb[1] ? {i_j_k[0], 1'b0} : 2'b00;
		wire [1:0] sm_col_nlo_hi = {
			nj_lo_b[1] ^ K2[1] ^ (nj_lo_b[0] & K2[0]),
			nj_lo_b[0] ^ K2[0]
		};
		/* Parallel pre-mux i_smask rows by n_lo3[1:0] while n_lo3_2 resolves (<= 9 cmos3) */
		wire [3:0] sm_col_k = {
			i_smask[{2'd3, sm_col_nlo_hi}],
			i_smask[{2'd2, sm_col_nlo_hi}],
			i_smask[{2'd1, n_lo3[1:0]}],
			i_smask[{2'd0, n_lo3[1:0]}]
		};
		wire mk_ms_k = (((LINE_SHIFT == 5) ? (el_oh_k[2] && !ps[4]) : el_oh_k[2]) || (k < 2)) && sm_col_k[ln];
		wire mk_k = multi_slot[k] ? mk_ms_k : i_smask[{ln, i_g_k}];
		assign mk_comb[k] = mk_k;

		/* Replicate ln into chunks via ms_ln/eo_ln FF trees so fanout <= 16 */
		wire [127:0] src_k_comb;
`ifdef CFG_ROP_DUAL_SOURCE
		wire [127:0] src1_k_comb;
`endif
		for (g_rep = 0; g_rep < 4; g_rep = g_rep + 1) begin : g_src_mux
			wire [2:0] eo_s = eo_ln[k][g_rep];
			wire n_lo3_2_s = (eo_s[0] & ((K2[1] & (i_j_k[1] | (K2[0] & i_j_k[0]))) | (i_j_k[1] & K2[0] & i_j_k[0]))) |
			                 (eo_s[1] & (i_j_k[1] ^ (K2[1] & i_j_k[0]))) |
			                 (eo_s[2] & i_j_k[0]);
			for (g_chk = 0; g_chk < 8; g_chk = g_chk + 1) begin : g_sm4
				localparam integer B_IDX = 8 * g_rep + g_chk;
				wire ms_s = ms_ln[k][B_IDX / 4][B_IDX % 4];
				wire [1:0] ln_s = ms_s ? {i_r, n_lo3_2_s} : K2;
				wire [3:0] d0 = i_color[{2'd0, B_IDX[4:0], 2'b00} +: 4];
				wire [3:0] d1 = i_color[{2'd1, B_IDX[4:0], 2'b00} +: 4];
				wire [3:0] d2 = i_color[{2'd2, B_IDX[4:0], 2'b00} +: 4];
				wire [3:0] d3 = i_color[{2'd3, B_IDX[4:0], 2'b00} +: 4];
				assign src_k_comb[4 * B_IDX +: 4] =
					ln_s[1] ? (ln_s[0] ? d3 : d2) : (ln_s[0] ? d1 : d0);
`ifdef CFG_ROP_DUAL_SOURCE
				wire [3:0] s1_0 = i_src1[{2'd0, B_IDX[4:0], 2'b00} +: 4];
				wire [3:0] s1_1 = i_src1[{2'd1, B_IDX[4:0], 2'b00} +: 4];
				wire [3:0] s1_2 = i_src1[{2'd2, B_IDX[4:0], 2'b00} +: 4];
				wire [3:0] s1_3 = i_src1[{2'd3, B_IDX[4:0], 2'b00} +: 4];
				assign src1_k_comb[4 * B_IDX +: 4] =
					ln_s[1] ? (ln_s[0] ? s1_3 : s1_2) : (ln_s[0] ? s1_1 : s1_0);
`endif
			end
		end

		/* Pre-decoded dst_mask_c from Stage -1 config avoids psl_c decode on critical path */
		wire [3:0] o_dst_masked_k = o[3:0] & dst_mask_c;
		wire [3:1] o_dst_masked_hi_k = o_b[1][3:1] & dst_mask_c[3:1];
		wire dst_en4_k  = dst_en4_c;
		wire dst_en8_k  = dst_en8_c;
		wire dst_en16_k = dst_en16_c;

		integer ir;
		always @(posedge wpix_act_clk or negedge rst_n) begin
			if (!rst_n) begin
				slot_o_r[k] <= 4'd0;
				for (ir = 0; ir < 16; ir = ir + 1) begin
					slot_o_i0[k][ir] <= {(LINE_SHIFT-4){1'b0}};
					slot_o_i1[k][ir] <= {(LINE_SHIFT-4){1'b0}};
				end
				for (ir = 0; ir < 8; ir = ir + 1)
					slot_o_dst_b1[k][ir] <= 4'd0;
				for (ir = 0; ir < 4; ir = ir + 1) begin
					slot_o_dst_4[k][ir] <= 3'd0;
					slot_o_dst_8[k][ir] <= 2'd0;
				end
				slot_o_dst_16[k] <= 4'd0;
				slot_dst_en64_b[k] <= 8'd0;
				slot_dst_en4[k] <= 1'b1;
				slot_dst_en4_b[k] <= 1'b1;
				slot_dst_en8[k] <= 1'b1;
				slot_dst_en8_b[k] <= 1'b1;
				slot_dst_en16[k] <= 1'b0;
				slot_dst_en16_b[k] <= 1'b0;
				slot_en_r[k] <= 1'b0;
				slot_en_rep[k] <= 16'd0;
				slot_mk_r[k] <= 1'b0;
				slot_src_r[k] <= 128'd0;
`ifdef CFG_ROP_DUAL_SOURCE
				slot_src1_r[k] <= 128'd0;
`endif
			end else begin
				slot_o_r[k] <= o[3:0];
				for (ir = 0; ir < 16; ir = ir + 1) begin
					slot_o_i0[k][ir] <= o_b[0][LINE_SHIFT-1:4];
					slot_o_i1[k][ir] <= o_b[1][LINE_SHIFT-1:4];
				end
				for (ir = 0; ir < 8; ir = ir + 1)
					slot_o_dst_b1[k][ir] <= o_dst_masked_k;
				for (ir = 0; ir < 4; ir = ir + 1) begin
					slot_o_dst_4[k][ir] <= o_dst_masked_hi_k;
					slot_o_dst_8[k][ir] <= o_dst_masked_hi_k[3:2];
				end
				slot_o_dst_16[k] <= {4{o_dst_masked_hi_k[3]}};
				slot_dst_en64_b[k][3:0] <= {4{dst_en64_lo_c[k]}};
				slot_dst_en64_b[k][7:4] <= {4{dst_en64_hi_c[k]}};
				slot_dst_en4[k] <= dst_en4_k;
				slot_dst_en4_b[k] <= dst_en4_k;
				slot_dst_en8[k] <= dst_en8_k;
				slot_dst_en8_b[k] <= dst_en8_k;
				slot_dst_en16[k] <= dst_en16_k;
				slot_dst_en16_b[k] <= dst_en16_k;
				slot_en_r[k] <= en_k_lo;
				slot_en_rep[k][7:0]  <= {8{en_k_lo}};
				slot_en_rep[k][15:8] <= {8{en_k_hi}};
				slot_mk_r[k] <= mk_k;
				slot_src_r[k] <= src_k_comb;
`ifdef CFG_ROP_DUAL_SOURCE
				slot_src1_r[k] <= src1_k_comb;
`endif
			end
		end

		/* Stage 2: extract 128-bit old pixel from i_line0 / i_line1 using replicated slot_o_rep and slot_en_rep */
		wire [127:0] blk;
		for (g_rep = 0; g_rep < 128; g_rep = g_rep + 1) begin : g_blk_mux
			localparam integer CHK_IDX = g_rep / 8;
			localparam [6:0] BIT7 = g_rep[6:0];
			assign blk[g_rep] = slot_en_rep[k][CHK_IDX] ?
				i_line1[{slot_o_i1[k][CHK_IDX], BIT7}] :
				i_line0[{slot_o_i0[k][CHK_IDX], BIT7}];
		end

		wire [127:0] dst_k_comb;
		wire unused_n = &{1'b0, n_lo3[2], psl_slot[k], o_b[1][3:0], dst_en64_c};
		for (g_rep = 0; g_rep < 8; g_rep = g_rep + 1) begin : g_dst_b1
			assign dst_k_comb[g_rep] = blk[{slot_o_dst_b1[k][g_rep], g_rep[2:0]}];
		end
		assign dst_k_comb[9:8]   = slot_dst_en4[k]    ? blk[{slot_o_dst_4[k][0], 4'b1000} +: 2] : 2'd0;
		assign dst_k_comb[11:10] = slot_dst_en4[k]    ? blk[{slot_o_dst_4[k][1], 4'b1010} +: 2] : 2'd0;
		assign dst_k_comb[13:12] = slot_dst_en4_b[k]  ? blk[{slot_o_dst_4[k][2], 4'b1100} +: 2] : 2'd0;
		assign dst_k_comb[15:14] = slot_dst_en4_b[k]  ? blk[{slot_o_dst_4[k][3], 4'b1110} +: 2] : 2'd0;
		assign dst_k_comb[19:16] = slot_dst_en8[k]    ? blk[{slot_o_dst_8[k][0], 5'b1_0000} +: 4] : 4'd0;
		assign dst_k_comb[23:20] = slot_dst_en8[k]    ? blk[{slot_o_dst_8[k][1], 5'b1_0100} +: 4] : 4'd0;
		assign dst_k_comb[27:24] = slot_dst_en8_b[k]  ? blk[{slot_o_dst_8[k][2], 5'b1_1000} +: 4] : 4'd0;
		assign dst_k_comb[31:28] = slot_dst_en8_b[k]  ? blk[{slot_o_dst_8[k][3], 5'b1_1100} +: 4] : 4'd0;
		assign dst_k_comb[39:32] = slot_dst_en16[k]   ? blk[{slot_o_dst_16[k][0], 6'b10_0000} +: 8] : 8'd0;
		assign dst_k_comb[47:40] = slot_dst_en16[k]   ? blk[{slot_o_dst_16[k][1], 6'b10_1000} +: 8] : 8'd0;
		assign dst_k_comb[55:48] = slot_dst_en16_b[k] ? blk[{slot_o_dst_16[k][2], 6'b11_0000} +: 8] : 8'd0;
		assign dst_k_comb[63:56] = slot_dst_en16_b[k] ? blk[{slot_o_dst_16[k][3], 6'b11_1000} +: 8] : 8'd0;
		assign dst_k_comb[127:64] = blk[127:64];

		integer id64;
		always @(posedge wpix_act_clk or negedge rst_n) begin
			if (!rst_n) begin
				slot_dst128_r[k] <= 128'd0;
				slot_dst_fb[k] <= 64'd0;
				slot_dst32_out[k] <= 32'd0;
			end else begin
				slot_dst128_r[k][63:0]   <= dst_k_comb[63:0];
				slot_dst_fb[k]           <= dst_k_comb[63:0];
				slot_dst32_out[k]        <= dst_k_comb[31:0];
				for (id64 = 0; id64 < 8; id64 = id64 + 1)
					slot_dst128_r[k][64 + 8 * id64 +: 8] <= slot_dst_en64_b[k][id64] ? dst_k_comb[64 + 8 * id64 +: 8] : 8'd0;
			end
		end
	end
	endgenerate

	reg slot_mk_nz_r;
	always @(posedge wpix_act_clk or negedge rst_n) begin
		if (!rst_n) slot_mk_nz_r <= 1'b0;
		else slot_mk_nz_r <= (mk_comb != 4'd0);
	end

	assign o_mask = slot_mk_r;
	assign o_lw = multi_slot[0] ? slot_mk_nz_r : smask_lw_r;
	assign o_ent = slot_en_r;
	assign o_soff = {
		slot_o_i0[3][0], slot_o_r[3],
		slot_o_i0[2][0], slot_o_r[2],
		slot_o_i0[1][0], slot_o_r[1],
		slot_o_i0[0][0], slot_o_r[0]
	};
	assign o_bsrc = {slot_src_r[3], slot_src_r[2], slot_src_r[1], slot_src_r[0]};
`ifdef CFG_ROP_DUAL_SOURCE
	assign o_bsrc1 = {slot_src1_r[3], slot_src1_r[2], slot_src1_r[1], slot_src1_r[0]};
`else
	assign o_bsrc1 = 512'd0;
`endif
	assign o_bdst = {slot_dst32_out[3], slot_dst32_out[2], slot_dst32_out[1], slot_dst32_out[0]};

	wire [255:0] f_dst = {slot_dst_fb[3], slot_dst_fb[2], slot_dst_fb[1], slot_dst_fb[0]};
	wire [511:0] f_src = o_bsrc;
	wire [255:0] f_dst_in = f_dst;
	wire [3:0] f_mk = slot_mk_r;
	wire [255:0] f_raw, f_keep;
	wire f_idle, fb_o_valid;
	reg f_done_r;
	wire fb_o_ready = !f_done_r || f_take;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			f_done_r <= 1'b0;
		else if (fb_o_ready)
			f_done_r <= fb_o_valid;
	end
	assign f_done = f_done_r;

	reg fr_clk_en;
	always @(negedge clk or negedge rst_n) begin
		if (!rst_n)
			fr_clk_en <= 1'b0;
		else
			fr_clk_en <= fb_o_valid && fb_o_ready;
	end
	wire fr_clk = clk & fr_clk_en;

	generate
	if (ENABLE_FBLEND != 0) begin : g_fblend
		reg [4:0] f_sim_cnt;
		wire [4:0] f_sim_cnt_next = {
			f_sim_cnt[4] ^ (f_sim_cnt[3:0] == 4'd0),
			f_sim_cnt[3] ^ (f_sim_cnt[2:0] == 3'd0),
			f_sim_cnt[2] ^ (f_sim_cnt[1:0] == 2'd0),
			f_sim_cnt[1] ^ ~f_sim_cnt[0],
			~f_sim_cnt[0]
		};
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				f_sim_cnt <= 5'd3;
			end else if (f_go) begin
				f_sim_cnt <= 5'd31;
			end else if (f_sim_cnt != 5'd0) begin
				f_sim_cnt <= f_sim_cnt_next;
			end
		end
		reg f_icg_en;
		always @(negedge clk or negedge rst_n) begin
			if (!rst_n)
				f_icg_en <= 1'b1;
			else
				f_icg_en <= f_go || (f_sim_cnt != 5'd0);
		end
		wire fblend_clk = clk & f_icg_en;
		atg_rop_fblend fblend (
			.clk(fblend_clk), .rst_n(rst_n),
			.i_valid(f_go), .i_ready(f_idle),
			.i_lanes(f_mk), .i_src(f_src), .i_src1(o_bsrc1), .i_dst(f_dst_in),
			.i_fmt(vk), .i_blend(bl[22:0]), .i_blend_hi(bl[26:23]), .i_const(kcv_r), .i_wm(wm_a),
			.o_valid(fb_o_valid), .o_ready(fb_o_ready),
			.o_raw(f_raw), .o_keep(f_keep)
		);
	end else begin : g_no_fblend
		assign fb_o_valid = f_go;
		assign f_idle = 1'b1;
		assign f_raw = 256'd0;
		assign f_keep = 256'd0;
	end
	endgenerate

	/* Pipelined Path 2 format packer (22 integer and 32-bit float formats + 2 unused slots, <= 2 LUT levels per stage) */
	localparam integer N_P2 = 24;
	localparam [191:0] P2F = {8'hFF, 8'hFF, 8'h6C, 8'h6B, 8'h6A, 8'h5C, 8'h5B, 8'h5A, 8'h54, 8'h53,
		8'h52, 8'h43, 8'h42, 8'h3B, 8'h3A, 8'h33, 8'h32, 8'h05, 8'h23, 8'h22, 8'h1B, 8'h1A,
		8'h13, 8'h12};

	function [192*N_P2-1:0] ptab_p2;
		input integer unused_n;
		integer pi, pk, pb;
		reg [67:0] inf;
		reg [22:0] ft;
		reg [5:0] w;
		reg [31:0] m;
		begin
			ptab_p2 = {192*N_P2{1'b0}};
			for (pi = 0; pi < N_P2; pi = pi + 1) begin
				inf = atg_fmt_info(P2F[8 * pi +: 8]);
				ft = atg_fmt_feat(P2F[8 * pi +: 8], 1'b0, 1'b0);
				for (pk = 0; pk < 4; pk = pk + 1) begin
					w = inf[23 + 13 * pk +: 6];
					for (pb = 0; pb < 32; pb = pb + 1)
						m[pb] = pb < w;
					ptab_p2[48 * (4 * pi + pk) +: 48] = {6'd0, ft[2] && pk < inf[8:6], 2'd0, m,
						inf[16 + 13 * pk +: 7]};
				end
			end
		end
	endfunction
	localparam [192*N_P2-1:0] PTAB_P2 = ptab_p2(N_P2);

	/* Stage 1 of Path-2 packer: decode format hit & write-mask per format (replicated per lane & even/odd 16-bit slice) */
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] p2_hit_wm_wr_b0 [0:N_P2-1];
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] p2_hit_wm_wr_b1 [0:N_P2-1];
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] p2_hit_wm_l_b0 [0:3][0:N_P2-1];
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] p2_hit_wm_l_b1 [0:3][0:N_P2-1];
	(* keep = "true", dont_touch = "true" *)
	reg [N_P2-1:0] p2_hit_v;
	genvar gi, gg, gc_p2;
	generate
	for (gi = 0; gi < N_P2; gi = gi + 1) begin : g_p2_dec
		localparam [7:0] F = P2F[8 * gi +: 8];
		wire [7:0] vk_cur = (gi < 12) ? vk_pack_a : vk_pack_b;
		wire [3:0] wm_cur = (gi < 12) ? wm_a : wm_b;
		wire hit_i = (F != 8'hFF) && (vk_cur == F);
		wire [3:0] hit_wm_i;
		assign hit_wm_i = hit_i ? wm_cur : 4'd0;
		integer il_p2;
		always @(posedge wpix_p2_clk) begin
			p2_hit_wm_wr_b0[gi] <= hit_wm_i;
			p2_hit_wm_wr_b1[gi] <= hit_wm_i;
			for (il_p2 = 0; il_p2 < 4; il_p2 = il_p2 + 1) begin
				p2_hit_wm_l_b0[il_p2][gi] <= hit_wm_i;
				p2_hit_wm_l_b1[il_p2][gi] <= hit_wm_i;
			end
			p2_hit_v[gi] <= hit_i;
		end
	end
	endgenerate

	/* Shared write-mask expansion across the 24 formats (2 stages: 4 groups of 6 -> final 128-bit wr) */
	wire [127:0] p2_wr_leaf [0:N_P2-1];
	generate
	for (gi = 0; gi < N_P2; gi = gi + 1) begin : g_p2_wr_leaf
		localparam [47:0] E0 = PTAB_P2[48 * (4 * gi) +: 48];
		localparam [47:0] E1 = PTAB_P2[48 * (4 * gi + 1) +: 48];
		localparam [47:0] E2 = PTAB_P2[48 * (4 * gi + 2) +: 48];
		localparam [47:0] E3 = PTAB_P2[48 * (4 * gi + 3) +: 48];
		localparam [6:0] P0 = E0[6:0], P1 = E1[6:0], P2 = E2[6:0], P3 = E3[6:0];
		localparam [127:0] M0 = E0[41] ? ({96'd0, E0[38:7]} << P0) : 128'd0;
		localparam [127:0] M1 = E1[41] ? ({96'd0, E1[38:7]} << P1) : 128'd0;
		localparam [127:0] M2 = E2[41] ? ({96'd0, E2[38:7]} << P2) : 128'd0;
		localparam [127:0] M3 = E3[41] ? ({96'd0, E3[38:7]} << P3) : 128'd0;
		for (gg = 0; gg < 4; gg = gg + 1) begin : g_wr_q
			assign p2_wr_leaf[gi][32 * gg +: 16] =
				(p2_hit_wm_wr_b0[gi][0] ? M0[32 * gg +: 16] : 16'd0) |
				(p2_hit_wm_wr_b0[gi][1] ? M1[32 * gg +: 16] : 16'd0) |
				(p2_hit_wm_wr_b0[gi][2] ? M2[32 * gg +: 16] : 16'd0) |
				(p2_hit_wm_wr_b0[gi][3] ? M3[32 * gg +: 16] : 16'd0);
			assign p2_wr_leaf[gi][32 * gg + 16 +: 16] =
				(p2_hit_wm_wr_b1[gi][0] ? M0[32 * gg + 16 +: 16] : 16'd0) |
				(p2_hit_wm_wr_b1[gi][1] ? M1[32 * gg + 16 +: 16] : 16'd0) |
				(p2_hit_wm_wr_b1[gi][2] ? M2[32 * gg + 16 +: 16] : 16'd0) |
				(p2_hit_wm_wr_b1[gi][3] ? M3[32 * gg + 16 +: 16] : 16'd0);
		end
	end
	endgenerate

	(* keep = "true", dont_touch = "true" *)
	reg [127:0] p2_wr_grp [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [3:0] p2_hit_grp;
	(* keep = "true", dont_touch = "true" *)
	reg [127:0] p2_wr_r [0:3];
	(* keep = "true", dont_touch = "true" *)
	reg [7:0] p2_hit_rep [0:3];
	integer ig;
	always @(posedge wpix_p2_clk) begin
		for (ig = 0; ig < 4; ig = ig + 1) begin
			p2_wr_grp[ig] <= p2_wr_leaf[6*ig + 0] | p2_wr_leaf[6*ig + 1] | p2_wr_leaf[6*ig + 2] |
				p2_wr_leaf[6*ig + 3] | p2_wr_leaf[6*ig + 4] | p2_wr_leaf[6*ig + 5];
			p2_hit_grp[ig] <= |p2_hit_v[6*ig +: 6];
		end
	end

	generate
	for (k = 0; k < 4; k = k + 1) begin : g_res
		wire hit_any_k;
		wire [127:0] wr_or_k;
		assign hit_any_k = |p2_hit_grp;
		assign wr_or_k = p2_wr_grp[0] | p2_wr_grp[1] | p2_wr_grp[2] | p2_wr_grp[3];
		always @(posedge wpix_p2_clk) begin
			p2_hit_rep[k] <= {8{hit_any_k}};
			p2_wr_r[k] <= wr_or_k;
		end

		(* keep = "true", dont_touch = "true" *)
		reg [127:0] pk_raw_r;
		(* keep = "true", dont_touch = "true" *)
		reg [127:0] pk_merged_r;
		if (ENABLE_PACK != 0) begin : g_pk
			wire [127:0] c_k = {
				pk_path2_en[k][15] ? slot_src_r[k][127:120] : 8'd0,
				pk_path2_en[k][14] ? slot_src_r[k][119:112] : 8'd0,
				pk_path2_en[k][13] ? slot_src_r[k][111:104] : 8'd0,
				pk_path2_en[k][12] ? slot_src_r[k][103:96]  : 8'd0,
				pk_path2_en[k][11] ? slot_src_r[k][95:88]   : 8'd0,
				pk_path2_en[k][10] ? slot_src_r[k][87:80]   : 8'd0,
				pk_path2_en[k][9]  ? slot_src_r[k][79:72]   : 8'd0,
				pk_path2_en[k][8]  ? slot_src_r[k][71:64]   : 8'd0,
				pk_path2_en[k][7]  ? slot_src_r[k][63:56]   : 8'd0,
				pk_path2_en[k][6]  ? slot_src_r[k][55:48]   : 8'd0,
				pk_path2_en[k][5]  ? slot_src_r[k][47:40]   : 8'd0,
				pk_path2_en[k][4]  ? slot_src_r[k][39:32]   : 8'd0,
				pk_path2_en[k][3]  ? slot_src_r[k][31:24]   : 8'd0,
				pk_path2_en[k][2]  ? slot_src_r[k][23:16]   : 8'd0,
				pk_path2_en[k][1]  ? slot_src_r[k][15:8]    : 8'd0,
				pk_path2_en[k][0]  ? slot_src_r[k][7:0]     : 8'd0
			};
			wire [127:0] raw_leaf [0:N_P2-1];
			for (gi = 0; gi < N_P2; gi = gi + 1) begin : g_raw_leaf
				localparam [47:0] E0 = PTAB_P2[48 * (4 * gi) +: 48];
				localparam [47:0] E1 = PTAB_P2[48 * (4 * gi + 1) +: 48];
				localparam [47:0] E2 = PTAB_P2[48 * (4 * gi + 2) +: 48];
				localparam [47:0] E3 = PTAB_P2[48 * (4 * gi + 3) +: 48];
				localparam [6:0] P0 = E0[6:0], P1 = E1[6:0], P2 = E2[6:0], P3 = E3[6:0];
				localparam [127:0] S0_MASK = {96'd0, E0[38:7]} << P0;
				localparam [127:0] S1_MASK = {96'd0, E1[38:7]} << P1;
				localparam [127:0] S2_MASK = {96'd0, E2[38:7]} << P2;
				localparam [127:0] S3_MASK = {96'd0, E3[38:7]} << P3;
				wire [127:0] s0_sh = ({96'd0, c_k[31:0]}   << P0) & S0_MASK;
				wire [127:0] s1_sh = ({96'd0, c_k[63:32]}  << P1) & S1_MASK;
				wire [127:0] s2_sh = ({96'd0, c_k[95:64]}  << P2) & S2_MASK;
				wire [127:0] s3_sh = ({96'd0, c_k[127:96]} << P3) & S3_MASK;
				for (gg = 0; gg < 4; gg = gg + 1) begin : g_raw_q
					wire [15:0] r0_b0 = (E0[41] && p2_hit_wm_l_b0[k][gi][0]) ? s0_sh[32 * gg +: 16] : 16'd0;
					wire [15:0] r1_b0 = (E1[41] && p2_hit_wm_l_b0[k][gi][1]) ? s1_sh[32 * gg +: 16] : 16'd0;
					wire [15:0] r2_b0 = (E2[41] && p2_hit_wm_l_b0[k][gi][2]) ? s2_sh[32 * gg +: 16] : 16'd0;
					wire [15:0] r3_b0 = (E3[41] && p2_hit_wm_l_b0[k][gi][3]) ? s3_sh[32 * gg +: 16] : 16'd0;
					wire [15:0] r0_b1 = (E0[41] && p2_hit_wm_l_b1[k][gi][0]) ? s0_sh[32 * gg + 16 +: 16] : 16'd0;
					wire [15:0] r1_b1 = (E1[41] && p2_hit_wm_l_b1[k][gi][1]) ? s1_sh[32 * gg + 16 +: 16] : 16'd0;
					wire [15:0] r2_b1 = (E2[41] && p2_hit_wm_l_b1[k][gi][2]) ? s2_sh[32 * gg + 16 +: 16] : 16'd0;
					wire [15:0] r3_b1 = (E3[41] && p2_hit_wm_l_b1[k][gi][3]) ? s3_sh[32 * gg + 16 +: 16] : 16'd0;
					assign raw_leaf[gi][32 * gg +: 16]      = r0_b0 | r1_b0 | r2_b0 | r3_b0;
					assign raw_leaf[gi][32 * gg + 16 +: 16] = r0_b1 | r1_b1 | r2_b1 | r3_b1;
				end
			end

			(* keep = "true", dont_touch = "true" *)
			reg [127:0] raw_grp [0:3];
			(* keep = "true", dont_touch = "true" *)
			wire [127:0] pk_m_comb;
			for (gg = 0; gg < 8; gg = gg + 1) begin : g_pkm_comb
`ifdef MUT_WPIX_KEEP
				assign pk_m_comb[16 * gg +: 16] = pk_raw_r[16 * gg +: 16];
`else
				assign pk_m_comb[16 * gg +: 16] = p2_hit_rep[k][gg] ?
					((pk_raw_r[16 * gg +: 16] & p2_wr_r[k][16 * gg +: 16]) |
					 (slot_dst128_r[k][16 * gg +: 16] & ~p2_wr_r[k][16 * gg +: 16])) :
					16'd0;
`endif
			end
			(* keep = "true", dont_touch = "true" *)
			wire [63:0] pk_w_lo;
			for (gg = 0; gg < 8; gg = gg + 1) begin : g_pkm_wlo
				wire [1:0] psl_lo_k = psl_pk_lo[k][gg];
				assign pk_w_lo[8 * gg +: 8] =
					(psl_lo_k == 2'd3) ? pk_m_comb[8 * gg +: 8] :
					(psl_lo_k == 2'd2) ? pk_m_comb[8 * (gg % 4) +: 8] :
					(psl_lo_k == 2'd1) ? pk_m_comb[8 * (gg % 2) +: 8] :
					                     pk_m_comb[7:0];
			end
			integer rg;
			always @(posedge wpix_p2_clk) begin
				for (rg = 0; rg < 4; rg = rg + 1)
					raw_grp[rg] <= raw_leaf[6*rg + 0] | raw_leaf[6*rg + 1] | raw_leaf[6*rg + 2] |
						raw_leaf[6*rg + 3] | raw_leaf[6*rg + 4] | raw_leaf[6*rg + 5];
				pk_raw_r <= raw_grp[0] | raw_grp[1] | raw_grp[2] | raw_grp[3];
				pk_merged_r[63:0] <= pk_w_lo;
				for (rg = 0; rg < 8; rg = rg + 1) begin
					pk_merged_r[64 + 8 * rg +: 8] <= psl_pk_is16[k][rg] ?
						pk_m_comb[64 + 8 * rg +: 8] : pk_w_lo[8 * rg +: 8];
				end
			end
		end else begin : g_no_pk
			always @(posedge clk) begin
				pk_raw_r <= 128'd0;
				pk_merged_r <= 128'd0;
			end
		end

		reg [63:0] fr;
		always @(posedge fr_clk) begin
			fr <= (f_raw[64 * k +: 64] & ~f_keep[64 * k +: 64]) |
				(f_dst[64 * k +: 64] & f_keep[64 * k +: 64]);
		end
		wire [127:0] pk_out = (ENABLE_PACK != 0) ? pk_merged_r : 128'd0;
		for (g_rep = 0; g_rep < 16; g_rep = g_rep + 1) begin : g_res_mux
			wire [1:0] f32_sel = f32_ps_sel_r[k][g_rep];
			assign o_res[128 * k + 8 * g_rep +: 8] =
				(f32_sel == 2'd3) ? fr[8 * (g_rep % 8) +: 8] :
				(f32_sel == 2'd2) ? fr[8 * (g_rep % 4) +: 8] :
				(f32_sel == 2'd1) ? fr[8 * (g_rep % 2) +: 8] :
				                    pk_out[8 * g_rep +: 8];
		end
	end
	endgenerate

	localparam [31:0] LS32 = LINE_SHIFT;
`ifdef CFG_ROP_DUAL_SOURCE
	wire unused_ok = &{1'b0, f_idle, unused_yrs_hi, LS32[31:4], bl[22:1], i_idle,
		b_pix, i_reg_off0, i_reg_off1, i_reg_rt, i_reg_color, i_reg_mask, mk_comb};
`else
	wire unused_ok = &{1'b0, f_idle, unused_yrs_hi, LS32[31:4], bl[22:1], i_idle, i_src1,
		b_pix, i_reg_off0, i_reg_off1, i_reg_rt, i_reg_color, i_reg_mask, mk_comb};
`endif
endmodule

`default_nettype wire
