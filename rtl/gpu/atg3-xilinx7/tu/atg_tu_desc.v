/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_desc: the TU's descriptors (STATE 0x090-0x18F, 16 slots of 16
 * words, docs/ghci.md section 8.4, the slots 0-15 of fragment and compute
 * programs; with CAPS[30] also 0x200-0x2FF, the vertex stage's 16 slots,
 * here slots 16-31, section 8.5) and the byte offsets of their mip
 * levels.
 *
 * Keeps words 0-7 of each slot (BASE, SIZE, IMAGE, LAYER_STRIDE, SAMPLER,
 * LOD, FORMAT's 21 bits, ROW's 2 bits; words 8-15 are reserved and not
 * kept).  A write of SIZE, IMAGE, FORMAT or ROW marks the slot; one at a
 * time, lowest slot first, the offsets of levels 1-12 are computed again,
 * a level a cycle: off[l + 1] = off[l] + P_l x D_l with P_l the level's
 * plane in bytes rounded up to 64 (linear: r_l x h_l x ps, ps the texel's
 * bytes, 1-16, of the format (include/atg_tu_fmt.vh), r_l the row's
 * texels, w_l rounded up to a multiple of 2^TEX_ROW[1:0] (the rule is 0,
 * packed rows, for tiled, compressed and multisampled images); tiled, only
 * 4-byte texels and the
 * earlier RGB565 code: ceil(w_l / 4) x ceil(h_l / 4) x 16 ps) and D_l =
 * max(1, depth >> l) for the view type 3D, 1 otherwise (32-bit wrap;
 * offsets are multiples of 64 and kept as bits 31:6).  busy is high while
 * a slot is marked or being computed; atg_tu_addr takes no quad then, and
 * the CP holds a SET_REG of the TU range while the TU is busy.
 * The read port is combinational: the eight words of rd_slot (ROW as the
 * rule that applies), the offset of level rd_level (0 for level 0) and the
 * plane P of that level.
 * See spec/gpu/tu/atg_tu_desc.md.
 *
 * States: IDLE →(a marked slot)→ RUN (levels 0-11) → IDLE.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_desc #(
	parameter ENABLE_ASTC = 0,
	parameter ENABLE_ASTC_HDR = 0,
	parameter ENABLE_SAMPLER_YCBCR = 0
) (
input wire clk,
input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
input wire st_we,
input wire [9:0] st_idx,
input wire [31:0] st_wdata,
output wire busy,
	/* Read port (combinational) */
input wire [4:0] rd_slot,	/* [4]: the vertex stage's */
input wire [4:0] rd_slot_bram0,
input wire [4:0] rd_slot_bram1,
input wire [4:0] rd_samp_slot,	/* [4]: the vertex stage's, independent sampler slot (N62, N77) */
input wire [4:0] rd_samp_slot_bram,
input wire [3:0] rd_level,
input wire [3:0] rd_level1,
input wire [3:0] rd_level2,
input wire [3:0] rd_level3,
output wire [31:0] rd_base,
output wire [31:0] rd_base_hi,
output wire [31:0] rd_size,
output wire [31:0] rd_image,
output wire [31:0] rd_stride,
output wire [31:0] rd_samp,
output wire [31:0] rd_lod,
output wire [20:0] rd_fmt,
output wire [1:0] rd_row,	/* log2 of a row's texel multiple (0: packed) */
	output wire rd_row64,		/* ROW_ALIGN_64B (TEX_ROW[2]) */
	output wire rd_tbuf,		/* TEXEL_BUFFER (TEX_ROW[3]) */
	output wire rd_is1d,		/* 1D dimension flag (TEX_ROW[4]) */
output wire [31:0] rd_loff,
output wire [31:0] rd_plane,
output wire [31:0] rd_loff1,
output wire [31:0] rd_plane1,
output wire [31:0] rd_loff2,
output wire [31:0] rd_plane2,
output wire [31:0] rd_loff3,
output wire [31:0] rd_plane3
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	`include "atg_fmt_info.vh"
	`include "atg_fmt_v003.vh"
	`include "atg_tu_fmt.vh"
	`include "atg_tu_fmt_v003.vh"
localparam IDLE = 1'b0, RUN = 1'b1;

	/* The slot's texel size and whether it is tiled (only 4-byte texels and
	 * the earlier RGB565); [7:5] the effective row alignment log2 (0..6; 0 for
	 * tiled, compressed, multisampled, texel-buffer, or Y'CbCr images; 6-psl
	 * for ROW_ALIGN_64B). */
	function [7:0] layout;
	input [31:0] img;
	input [20:0] tf;
		input [4:0] ra;
		/* verilator lint_off UNUSEDSIGNAL */
	reg [12:0] c;	/* the size, legacy and block bits */
		/* verilator lint_on UNUSEDSIGNAL */
	reg tl;
		reg is_ms;
		reg is_ycbcr;
		reg [2:0] ra_eff;
		begin
			c = tu_fcls_v3(tf, img[GHCI_IMG_FMT +: 4], 1'b1, 1'b1,
			               (ENABLE_ASTC != 0), (ENABLE_ASTC_HDR != 0), (ENABLE_SAMPLER_YCBCR != 0),
			               1'b1, 1'b1);
			tl = img[GHCI_IMG_TILED] && (c[3] || c[2:0] == 3'd1 || c[2:0] == 3'd2);
			is_ms = (img[GHCI_IMG_SAMPLES +: 4] == 4'd1 || img[GHCI_IMG_SAMPLES +: 4] == 4'd2) &&
			        !img[GHCI_IMG_TILED];
			is_ycbcr = (ENABLE_SAMPLER_YCBCR != 0) && (tf[7:0] >= 8'hD0) && (tf[7:0] <= 8'hD5);
			if (tl || c[12] || is_ms || ra[3] || is_ycbcr)
				ra_eff = 3'd0;
			else if (ra[2])
				ra_eff = (c[2:0] >= 3'd6) ? 3'd0 : (3'd6 - c[2:0]);
			else
				ra_eff = {1'b0, ra[1:0]};
			layout = {ra_eff, c[12], tl, c[2:0]};
		end
	endfunction

	wire rst_inv = !rst_n;

	/* Clean single-cycle BRAMs for slot words 0-7 (rd_slot/rd_samp_slot port and cs port), sliced W+ADDR_W <= 16 */
	reg [4:0] wslot_b_base, wslot_b_size, wslot_b_img, wslot_b_str;
	reg [4:0] wslot_b_samp, wslot_b_lod, wslot_b_fmt, wslot_b_row;
	reg [4:0] wslot_b_cs_size, wslot_b_cs_img, wslot_b_cs_fmt, wslot_b_cs_row;
	reg [4:0] wslot_base_lo, wslot_base_hi, wslot_size_lo, wslot_size_hi;
	reg [4:0] wslot_img_lo, wslot_img_hi, wslot_str_lo, wslot_str_hi;
	reg [4:0] wslot_samp_lo, wslot_samp_hi, wslot_lod_lo, wslot_lod_hi;
	reg [4:0] wslot_fmt_lo, wslot_fmt_hi, wslot_row_lo, wslot_row_hi;
	reg [4:0] wslot_v4_lo, wslot_v4_hi;
	reg [4:0] wslot_base_lo_b, wslot_base_hi_b;
	reg [31:0] wdata_q_a, wdata_q_b;
	reg [2:0] we_base_q, we_size_q, we_img_q, we_str_q, we_samp_q, we_lod_q, we_size_cs_q, we_img_cs_q;
	reg [1:0] we_fmt_q, we_fmt_cs_q;
	reg we_row_q, we_row_cs_q;
	reg we_base_vlo0, we_base_vlo1, we_base_vhi0, we_base_vhi1;
	reg we_size_vlo, we_size_vhi, we_img_vlo, we_img_vhi, we_str_vlo, we_str_vhi;
	reg we_samp_vlo, we_samp_vhi, we_lod_vlo, we_lod_vhi, we_fmt_vlo, we_fmt_vhi, we_row_vlo, we_row_vhi;
	reg mark_q_lo, mark_q_hi;
reg [31:0] base_vld, size_vld, img_vld, str_vld, samp_vld, lod_vld, fmt_vld, row_vld, off_vld;

wire [31:0] bram_base_rdata, bram_size_rdata, bram_img_rdata, bram_str_rdata, bram_samp_rdata, bram_lod_rdata;
wire [20:0] bram_fmt_rdata;
wire [4:0]  bram_row_rdata;
wire [31:0] cs_size_rdata, cs_img_rdata;
wire [20:0] cs_fmt_rdata;
wire [4:0]  cs_row_rdata;

	reg [31:0] rd_base_q, rd_size_q, rd_img_q, rd_str_q, rd_samp_q, rd_lod_q;
	(* ram_style = "distributed" *) reg [31:0] base_hi_mem [0:31];
reg [31:0] base_hi_vld;
reg [31:0] rd_base_hi_q;
	reg [4:0] rd_slot_d1_bhi;
reg rd_base_hi_vld_d1, rd_base_hi_vld_d2;
	reg [20:0] rd_fmt_q;
	reg [4:0]  rd_row_q;
	reg [4:0] rd_slot_d1_base_lo, rd_slot_d1_base_hi, rd_slot_d1_size_lo, rd_slot_d1_size_hi;
	reg [4:0] rd_slot_d1_img_lo,  rd_slot_d1_img_hi,  rd_slot_d1_str_lo,  rd_slot_d1_str_hi;
	reg [4:0] rd_slot_d1_samp_lo, rd_slot_d1_samp_hi, rd_slot_d1_lod_lo,  rd_slot_d1_lod_hi;
	reg [4:0] rd_slot_d1_fmt_lo,  rd_slot_d1_fmt_hi,  rd_slot_d1_row_lo,  rd_slot_d1_row_hi;
	reg [4:0] rd_slot_d1_op, rd_slot_d2_off_lo, rd_slot_d2_off_hi;
reg rd_row_vld_d2;
reg rd_off_vld_d2;
	reg rd_base_vld_d2_lo, rd_base_vld_d2_hi;
	reg rd_size_vld_d2_lo, rd_size_vld_d2_hi;
	reg rd_img_vld_d2_lo,  rd_img_vld_d2_hi;
	reg rd_str_vld_d2_lo,  rd_str_vld_d2_hi0, rd_str_vld_d2_hi1;
	reg rd_samp_vld_d2_lo, rd_samp_vld_d2_hi0, rd_samp_vld_d2_hi1;
	reg rd_lod_vld_d2_lo,  rd_lod_vld_d2_hi;
	reg rd_fmt_vld_d2_0, rd_fmt_vld_d2_1, rd_fmt_vld_d2_2;
	reg [3:0] rd_loff_en_lo, rd_loff_en_hi;
	reg [3:0] rd_pl_en_lo,   rd_pl_en_hi;

	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_base_0 (.clk(clk), .we(we_base_q[0]), .waddr(wslot_b_base), .wdata(wdata_q_a[10:0]),  .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_base_rdata[10:0]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_base_1 (.clk(clk), .we(we_base_q[1]), .waddr(wslot_b_base), .wdata(wdata_q_a[21:11]), .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_base_rdata[21:11]));
	am_bram_sdp #(.W(10), .ADDR_W(5)) u_bram_base_2 (.clk(clk), .we(we_base_q[2]), .waddr(wslot_b_base), .wdata(wdata_q_a[31:22]), .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_base_rdata[31:22]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_size_0 (.clk(clk), .we(we_size_q[0]), .waddr(wslot_b_size), .wdata(wdata_q_a[10:0]),  .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_size_rdata[10:0]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_size_1 (.clk(clk), .we(we_size_q[1]), .waddr(wslot_b_size), .wdata(wdata_q_a[21:11]), .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_size_rdata[21:11]));
	am_bram_sdp #(.W(10), .ADDR_W(5)) u_bram_size_2 (.clk(clk), .we(we_size_q[2]), .waddr(wslot_b_size), .wdata(wdata_q_a[31:22]), .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_size_rdata[31:22]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_img_0  (.clk(clk), .we(we_img_q[0]),  .waddr(wslot_b_img),  .wdata(wdata_q_a[10:0]),  .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_img_rdata[10:0]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_img_1  (.clk(clk), .we(we_img_q[1]),  .waddr(wslot_b_img),  .wdata(wdata_q_a[21:11]), .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_img_rdata[21:11]));
	am_bram_sdp #(.W(10), .ADDR_W(5)) u_bram_img_2  (.clk(clk), .we(we_img_q[2]),  .waddr(wslot_b_img),  .wdata(wdata_q_a[31:22]), .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_img_rdata[31:22]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_str_0  (.clk(clk), .we(we_str_q[0]),  .waddr(wslot_b_str),  .wdata(wdata_q_a[10:0]),  .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_str_rdata[10:0]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_str_1  (.clk(clk), .we(we_str_q[1]),  .waddr(wslot_b_str),  .wdata(wdata_q_a[21:11]), .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_str_rdata[21:11]));
	am_bram_sdp #(.W(10), .ADDR_W(5)) u_bram_str_2  (.clk(clk), .we(we_str_q[2]),  .waddr(wslot_b_str),  .wdata(wdata_q_a[31:22]), .re(1'b1), .raddr(rd_slot_bram0), .rdata(bram_str_rdata[31:22]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_samp_0 (.clk(clk), .we(we_samp_q[0]), .waddr(wslot_b_samp), .wdata(wdata_q_b[10:0]),  .re(1'b1), .raddr(rd_samp_slot_bram), .rdata(bram_samp_rdata[10:0]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_samp_1 (.clk(clk), .we(we_samp_q[1]), .waddr(wslot_b_samp), .wdata(wdata_q_b[21:11]), .re(1'b1), .raddr(rd_samp_slot_bram), .rdata(bram_samp_rdata[21:11]));
	am_bram_sdp #(.W(10), .ADDR_W(5)) u_bram_samp_2 (.clk(clk), .we(we_samp_q[2]), .waddr(wslot_b_samp), .wdata(wdata_q_b[31:22]), .re(1'b1), .raddr(rd_samp_slot_bram), .rdata(bram_samp_rdata[31:22]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_lod_0  (.clk(clk), .we(we_lod_q[0]),  .waddr(wslot_b_lod),  .wdata(wdata_q_b[10:0]),  .re(1'b1), .raddr(rd_slot_bram1), .rdata(bram_lod_rdata[10:0]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_lod_1  (.clk(clk), .we(we_lod_q[1]),  .waddr(wslot_b_lod),  .wdata(wdata_q_b[21:11]), .re(1'b1), .raddr(rd_slot_bram1), .rdata(bram_lod_rdata[21:11]));
	am_bram_sdp #(.W(10), .ADDR_W(5)) u_bram_lod_2  (.clk(clk), .we(we_lod_q[2]),  .waddr(wslot_b_lod),  .wdata(wdata_q_b[31:22]), .re(1'b1), .raddr(rd_slot_bram1), .rdata(bram_lod_rdata[31:22]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_fmt_0  (.clk(clk), .we(we_fmt_q[0]),  .waddr(wslot_b_fmt),  .wdata(wdata_q_b[10:0]),  .re(1'b1), .raddr(rd_slot_bram1), .rdata(bram_fmt_rdata[10:0]));
	am_bram_sdp #(.W(10), .ADDR_W(5)) u_bram_fmt_1  (.clk(clk), .we(we_fmt_q[1]),  .waddr(wslot_b_fmt),  .wdata(wdata_q_b[20:11]), .re(1'b1), .raddr(rd_slot_bram1), .rdata(bram_fmt_rdata[20:11]));
	am_bram_sdp #(.W(5),  .ADDR_W(5)) u_bram_row    (.clk(clk), .we(we_row_q),     .waddr(wslot_b_row),  .wdata(wdata_q_b[4:0]), .re(1'b1), .raddr(rd_slot_bram1), .rdata(bram_row_rdata));

	/* Second read port for cs (used by level offset calculation in S_LOAD) */
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_cs_size_0 (.clk(clk), .we(we_size_cs_q[0]), .waddr(wslot_b_cs_size), .wdata(wdata_q_b[10:0]),  .re(1'b1), .raddr(cs_bram_0), .rdata(cs_size_rdata[10:0]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_cs_size_1 (.clk(clk), .we(we_size_cs_q[1]), .waddr(wslot_b_cs_size), .wdata(wdata_q_b[21:11]), .re(1'b1), .raddr(cs_bram_0), .rdata(cs_size_rdata[21:11]));
	am_bram_sdp #(.W(10), .ADDR_W(5)) u_bram_cs_size_2 (.clk(clk), .we(we_size_cs_q[2]), .waddr(wslot_b_cs_size), .wdata(wdata_q_b[31:22]), .re(1'b1), .raddr(cs_bram_0), .rdata(cs_size_rdata[31:22]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_cs_img_0  (.clk(clk), .we(we_img_cs_q[0]),  .waddr(wslot_b_cs_img),  .wdata(wdata_q_b[10:0]),  .re(1'b1), .raddr(cs_bram_0), .rdata(cs_img_rdata[10:0]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_cs_img_1  (.clk(clk), .we(we_img_cs_q[1]),  .waddr(wslot_b_cs_img),  .wdata(wdata_q_b[21:11]), .re(1'b1), .raddr(cs_bram_0), .rdata(cs_img_rdata[21:11]));
	am_bram_sdp #(.W(10), .ADDR_W(5)) u_bram_cs_img_2  (.clk(clk), .we(we_img_cs_q[2]),  .waddr(wslot_b_cs_img),  .wdata(wdata_q_b[31:22]), .re(1'b1), .raddr(cs_bram_1), .rdata(cs_img_rdata[31:22]));
	am_bram_sdp #(.W(11), .ADDR_W(5)) u_bram_cs_fmt_0  (.clk(clk), .we(we_fmt_cs_q[0]),  .waddr(wslot_b_cs_fmt),  .wdata(wdata_q_b[10:0]),  .re(1'b1), .raddr(cs_bram_1), .rdata(cs_fmt_rdata[10:0]));
	am_bram_sdp #(.W(10), .ADDR_W(5)) u_bram_cs_fmt_1  (.clk(clk), .we(we_fmt_cs_q[1]),  .waddr(wslot_b_cs_fmt),  .wdata(wdata_q_b[20:11]), .re(1'b1), .raddr(cs_bram_1), .rdata(cs_fmt_rdata[20:11]));
	am_bram_sdp #(.W(5),  .ADDR_W(5)) u_bram_cs_row    (.clk(clk), .we(we_row_cs_q),     .waddr(wslot_b_cs_row),  .wdata(wdata_q_b[4:0]), .re(1'b1), .raddr(cs_bram_1), .rdata(cs_row_rdata));

	/* Clean single-cycle BRAMs for d_off and d_plane (4 parallel read ports), sliced W+ADDR_W <= 15 */
	reg [4:0] b_we_off0_q, b_we_off1_q, b_we_off2_q, b_we_off3_q;
	reg [4:0] b_we_pl0_q,  b_we_pl1_q,  b_we_pl2_q,  b_we_pl3_q;
	reg [8:0] b_waddr_off_r [0:3];
	reg [8:0] b_waddr_pl_r  [0:3];
	reg [25:0] b_wdata_off_q [0:1];
	reg [25:0] b_wdata_pl_q  [0:1];

	reg [8:0] raddr_off0_q, raddr_off1_q, raddr_off2_q, raddr_off3_q;
	reg [8:0] raddr_pl0_q,  raddr_pl1_q,  raddr_pl2_q,  raddr_pl3_q;
	reg [3:0] rlvl0_d1, rlvl1_d1, rlvl2_d1, rlvl3_d1;

wire [25:0] bram_off0_rdata, bram_off1_rdata, bram_off2_rdata, bram_off3_rdata;
wire [25:0] bram_pl0_rdata,  bram_pl1_rdata,  bram_pl2_rdata,  bram_pl3_rdata;
	reg [25:0] rd_off0_q, rd_off1_q, rd_off2_q, rd_off3_q;
	reg [25:0] rd_pl0_q,  rd_pl1_q,  rd_pl2_q,  rd_pl3_q;

wire [19:0] b_we_off_pack = {b_we_off3_q, b_we_off2_q, b_we_off1_q, b_we_off0_q};
wire [19:0] b_we_pl_pack  = {b_we_pl3_q,  b_we_pl2_q,  b_we_pl1_q,  b_we_pl0_q};
wire [103:0] bram_off_pack, bram_pl_pack;
assign {bram_off3_rdata, bram_off2_rdata, bram_off1_rdata, bram_off0_rdata} = bram_off_pack;
assign {bram_pl3_rdata,  bram_pl2_rdata,  bram_pl1_rdata,  bram_pl0_rdata}  = bram_pl_pack;
wire [35:0] raddr_off_pack = {raddr_off3_q, raddr_off2_q, raddr_off1_q, raddr_off0_q};
wire [35:0] raddr_pl_pack  = {raddr_pl3_q,  raddr_pl2_q,  raddr_pl1_q,  raddr_pl0_q};
	genvar gb;
	generate
	for (gb = 0; gb < 4; gb = gb + 1) begin : g_op_bram
	wire [4:0] we_o = b_we_off_pack[gb*5 +: 5];
	wire [4:0] we_p = b_we_pl_pack[gb*5 +: 5];
	wire [8:0] ra_o = raddr_off_pack[gb*9 +: 9];
	wire [8:0] ra_p = raddr_pl_pack[gb*9 +: 9];
	wire [25:0] wd_o = b_wdata_off_q[gb / 2];
	wire [25:0] wd_p = b_wdata_pl_q[gb / 2];
	wire [25:0] rd_o, rd_p;
		am_bram_sdp #(.W(6), .ADDR_W(9)) u_off_0 (.clk(clk), .we(we_o[0]), .waddr(b_waddr_off_r[gb]), .wdata(wd_o[5:0]),   .re(1'b1), .raddr(ra_o), .rdata(rd_o[5:0]));
		am_bram_sdp #(.W(6), .ADDR_W(9)) u_off_1 (.clk(clk), .we(we_o[1]), .waddr(b_waddr_off_r[gb]), .wdata(wd_o[11:6]),  .re(1'b1), .raddr(ra_o), .rdata(rd_o[11:6]));
		am_bram_sdp #(.W(6), .ADDR_W(9)) u_off_2 (.clk(clk), .we(we_o[2]), .waddr(b_waddr_off_r[gb]), .wdata(wd_o[17:12]), .re(1'b1), .raddr(ra_o), .rdata(rd_o[17:12]));
		am_bram_sdp #(.W(6), .ADDR_W(9)) u_off_3 (.clk(clk), .we(we_o[3]), .waddr(b_waddr_off_r[gb]), .wdata(wd_o[23:18]), .re(1'b1), .raddr(ra_o), .rdata(rd_o[23:18]));
		am_bram_sdp #(.W(2), .ADDR_W(9)) u_off_4 (.clk(clk), .we(we_o[4]), .waddr(b_waddr_off_r[gb]), .wdata(wd_o[25:24]), .re(1'b1), .raddr(ra_o), .rdata(rd_o[25:24]));
		am_bram_sdp #(.W(6), .ADDR_W(9)) u_pl_0  (.clk(clk), .we(we_p[0]), .waddr(b_waddr_pl_r[gb]),  .wdata(wd_p[5:0]),   .re(1'b1), .raddr(ra_p), .rdata(rd_p[5:0]));
		am_bram_sdp #(.W(6), .ADDR_W(9)) u_pl_1  (.clk(clk), .we(we_p[1]), .waddr(b_waddr_pl_r[gb]),  .wdata(wd_p[11:6]),  .re(1'b1), .raddr(ra_p), .rdata(rd_p[11:6]));
		am_bram_sdp #(.W(6), .ADDR_W(9)) u_pl_2  (.clk(clk), .we(we_p[2]), .waddr(b_waddr_pl_r[gb]),  .wdata(wd_p[17:12]), .re(1'b1), .raddr(ra_p), .rdata(rd_p[17:12]));
		am_bram_sdp #(.W(6), .ADDR_W(9)) u_pl_3  (.clk(clk), .we(we_p[3]), .waddr(b_waddr_pl_r[gb]),  .wdata(wd_p[23:18]), .re(1'b1), .raddr(ra_p), .rdata(rd_p[23:18]));
		am_bram_sdp #(.W(2), .ADDR_W(9)) u_pl_4  (.clk(clk), .we(we_p[4]), .waddr(b_waddr_pl_r[gb]),  .wdata(wd_p[25:24]), .re(1'b1), .raddr(ra_p), .rdata(rd_p[25:24]));
	assign bram_off_pack[gb*26 +: 26] = rd_o;
	assign bram_pl_pack[gb*26 +: 26]  = rd_p;
	end
	endgenerate
wire [4:0] s_fs_hi, s_fs_hi_1, s_fs_hi_2;
wire [8:0] carry_unused;
	am_sub #(.W(5)) u_s_fs   (.a(st_idx[8:4]), .b(GHCI_S_TU[8:4]), .bi(1'b0), .d(s_fs_hi),   .bo(carry_unused[0]));
	am_sub #(.W(5)) u_s_fs_1 (.a(st_idx[8:4]), .b(GHCI_S_TU[8:4]), .bi(1'b0), .d(s_fs_hi_1), .bo(carry_unused[7]));
	am_sub #(.W(5)) u_s_fs_2 (.a(st_idx[8:4]), .b(GHCI_S_TU[8:4]), .bi(1'b0), .d(s_fs_hi_2), .bo(carry_unused[8]));
wire in_fs = !st_idx[9] && (st_idx[8] ? (!st_idx[7] || (st_idx[6:4] == 3'd0)) : (st_idx[7] && (st_idx[6] || st_idx[5] || st_idx[4])));

wire in_vs_a = st_idx[9:8] == GHCI_S_TU_VS[9:8];

wire in_vs_b = st_idx[9:8] == GHCI_S_TU_VS[9:8];

wire in_vs_c = st_idx[9:8] == GHCI_S_TU_VS[9:8];

wire in_vs_d = st_idx[9:8] == GHCI_S_TU_VS[9:8];
wire in_tu = st_we && (in_fs || in_vs_a);

wire in_tu_a = in_tu;

wire in_tu_b = in_tu;
	/* The slot (vertex: 16-31) and the word. */
wire [8:0] s_off = in_vs_b ? {1'b1, st_idx[7:0]} : {1'b0, s_fs_hi[3:0], st_idx[3:0]};

wire [4:0] wslot_d_a0  = s_off[8:4];

wire [4:0] wslot_d_a1  = in_vs_c ? {1'b1, st_idx[7:4]} : {1'b0, s_fs_hi_1[3:0]};

wire [4:0] wslot_d_b0  = in_vs_d ? {1'b1, st_idx[7:4]} : {1'b0, s_fs_hi_2[3:0]};

wire [4:0] wslot_d_b1  = wslot_d_a1;

wire [4:0] wslot_d_vlo = wslot_d_a0;

wire [4:0] wslot_d_vhi = wslot_d_b0;
wire mark = in_tu_b && (s_off[3:0] == GHCI_TEX_SIZE || s_off[3:0] == GHCI_TEX_IMAGE ||
		s_off[3:0] == GHCI_TEX_FORMAT || s_off[3:0] == GHCI_TEX_ROW);

localparam [3:0] S_IDLE      = 4'd0,
	                 S_LOAD      = 4'd1,
	                 S_LOAD_B    = 4'd2,
	                 S_RUN       = 4'd3,
	                 S_DRAIN     = 4'd4,
	                 S_DONE      = 4'd5,
	                 S_LOAD_WAIT = 4'd6,
	                 S_LOAD_FMT  = 4'd7;

	reg [3:0] st;
reg [31:0] dirty;
	reg r_busy;
	reg [4:0] cs_0_lo, cs_0_hi, cs_1_lo, cs_1_hi, cs_2_lo, cs_2_hi, cs_3_lo, cs_3_hi, cs_bram_0, cs_bram_1;
	reg [4:0] cs_vld_clr_lo0, cs_vld_clr_lo1, cs_vld_clr_hi0, cs_vld_clr_hi1;
	reg [4:0] cs_vld_off_lo0, cs_vld_off_lo1, cs_vld_off_hi0, cs_vld_off_hi1;
	reg [4:0] cs_waddr_off_01, cs_waddr_off_23, cs_waddr_pl_01, cs_waddr_pl_23;
	reg [3:0] cl;

reg [3:0] cl_ws_r [0:1];

reg [3:0] cl_hs_r [0:1];

reg [3:0] cl_dsh_r [0:1];
	reg [31:0] acc;

	/* Registers for pipelined calculation (1 level per cycle in S_RUN) */
	reg [31:0] r_sz_raw;
	reg [31:0] r_img_raw;
	reg [20:0] r_fmt_raw;
	reg [4:0]  r_row_raw;
	reg cs_size_vld_lo, cs_size_vld_hi;
	reg cs_img_vld_lo,  cs_img_vld_hi;
	reg cs_fmt_vld_lo,  cs_fmt_vld_hi;
	reg cs_row_vld_q;
	reg [31:0] r_sz;
	reg [31:0] r_img;
	(* rom_style = "distributed" *) reg [20:0] r_fmt;
	reg [4:0]  r_row;
	(* rom_style = "distributed" *) reg [7:0] r_clay_a, r_clay_b0, r_clay_c;
	reg [3:0] r_bw, r_bh;
	reg       r_ycbcr422;
	reg [5:0] r_clay_b0_4;
	(* rom_style = "distributed" *) reg [3:0] r_clay_c_3, r_clay_c_is1;
	(* rom_style = "distributed" *)
reg [2:0] r_clay_b1_r [0:6];
	(* rom_style = "distributed" *) reg [4:0] r_clay_b1_hi;

reg [14:0] v_p;

reg v_p13_a, v_p13_b, v_p13_c;

reg [3:0] v_p9_we_off, v_p9_we_pl, v_p9_wa_off, v_p9_wa_pl, v_p9_wd_off, v_p9_wd_pl, v_p9_acc;

reg v_p9_drain;
	reg [3:0] cl_p  [0:16];
	reg [3:0] cl1_p [0:16];

	reg [15:0] r_w0, r_h0, r_cnt;
	reg r_is3d;
	reg [15:0] r_w;
	reg [15:0] r_h, r_h1_unused;
	reg [15:0] r_dl, r_dl1, r_dl2, r_dl3, r_dl3b, r_dl4, r_dl4b, r_dl4c, r_dl5, r_dl6;

	reg [15:0] r_dl6b;
	reg [15:0] r_tw_vp, r_th_vp, r_tw_4, r_th_4, r_tw_4_d1, r_th_4_d1;
	reg [22:0] r_tw_s1, r_th_s1;
	reg [3:0]  r_t_bw0, r_t_bh0;
	reg        r_t_blk0, r_t_blk1;
	reg [15:0] r_tw, r_th;
	reg [16:0] r_wr;
	reg [15:0] r_h1;
	reg [31:0] r_t;
	reg [28:0] r_t5;
	reg [32:0] r_wrh;
	reg [33:0] r_ps;
	reg [33:0] r_p_in;
	reg        r_p_b63;
	reg [31:0] r_cp;
	reg [25:0] r_cp7, r_cp8, r_cp9, r_cp10, r_cp11, r_cp12;
	reg [31:0] r_pd;

	/* Fast 3-level 6-input-bounded priority encoder for lowest marked slot (<= 4 LUTs) */
wire [7:0] nib_nz;
wire [1:0] nib_lo [0:7];
	genvar gn;
	generate
	for (gn = 0; gn < 8; gn = gn + 1) begin : g_nib
	assign nib_nz[gn] = |dirty[gn*4 +: 4];
	assign nib_lo[gn] = dirty[gn*4 + 0] ? 2'd0 :
		                    dirty[gn*4 + 1] ? 2'd1 :
		                    dirty[gn*4 + 2] ? 2'd2 : 2'd3;
	end
	endgenerate

wire lo_half_nz = |nib_nz[3:0];
wire dirty_nz   = |nib_nz[7:0];
wire [3:0] half_lo0 = nib_nz[0] ? {2'd0, nib_lo[0]} :
	                      nib_nz[1] ? {2'd1, nib_lo[1]} :
	                      nib_nz[2] ? {2'd2, nib_lo[2]} : {2'd3, nib_lo[3]};
wire [3:0] half_lo1 = nib_nz[4] ? {2'd0, nib_lo[4]} :
	                      nib_nz[5] ? {2'd1, nib_lo[5]} :
	                      nib_nz[6] ? {2'd2, nib_lo[6]} : {2'd3, nib_lo[7]};
wire [4:0] lo = lo_half_nz ? {1'b0, half_lo0} : {1'b1, half_lo1};

	/* Stage S_DIM combinational logic (from r_w0, r_h0, r_cnt, r_is3d, cl) */
wire [15:0] ws, hs, dsh;
	am_shift #(.W(8), .SW(4)) u_ws_hi (.a(r_w0[15:8]), .amt(cl_ws_r[1]), .left(1'b0), .arith(1'b0), .y(ws[15:8]));
wire [10:0] ws_lo_pre = (cl_ws_r[0][3:2] == 2'd0) ? r_w0[10:0] :
	                        (cl_ws_r[0][3:2] == 2'd1) ? r_w0[14:4] :
	                        (cl_ws_r[0][3:2] == 2'd2) ? {3'd0, r_w0[15:8]} : {7'd0, r_w0[15:12]};
wire [10:0] ws_lo_full;
	am_shift #(.W(11), .SW(3)) u_ws_lo (.a(ws_lo_pre), .amt({1'b0, cl_ws_r[0][1:0]}), .left(1'b0), .arith(1'b0), .y(ws_lo_full));
assign ws[7:0] = ws_lo_full[7:0];
	am_shift #(.W(8), .SW(4)) u_hs_hi (.a(r_h0[15:8]), .amt(cl_hs_r[1]), .left(1'b0), .arith(1'b0), .y(hs[15:8]));
wire [10:0] hs_lo_pre = (cl_hs_r[0][3:2] == 2'd0) ? r_h0[10:0] :
	                        (cl_hs_r[0][3:2] == 2'd1) ? r_h0[14:4] :
	                        (cl_hs_r[0][3:2] == 2'd2) ? {3'd0, r_h0[15:8]} : {7'd0, r_h0[15:12]};
wire [10:0] hs_lo_full;
	am_shift #(.W(11), .SW(3)) u_hs_lo (.a(hs_lo_pre), .amt({1'b0, cl_hs_r[0][1:0]}), .left(1'b0), .arith(1'b0), .y(hs_lo_full));
assign hs[7:0] = hs_lo_full[7:0];
	am_shift #(.W(8), .SW(4)) u_dsh_hi (.a(r_cnt[15:8]), .amt(cl_dsh_r[1]), .left(1'b0), .arith(1'b0), .y(dsh[15:8]));
wire [10:0] dsh_lo_pre = (cl_dsh_r[0][3:2] == 2'd0) ? r_cnt[10:0] :
	                         (cl_dsh_r[0][3:2] == 2'd1) ? r_cnt[14:4] :
	                         (cl_dsh_r[0][3:2] == 2'd2) ? {3'd0, r_cnt[15:8]} : {7'd0, r_cnt[15:12]};
wire [10:0] dsh_lo_full;
	am_shift #(.W(11), .SW(3)) u_dsh_lo (.a(dsh_lo_pre), .amt({1'b0, cl_dsh_r[0][1:0]}), .left(1'b0), .arith(1'b0), .y(dsh_lo_full));
assign dsh[7:0] = dsh_lo_full[7:0];
wire [15:0] w = ws == 16'd0 ? 16'd1 : ws;
wire [15:0] h = hs == 16'd0 ? 16'd1 : hs;
	wire [7:0] clay = layout(r_img, r_fmt, r_row);
	wire [7:0] blk_wh_w = atg_fmt_blk_wh_v3(r_fmt[7:0]);
	wire [16:0] m = (r_clay_a[7:5] == 3'd0) ? 17'd0 :
	                (r_clay_a[7:5] == 3'd1) ? 17'd1 :
	                (r_clay_a[7:5] == 3'd2) ? 17'd3 :
	                (r_clay_a[7:5] == 3'd3) ? 17'd7 :
	                (r_clay_a[7:5] == 3'd4) ? 17'd15 :
	                (r_clay_a[7:5] == 3'd5) ? 17'd31 : 17'd63;
	wire [15:0] r_w_lin = (ENABLE_SAMPLER_YCBCR != 0 && r_ycbcr422) ?
	                      ({1'b0, r_w[15:1]} + {15'd0, r_w[0]}) : r_w;
wire [16:0] wm;
	am_add #(.W(17)) u_wm (.a({1'b0, r_w_lin}), .b(m), .ci(1'b0), .s(wm), .co(carry_unused[1]));
`ifdef MUT_TU_PITCHOFF
	wire [16:0] wr = {1'b0, r_w_lin} | (m & 17'd0);
wire unused_wm = &{1'b0, wm};
`else
wire [16:0] wr = wm & ~m;
`endif
	wire [15:0] tw_4, th_4;
	am_add #(.W(16)) u_tw (.a({2'b00, r_w[15:2]}), .b(16'd0), .ci(r_w[1:0] != 2'd0), .s(tw_4), .co(carry_unused[2]));
	am_add #(.W(16)) u_th (.a({2'b00, r_h[15:2]}), .b(16'd0), .ci(r_h[1:0] != 2'd0), .s(th_4), .co(carry_unused[3]));
	wire [15:0] tw_vp_w = r_w + {12'd0, r_bw} - 16'd1;
	wire [15:0] th_vp_w = r_h + {12'd0, r_bh} - 16'd1;
	wire [22:0] tw_s1_w = (ENABLE_ASTC != 0) ? tu_div_s1(r_tw_vp, r_t_bw0) : 23'd0;
	wire [22:0] th_s1_w = (ENABLE_ASTC != 0) ? tu_div_s1(r_th_vp, r_t_bh0) : 23'd0;
	wire [15:0] tw = (ENABLE_ASTC != 0 && r_t_blk1) ? tu_div_s2(r_tw_s1) : r_tw_4_d1;
	wire [15:0] th = (ENABLE_ASTC != 0 && r_t_blk1) ? tu_div_s2(r_th_s1) : r_th_4_d1;
wire [15:0] dl = !r_is3d || dsh == 16'd0 ? 16'd1 : dsh;

	/* Stage 2..6: DSP48E1 multipliers (16x16 = 1 DSP48E1 LAT=3 after 2-cycle ASTC divide; 17x16 = 1 DSP48E1 LAT=5) */
wire [31:0] t_w;
wire [32:0] wrh_w;
	am_mul #(.AW(16), .BW(16), .SIGNED(0), .LAT(3)) u_t_mul   (.clk(clk), .en(1'b1), .a(r_tw), .b(r_th), .p(t_w));
	am_mul #(.AW(17), .BW(16), .SIGNED(0), .LAT(5)) u_wrh_mul (.clk(clk), .en(1'b1), .a(r_wr), .b(r_h1), .p(wrh_w));

	/* Stage 6..7: plane size calculation */

wire [5:0] clay4_s    = r_clay_b0_4;

wire [3:0] clay3_s    = r_clay_c_3;

wire [3:0] clay_is1_s = r_clay_c_is1;
wire [33:0] ps_in = {
		clay4_s[5] ? {2'b00, r_t[31:29]} : {1'b0, r_wrh[32:29]},
		clay4_s[4] ? r_t[28:25]          : r_wrh[28:25],
		clay4_s[3] ? r_t[24:17]          : r_wrh[24:17],
		clay4_s[2] ? r_t[16:9]           : r_wrh[16:9],
		clay4_s[1] ? r_t[8:5]            : r_wrh[8:5],
		clay4_s[0] ? r_t[4:0]            : r_wrh[4:0]
	};
wire [33:0] ps, p;
wire [11:0] ps_0;
wire [10:0] ps_1_a;
wire [9:0]  ps_1_b, ps_1_c;
wire [8:0]  ps_1_d;
wire [11:0] ps_2_lo, ps_2_hi;
	am_shift #(.W(12), .SW(3)) u_ps0    (.a(ps_in[11:0]),  .amt(r_clay_b1_r[0]), .left(1'b1), .arith(1'b0), .y(ps_0));
	am_shift #(.W(11), .SW(3)) u_ps1_a  (.a(ps_in[15:5]),  .amt(r_clay_b1_r[1]), .left(1'b1), .arith(1'b0), .y(ps_1_a));
	am_shift #(.W(10), .SW(3)) u_ps1_b  (.a(ps_in[18:9]),  .amt(r_clay_b1_r[3]), .left(1'b1), .arith(1'b0), .y(ps_1_b));
	am_shift #(.W(10), .SW(3)) u_ps1_c  (.a(ps_in[21:12]), .amt(r_clay_b1_r[5]), .left(1'b1), .arith(1'b0), .y(ps_1_c));
	am_shift #(.W(9),  .SW(3)) u_ps1_d  (.a(ps_in[23:15]), .amt(r_clay_b1_r[6]), .left(1'b1), .arith(1'b0), .y(ps_1_d));
	am_shift #(.W(12), .SW(3)) u_ps2_lo (.a(ps_in[28:17]), .amt(r_clay_b1_r[2]), .left(1'b1), .arith(1'b0), .y(ps_2_lo));
	am_shift #(.W(12), .SW(3)) u_ps2_hi (.a(ps_in[33:22]), .amt(r_clay_b1_r[4]), .left(1'b1), .arith(1'b0), .y(ps_2_hi));
assign ps = {ps_2_hi[11:7], ps_2_lo[11:7], ps_1_d[8:7], ps_1_c[9:7], ps_1_b[9:7], ps_1_a[10:7], ps_0};
wire [33:0] t5_1 = {r_t5[28:0], 5'd0};
wire [33:0] t5_2 = {r_t5[27:0], 6'd0};
wire [33:0] p_in = {
		clay3_s[3] ? (clay_is1_s[3] ? t5_1[33:25] : t5_2[33:25]) : r_ps[33:25],
		clay3_s[2] ? (clay_is1_s[2] ? t5_1[24:17] : t5_2[24:17]) : r_ps[24:17],
		clay3_s[1] ? (clay_is1_s[1] ? t5_1[16:9]  : t5_2[16:9])  : r_ps[16:9],
		clay3_s[0] ? (clay_is1_s[0] ? t5_1[8:0]   : t5_2[8:0])   : r_ps[8:0]
	};
	am_add #(.W(34)) u_p (.a(r_p_in),
		.b(r_p_b63 ? 34'd63 : 34'd0), .ci(1'b0), .s(p), .co(carry_unused[4]));
wire [31:0] cp_w = {p[31:6], 6'd0};

	/* Stage 9..13: plane x depth via 26x16 DSP48E1 cascade (2 DSP48E1s, LAT=5 matches pipeline) */
wire [41:0] pd_prod_w;
wire [31:0] pd_w;
	am_mul #(.AW(26), .BW(16), .SIGNED(0), .LAT(5)) u_pd_mul (.clk(clk), .en(1'b1), .a(r_cp[31:6]), .b(r_dl6b), .p(pd_prod_w));
assign pd_w = {pd_prod_w[25:0], 6'd0};

	/* Stage S_ACC: accumulation and level step */
wire [31:0] nacc;
wire [3:0] cl1;
	am_add #(.W(32)) u_nacc (.a(acc), .b(r_pd), .ci(1'b0), .s(nacc), .co(carry_unused[5]));
	am_add #(.W(4)) u_cl1 (.a(cl), .b(4'd0), .ci(1'b1), .s(cl1), .co(carry_unused[6]));

	/* the slot taken (cs in S_LOAD) and the slot marked (wslot_v4), one-hot */
	reg [4:0] load_clr_s;

reg [3:0] acc_clr_q;

reg done_lo0, done_lo1, done_hi0, done_hi1;
wire idle_load_w = (st == S_IDLE) && dirty_nz && !mark && !mark_q_lo;
	wire done_next_w = (st == S_DRAIN) && v_p9_drain && (cl_p[16] == 4'd14);
	reg [6:0] ce_lw;

reg [5:0] ce_lf;
wire we_base_d = in_tu_a && (s_off[3:0] == GHCI_TEX_BASE);
wire we_size_d = in_tu_a && (s_off[3:0] == GHCI_TEX_SIZE);
wire we_img_d  = in_tu_a && (s_off[3:0] == GHCI_TEX_IMAGE);
wire we_str_d  = in_tu_a && (s_off[3:0] == GHCI_TEX_LAYER_STRIDE);
wire we_samp_d = in_tu_a && (s_off[3:0] == GHCI_TEX_SAMPLER);
wire we_lod_d  = in_tu_a && (s_off[3:0] == GHCI_TEX_LOD);
wire we_fmt_d  = in_tu_a && (s_off[3:0] == GHCI_TEX_FORMAT);
wire we_row_d  = in_tu_a && (s_off[3:0] == GHCI_TEX_ROW);

reg [31:0] clr, set;
	integer o;
	always @(*) begin
		for (o = 0; o < 8; o = o + 1) begin
			clr[o] = load_clr_s[0] && (cs_vld_clr_lo0 == o[4:0]);
			set[o] = mark_q_lo && (wslot_v4_lo == o[4:0]);
		end
		for (o = 8; o < 16; o = o + 1) begin
			clr[o] = load_clr_s[3] && (cs_vld_clr_lo1 == o[4:0]);
			set[o] = mark_q_lo && (wslot_v4_lo == o[4:0]);
		end
		for (o = 16; o < 24; o = o + 1) begin
			clr[o] = load_clr_s[1] && (cs_vld_clr_hi0 == o[4:0]);
			set[o] = mark_q_hi && (wslot_v4_hi == o[4:0]);
		end
		for (o = 24; o < 32; o = o + 1) begin
			clr[o] = load_clr_s[4] && (cs_vld_clr_hi1 == o[4:0]);
			set[o] = mark_q_hi && (wslot_v4_hi == o[4:0]);
		end
	end

	integer pi;
	always @(posedge clk or posedge rst_inv) begin
		if (rst_inv) begin
			st <= S_IDLE;
			dirty <= 32'd0;
			r_busy <= 1'b0;
			cs_0_lo <= 5'd0; cs_0_hi <= 5'd0;
			cs_1_lo <= 5'd0; cs_1_hi <= 5'd0;
			cs_2_lo <= 5'd0; cs_2_hi <= 5'd0;
			cs_3_lo <= 5'd0; cs_3_hi <= 5'd0;
			cs_bram_0 <= 5'd0; cs_bram_1 <= 5'd0;
			cs_vld_clr_lo0 <= 5'd0; cs_vld_clr_lo1 <= 5'd0; cs_vld_clr_hi0 <= 5'd0; cs_vld_clr_hi1 <= 5'd0;
			cs_vld_off_lo0 <= 5'd0; cs_vld_off_lo1 <= 5'd0; cs_vld_off_hi0 <= 5'd0; cs_vld_off_hi1 <= 5'd0;
			cs_waddr_off_01 <= 5'd0; cs_waddr_off_23 <= 5'd0;
			cs_waddr_pl_01  <= 5'd0; cs_waddr_pl_23  <= 5'd0;
			cl <= 4'd0;
			cl_ws_r[0] <= 4'd0; cl_ws_r[1] <= 4'd0;
			cl_hs_r[0] <= 4'd0; cl_hs_r[1] <= 4'd0;
			cl_dsh_r[0] <= 4'd0; cl_dsh_r[1] <= 4'd0;
			we_base_q <= 3'd0; we_size_q <= 3'd0; we_img_q <= 3'd0; we_str_q <= 3'd0;
			we_samp_q <= 3'd0; we_lod_q  <= 3'd0; we_fmt_q <= 2'd0; we_row_q <= 1'b0;
			we_size_cs_q <= 3'd0; we_img_cs_q <= 3'd0; we_fmt_cs_q <= 2'd0; we_row_cs_q <= 1'b0;
			we_base_vlo0 <= 1'b0; we_base_vlo1 <= 1'b0; we_base_vhi0 <= 1'b0; we_base_vhi1 <= 1'b0;
			we_size_vlo <= 1'b0; we_size_vhi <= 1'b0;
			we_img_vlo  <= 1'b0; we_img_vhi  <= 1'b0;
			we_str_vlo  <= 1'b0; we_str_vhi  <= 1'b0;
			we_samp_vlo <= 1'b0; we_samp_vhi <= 1'b0;
			we_lod_vlo  <= 1'b0; we_lod_vhi  <= 1'b0;
			we_fmt_vlo  <= 1'b0; we_fmt_vhi  <= 1'b0;
			we_row_vlo  <= 1'b0; we_row_vhi  <= 1'b0;
			mark_q_lo   <= 1'b0; mark_q_hi   <= 1'b0;
			base_vld  <= 32'd0;
			base_hi_vld <= 32'd0;
			rd_base_hi_vld_d1 <= 1'b0;
			rd_base_hi_vld_d2 <= 1'b0;
			size_vld  <= 32'd0;
			img_vld   <= 32'd0;
			str_vld   <= 32'd0;
			samp_vld  <= 32'd0;
			lod_vld   <= 32'd0;
			fmt_vld   <= 32'd0;
			row_vld   <= 32'd0;
			off_vld   <= 32'd0;
			rd_base_vld_d2_lo <= 1'b0; rd_base_vld_d2_hi <= 1'b0;
			rd_size_vld_d2_lo <= 1'b0; rd_size_vld_d2_hi <= 1'b0;
			rd_img_vld_d2_lo  <= 1'b0; rd_img_vld_d2_hi  <= 1'b0;
			rd_str_vld_d2_lo  <= 1'b0; rd_str_vld_d2_hi0  <= 1'b0; rd_str_vld_d2_hi1  <= 1'b0;
			rd_samp_vld_d2_lo <= 1'b0; rd_samp_vld_d2_hi0 <= 1'b0; rd_samp_vld_d2_hi1 <= 1'b0;
			rd_lod_vld_d2_lo  <= 1'b0; rd_lod_vld_d2_hi  <= 1'b0;
			rd_fmt_vld_d2_0   <= 1'b0; rd_fmt_vld_d2_1   <= 1'b0; rd_fmt_vld_d2_2 <= 1'b0;
			rd_row_vld_d2     <= 1'b0;
			rd_off_vld_d2     <= 1'b0;
			rd_loff_en_lo  <= 4'd0; rd_loff_en_hi     <= 4'd0;
			rd_pl_en_lo    <= 4'd0; rd_pl_en_hi       <= 4'd0;
			v_p        <= 15'd0;
			v_p13_a <= 1'b0; v_p13_b <= 1'b0; v_p13_c <= 1'b0;
			v_p9_we_off <= 4'd0; v_p9_we_pl <= 4'd0;
			v_p9_wa_off <= 4'd0; v_p9_wa_pl <= 4'd0;
			v_p9_wd_off <= 4'd0; v_p9_wd_pl <= 4'd0;
			v_p9_acc    <= 4'd0; v_p9_drain <= 1'b0;
			r_fmt      <= 21'd0;
			acc_clr_q  <= 4'd0;
			done_lo0 <= 1'b0; done_lo1 <= 1'b0; done_hi0 <= 1'b0; done_hi1 <= 1'b0;
			load_clr_s <= 5'd0;
			ce_lw      <= 7'd0;
			ce_lf      <= 6'd0;
			b_we_off0_q <= 5'd0; b_we_off1_q <= 5'd0; b_we_off2_q <= 5'd0; b_we_off3_q <= 5'd0;
			b_we_pl0_q  <= 5'd0; b_we_pl1_q  <= 5'd0; b_we_pl2_q  <= 5'd0; b_we_pl3_q  <= 5'd0;
		end else begin
			acc_clr_q  <= {4{(st == S_LOAD_WAIT)}};
			done_lo0 <= done_next_w; done_lo1 <= done_next_w;
			done_hi0 <= done_next_w; done_hi1 <= done_next_w;
			load_clr_s   <= {5{(st == S_IDLE) && dirty_nz && !mark && !mark_q_lo}};
			ce_lw        <= {7{load_clr_s[2]}};
			ce_lf        <= {6{(st == S_LOAD_WAIT)}};
			we_base_q <= {3{we_base_d}}; we_base_vlo0 <= we_base_d; we_base_vlo1 <= we_base_d; we_base_vhi0 <= we_base_d; we_base_vhi1 <= we_base_d;
			we_size_q <= {3{we_size_d}}; we_size_cs_q <= {3{we_size_d}}; we_size_vlo <= we_size_d; we_size_vhi <= we_size_d;
			we_img_q  <= {3{we_img_d}};  we_img_cs_q  <= {3{we_img_d}};  we_img_vlo  <= we_img_d;  we_img_vhi  <= we_img_d;
			we_str_q  <= {3{we_str_d}};  we_str_vlo  <= we_str_d;  we_str_vhi  <= we_str_d;
			we_samp_q <= {3{we_samp_d}}; we_samp_vlo <= we_samp_d; we_samp_vhi <= we_samp_d;
			we_lod_q  <= {3{we_lod_d}};  we_lod_vlo  <= we_lod_d;  we_lod_vhi  <= we_lod_d;
			we_fmt_q  <= {2{we_fmt_d}};  we_fmt_cs_q  <= {2{we_fmt_d}};  we_fmt_vlo  <= we_fmt_d;  we_fmt_vhi  <= we_fmt_d;
			we_row_q  <= we_row_d;       we_row_cs_q  <= we_row_d;       we_row_vlo  <= we_row_d;  we_row_vhi  <= we_row_d;
			mark_q_lo <= mark;
			mark_q_hi <= mark;

			for (o = 0; o < 16; o = o + 1) begin
				if (o < 8 ? (we_base_vlo0 && (wslot_base_lo   == o[4:0]))
				          : (we_base_vlo1 && (wslot_base_lo_b == o[4:0]))) base_vld[o] <= 1'b1;
				if (we_size_vlo && (wslot_size_lo == o[4:0])) size_vld[o] <= 1'b1;
				if (we_img_vlo  && (wslot_img_lo  == o[4:0])) img_vld[o]  <= 1'b1;
				if (we_str_vlo  && (wslot_str_lo  == o[4:0])) str_vld[o]  <= 1'b1;
				if (we_samp_vlo && (wslot_samp_lo == o[4:0])) samp_vld[o] <= 1'b1;
				if (we_lod_vlo  && (wslot_lod_lo  == o[4:0])) lod_vld[o]  <= 1'b1;
				if (we_fmt_vlo  && (wslot_fmt_lo  == o[4:0])) fmt_vld[o]  <= 1'b1;
				if (we_row_vlo  && (wslot_row_lo  == o[4:0])) row_vld[o]  <= 1'b1;
				if (done_lo0    && (cs_vld_off_lo0 == o[4:0]) && (o < 8))  off_vld[o] <= 1'b1;
				if (done_lo1    && (cs_vld_off_lo1 == o[4:0]) && (o >= 8)) off_vld[o] <= 1'b1;
			end
			for (o = 16; o < 32; o = o + 1) begin
				if (o < 24 ? (we_base_vhi0 && (wslot_base_hi   == o[4:0]))
				           : (we_base_vhi1 && (wslot_base_hi_b == o[4:0]))) base_vld[o] <= 1'b1;
				if (we_size_vhi && (wslot_size_hi == o[4:0])) size_vld[o] <= 1'b1;
				if (we_img_vhi  && (wslot_img_hi  == o[4:0])) img_vld[o]  <= 1'b1;
				if (we_str_vhi  && (wslot_str_hi  == o[4:0])) str_vld[o]  <= 1'b1;
				if (we_samp_vhi && (wslot_samp_hi == o[4:0])) samp_vld[o] <= 1'b1;
				if (we_lod_vhi  && (wslot_lod_hi  == o[4:0])) lod_vld[o]  <= 1'b1;
				if (we_fmt_vhi  && (wslot_fmt_hi  == o[4:0])) fmt_vld[o]  <= 1'b1;
				if (we_row_vhi  && (wslot_row_hi  == o[4:0])) row_vld[o]  <= 1'b1;
				if (done_hi0    && (cs_vld_off_hi0 == o[4:0]) && (o < 24)) off_vld[o] <= 1'b1;
				if (done_hi1    && (cs_vld_off_hi1 == o[4:0]) && (o >= 24)) off_vld[o] <= 1'b1;
			end

			rd_base_vld_d2_lo <= rd_slot_d1_base_lo[4] ? base_vld[{1'b1, rd_slot_d1_base_hi[3:0]}] : base_vld[{1'b0, rd_slot_d1_base_lo[3:0]}];
			rd_base_vld_d2_hi <= rd_slot_d1_base_hi[4] ? base_vld[{1'b1, rd_slot_d1_base_hi[3:0]}] : base_vld[{1'b0, rd_slot_d1_base_lo[3:0]}];
			if (in_tu_a && (s_off[3:0] == GHCI_TEX_BASE_HI)) begin
				base_hi_vld[wslot_d_a0] <= 1'b1;
			end
			rd_base_hi_vld_d1 <= base_hi_vld[rd_slot_bram0];
			rd_base_hi_vld_d2 <= rd_base_hi_vld_d1;
			rd_size_vld_d2_lo <= rd_slot_d1_size_lo[4] ? size_vld[{1'b1, rd_slot_d1_size_hi[3:0]}] : size_vld[{1'b0, rd_slot_d1_size_lo[3:0]}];
			rd_size_vld_d2_hi <= rd_slot_d1_size_hi[4] ? size_vld[{1'b1, rd_slot_d1_size_hi[3:0]}] : size_vld[{1'b0, rd_slot_d1_size_lo[3:0]}];
			rd_img_vld_d2_lo  <= rd_slot_d1_img_lo[4]  ? img_vld[{1'b1,  rd_slot_d1_img_hi[3:0]}]  : img_vld[{1'b0,  rd_slot_d1_img_lo[3:0]}];
			rd_img_vld_d2_hi  <= rd_slot_d1_img_hi[4]  ? img_vld[{1'b1,  rd_slot_d1_img_hi[3:0]}]  : img_vld[{1'b0,  rd_slot_d1_img_lo[3:0]}];
			rd_str_vld_d2_lo  <= rd_slot_d1_str_lo[4]  ? str_vld[{1'b1,  rd_slot_d1_str_hi[3:0]}]  : str_vld[{1'b0,  rd_slot_d1_str_lo[3:0]}];
			rd_str_vld_d2_hi0 <= rd_slot_d1_str_hi[4]  ? str_vld[{1'b1,  rd_slot_d1_str_hi[3:0]}]  : str_vld[{1'b0,  rd_slot_d1_str_lo[3:0]}];
			rd_str_vld_d2_hi1 <= rd_slot_d1_str_hi[4]  ? str_vld[{1'b1,  rd_slot_d1_str_hi[3:0]}]  : str_vld[{1'b0,  rd_slot_d1_str_lo[3:0]}];
			rd_samp_vld_d2_lo <= rd_slot_d1_samp_lo[4] ? samp_vld[{1'b1, rd_slot_d1_samp_hi[3:0]}] : samp_vld[{1'b0, rd_slot_d1_samp_lo[3:0]}];
			rd_samp_vld_d2_hi0<= rd_slot_d1_samp_hi[4] ? samp_vld[{1'b1, rd_slot_d1_samp_hi[3:0]}] : samp_vld[{1'b0, rd_slot_d1_samp_lo[3:0]}];
			rd_samp_vld_d2_hi1<= rd_slot_d1_samp_hi[4] ? samp_vld[{1'b1, rd_slot_d1_samp_hi[3:0]}] : samp_vld[{1'b0, rd_slot_d1_samp_lo[3:0]}];
			rd_lod_vld_d2_lo  <= rd_slot_d1_lod_lo[4]  ? lod_vld[{1'b1,  rd_slot_d1_lod_hi[3:0]}]  : lod_vld[{1'b0,  rd_slot_d1_lod_lo[3:0]}];
			rd_lod_vld_d2_hi  <= rd_slot_d1_lod_hi[4]  ? lod_vld[{1'b1,  rd_slot_d1_lod_hi[3:0]}]  : lod_vld[{1'b0,  rd_slot_d1_lod_lo[3:0]}];
			rd_fmt_vld_d2_0   <= rd_slot_d1_fmt_lo[4]  ? fmt_vld[{1'b1,  rd_slot_d1_fmt_hi[3:0]}]  : fmt_vld[{1'b0,  rd_slot_d1_fmt_lo[3:0]}];
			rd_fmt_vld_d2_1   <= rd_slot_d1_fmt_lo[4]  ? fmt_vld[{1'b1,  rd_slot_d1_fmt_hi[3:0]}]  : fmt_vld[{1'b0,  rd_slot_d1_fmt_lo[3:0]}];
			rd_fmt_vld_d2_2   <= rd_slot_d1_fmt_hi[4]  ? fmt_vld[{1'b1,  rd_slot_d1_fmt_hi[3:0]}]  : fmt_vld[{1'b0,  rd_slot_d1_fmt_lo[3:0]}];
			rd_row_vld_d2     <= rd_slot_d1_row_lo[4]  ? row_vld[{1'b1,  rd_slot_d1_row_hi[3:0]}]  : row_vld[{1'b0,  rd_slot_d1_row_lo[3:0]}];
			rd_off_vld_d2     <= rd_slot_d2_off_lo[4]  ? off_vld[{1'b1,  rd_slot_d2_off_hi[3:0]}]  : off_vld[{1'b0,  rd_slot_d2_off_lo[3:0]}];

			rd_loff_en_lo[0] <= (rlvl0_d1 != 4'd0) && rd_off_vld_d2;
			rd_loff_en_hi[0] <= (rlvl0_d1 != 4'd0) && rd_off_vld_d2;
			rd_loff_en_lo[1] <= (rlvl1_d1 != 4'd0) && rd_off_vld_d2;
			rd_loff_en_hi[1] <= (rlvl1_d1 != 4'd0) && rd_off_vld_d2;
			rd_loff_en_lo[2] <= (rlvl2_d1 != 4'd0) && rd_off_vld_d2;
			rd_loff_en_hi[2] <= (rlvl2_d1 != 4'd0) && rd_off_vld_d2;
			rd_loff_en_lo[3] <= (rlvl3_d1 != 4'd0) && rd_off_vld_d2;
			rd_loff_en_hi[3] <= (rlvl3_d1 != 4'd0) && rd_off_vld_d2;
			for (o = 0; o < 4; o = o + 1) begin
				rd_pl_en_lo[o] <= rd_off_vld_d2;
				rd_pl_en_hi[o] <= rd_off_vld_d2;
			end

			dirty <= (dirty & ~clr) | set;
			r_busy <= in_tu_b || mark_q_lo || dirty_nz || (st != S_IDLE && st != S_DONE);
			b_we_off0_q <= {5{v_p9_we_off[0]}};
			b_we_off1_q <= {5{v_p9_we_off[1]}};
			b_we_off2_q <= {5{v_p9_we_off[2]}};
			b_we_off3_q <= {5{v_p9_we_off[3]}};
			b_we_pl0_q  <= {5{v_p9_we_pl[0]}};
			b_we_pl1_q  <= {5{v_p9_we_pl[1]}};
			b_we_pl2_q  <= {5{v_p9_we_pl[2]}};
			b_we_pl3_q  <= {5{v_p9_we_pl[3]}};

			v_p     <= {v_p[13:0], st == S_RUN};
			v_p13_a <= v_p[14]; v_p13_b <= v_p[14]; v_p13_c <= v_p[14];
			v_p9_we_off <= {4{v_p13_a}};
			v_p9_we_pl  <= {4{v_p13_a}};
			v_p9_wa_off <= {4{v_p13_b}};
			v_p9_wa_pl  <= {4{v_p13_b}};
			v_p9_wd_off <= {4{v_p13_c}};
			v_p9_wd_pl  <= {4{v_p13_c}};
			v_p9_acc    <= {4{v_p13_a}};
			v_p9_drain  <= v_p13_b;
			if (ce_lf[4]) r_fmt[15:0]  <= cs_fmt_vld_lo  ? r_fmt_raw[15:0]  : 16'd0;
			if (ce_lf[5]) r_fmt[20:16] <= cs_fmt_vld_hi  ? r_fmt_raw[20:16] : 5'd0;

			cs_vld_clr_lo0 <= lo;
			cs_vld_clr_lo1 <= lo;
			cs_vld_clr_hi0 <= lo;
			cs_vld_clr_hi1 <= lo;

			case (st)
			S_IDLE: if (idle_load_w) begin
				cs_0_lo <= lo; cs_0_hi <= lo;
				cs_bram_0 <= lo; cs_bram_1 <= lo;
				st <= S_LOAD;
			end
			S_LOAD: begin
				cs_1_lo <= cs_0_lo; cs_1_hi <= cs_0_hi;
				cs_2_lo <= cs_0_lo; cs_2_hi <= cs_0_hi;
				cs_3_lo <= cs_0_lo; cs_3_hi <= cs_0_hi;
				cs_vld_off_lo0 <= cs_0_lo; cs_vld_off_lo1 <= cs_0_lo;
				cs_vld_off_hi0 <= cs_0_hi; cs_vld_off_hi1 <= cs_0_hi;
				cs_waddr_off_01 <= cs_0_lo; cs_waddr_off_23 <= cs_0_hi;
				cs_waddr_pl_01  <= cs_0_lo; cs_waddr_pl_23  <= cs_0_hi;
				cl <= 4'd0;
				cl_ws_r[0] <= 4'd0; cl_ws_r[1] <= 4'd0;
				cl_hs_r[0] <= 4'd0; cl_hs_r[1] <= 4'd0;
				cl_dsh_r[0] <= 4'd0; cl_dsh_r[1] <= 4'd0;
				st <= S_LOAD_WAIT;
			end
			S_LOAD_WAIT: begin
				st <= S_LOAD_FMT;
			end
			S_LOAD_FMT:  st <= S_LOAD_B;
			S_LOAD_B:    st <= S_RUN;
			S_RUN: begin
				cl <= cl1;
				cl_ws_r[0] <= cl1; cl_ws_r[1] <= cl1;
				cl_hs_r[0] <= cl1; cl_hs_r[1] <= cl1;
				cl_dsh_r[0] <= cl1; cl_dsh_r[1] <= cl1;
				if (cl == 4'd14)
					st <= S_DRAIN;
			end
			S_DRAIN: begin
				if (done_next_w)
					st <= S_DONE;
			end
			S_DONE: st <= S_IDLE;
			default: st <= S_IDLE;
			endcase
		end
	end

	always @(posedge clk) begin
		wslot_b_base    <= wslot_d_a0;
		wslot_b_size    <= wslot_d_a0;
		wslot_b_img     <= wslot_d_a0;
		wslot_b_str     <= wslot_d_a0;
		wslot_b_samp    <= wslot_d_a0;
		wslot_b_lod     <= wslot_d_a0;
		wslot_b_fmt     <= wslot_d_a1;
		wslot_b_row     <= wslot_d_a1;
		wslot_b_cs_size <= wslot_d_a1;
		wslot_b_cs_img  <= wslot_d_a1;
		wslot_b_cs_fmt  <= wslot_d_a1;
		wslot_b_cs_row  <= wslot_d_a1;
		wslot_base_lo <= wslot_d_b0; wslot_base_lo_b <= wslot_d_b0; wslot_base_hi <= wslot_d_b0; wslot_base_hi_b <= wslot_d_b0;
		wslot_size_lo <= wslot_d_b0; wslot_size_hi <= wslot_d_b0;
		wslot_img_lo  <= wslot_d_b0; wslot_img_hi  <= wslot_d_b0;
		wslot_str_lo  <= wslot_d_b1; wslot_str_hi  <= wslot_d_b1;
		wslot_samp_lo <= wslot_d_b1; wslot_samp_hi <= wslot_d_b1;
		wslot_lod_lo  <= wslot_d_b1; wslot_lod_hi  <= wslot_d_b1;
		wslot_fmt_lo  <= wslot_d_b1; wslot_fmt_hi  <= wslot_d_b1;
		wslot_row_lo  <= wslot_d_b1; wslot_row_hi  <= wslot_d_b1;
		wslot_v4_lo   <= wslot_d_vlo; wslot_v4_hi  <= wslot_d_vhi;
		wdata_q_a <= st_wdata;
		wdata_q_b <= st_wdata;

		rd_base_q <= bram_base_rdata;
		rd_slot_d1_bhi <= rd_slot_bram0;
		rd_base_hi_q <= base_hi_mem[rd_slot_d1_bhi];
		/* base_hi data: qualified by base_hi_vld (no reset) */
		if (in_tu_a && (s_off[3:0] == GHCI_TEX_BASE_HI))
			base_hi_mem[wslot_d_a0] <= st_wdata;
		rd_size_q <= bram_size_rdata;
		rd_img_q  <= bram_img_rdata;
		rd_str_q  <= bram_str_rdata;
		rd_samp_q <= bram_samp_rdata;
		rd_lod_q  <= bram_lod_rdata;
		rd_fmt_q  <= bram_fmt_rdata;
		rd_row_q  <= bram_row_rdata;

		rd_slot_d1_base_lo <= rd_slot; rd_slot_d1_base_hi <= rd_slot;
		rd_slot_d1_size_lo <= rd_slot; rd_slot_d1_size_hi <= rd_slot;
		rd_slot_d1_img_lo  <= rd_slot; rd_slot_d1_img_hi  <= rd_slot;
		rd_slot_d1_str_lo  <= rd_slot; rd_slot_d1_str_hi  <= rd_slot;
		rd_slot_d1_samp_lo <= rd_samp_slot; rd_slot_d1_samp_hi <= rd_samp_slot;
		rd_slot_d1_lod_lo  <= rd_slot; rd_slot_d1_lod_hi  <= rd_slot;
		rd_slot_d1_fmt_lo  <= rd_slot; rd_slot_d1_fmt_hi  <= rd_slot;
		rd_slot_d1_row_lo  <= rd_slot; rd_slot_d1_row_hi  <= rd_slot;
		rd_slot_d1_op      <= rd_slot;
		rd_slot_d2_off_lo  <= rd_slot_d1_op;
		rd_slot_d2_off_hi  <= rd_slot_d1_op;

		raddr_off0_q <= {rd_slot_d1_op, rd_level};
		raddr_off1_q <= {rd_slot_d1_op, rd_level1};
		raddr_off2_q <= {rd_slot_d1_op, rd_level2};
		raddr_off3_q <= {rd_slot_d1_op, rd_level3};
		raddr_pl0_q  <= {rd_slot_d1_op, rd_level};
		raddr_pl1_q  <= {rd_slot_d1_op, rd_level1};
		raddr_pl2_q  <= {rd_slot_d1_op, rd_level2};
		raddr_pl3_q  <= {rd_slot_d1_op, rd_level3};
		rlvl0_d1 <= raddr_off0_q[3:0];
		rlvl1_d1 <= raddr_off1_q[3:0];
		rlvl2_d1 <= raddr_off2_q[3:0];
		rlvl3_d1 <= raddr_off3_q[3:0];
		rd_off0_q <= bram_off0_rdata;
		rd_off1_q <= bram_off1_rdata;
		rd_off2_q <= bram_off2_rdata;
		rd_off3_q <= bram_off3_rdata;
		rd_pl0_q  <= bram_pl0_rdata;
		rd_pl1_q  <= bram_pl1_rdata;
		rd_pl2_q  <= bram_pl2_rdata;
		rd_pl3_q  <= bram_pl3_rdata;

		cl_p[0]  <= cl;
		cl1_p[0] <= cl1;
		for (pi = 1; pi < 17; pi = pi + 1) begin
			cl_p[pi]  <= cl_p[pi - 1];
			cl1_p[pi] <= cl1_p[pi - 1];
		end
		r_w      <= w;
		r_h      <= h;
		r_dl     <= dl;
		r_tw_vp  <= tw_vp_w;
		r_th_vp  <= th_vp_w;
		r_tw_4   <= tw_4;
		r_th_4   <= th_4;
		r_t_blk0 <= r_clay_a[4];
		r_t_bw0  <= r_bw;
		r_t_bh0  <= r_bh;
		r_tw_s1  <= tw_s1_w;
		r_th_s1  <= th_s1_w;
		r_tw_4_d1 <= r_tw_4;
		r_th_4_d1 <= r_th_4;
		r_t_blk1 <= r_t_blk0;
		r_tw     <= tw;
		r_th     <= th;
		r_wr     <= wr;
		r_h1     <= r_h;
		r_h1_unused <= 16'd0;
		r_dl1    <= r_dl;
		r_dl2    <= r_dl1;
		r_dl3    <= r_dl2;
		r_dl3b   <= r_dl3;
		r_dl4    <= r_dl3b;
		r_dl4b   <= r_dl4;
		r_dl4c   <= r_dl4b;
		r_t      <= t_w;
		r_wrh    <= wrh_w;
		r_dl5    <= r_dl4c;
		r_ps     <= ps;
		r_t5     <= r_t[28:0];
		r_dl6    <= r_dl5;
		r_p_in   <= p_in;
		r_p_b63  <= !(clay3_s[0] && !clay_is1_s[0]);
		r_dl6b   <= r_dl6;
		r_cp     <= cp_w;
		r_cp7    <= r_cp[31:6];
		r_cp8    <= r_cp7;
		r_cp9    <= r_cp8;
		r_cp10   <= r_cp9;
		r_cp11   <= r_cp10;
		r_cp12   <= r_cp11;
		r_pd     <= pd_w;

		if (ce_lw[6]) begin
			cs_size_vld_lo <= cs_0_lo[4] ? size_vld[{1'b1, cs_0_hi[3:0]}] : size_vld[{1'b0, cs_0_lo[3:0]}];
			cs_size_vld_hi <= cs_0_hi[4] ? size_vld[{1'b1, cs_0_hi[3:0]}] : size_vld[{1'b0, cs_0_lo[3:0]}];
			cs_img_vld_lo  <= cs_1_lo[4] ? img_vld[{1'b1,  cs_1_hi[3:0]}] : img_vld[{1'b0,  cs_1_lo[3:0]}];
			cs_img_vld_hi  <= cs_1_hi[4] ? img_vld[{1'b1,  cs_1_hi[3:0]}] : img_vld[{1'b0,  cs_1_lo[3:0]}];
			cs_fmt_vld_lo  <= cs_2_lo[4] ? fmt_vld[{1'b1,  cs_2_hi[3:0]}] : fmt_vld[{1'b0,  cs_2_lo[3:0]}];
			cs_fmt_vld_hi  <= cs_2_hi[4] ? fmt_vld[{1'b1,  cs_2_hi[3:0]}] : fmt_vld[{1'b0,  cs_2_lo[3:0]}];
			cs_row_vld_q   <= cs_3_lo[4] ? row_vld[{1'b1,  cs_3_hi[3:0]}] : row_vld[{1'b0,  cs_3_lo[3:0]}];
		end
		if (acc_clr_q[0]) acc[7:0]   <= 8'd0; else if (v_p9_acc[0]) acc[7:0]   <= nacc[7:0];
		if (acc_clr_q[1]) acc[15:8]  <= 8'd0; else if (v_p9_acc[1]) acc[15:8]  <= nacc[15:8];
		if (acc_clr_q[2]) acc[23:16] <= 8'd0; else if (v_p9_acc[2]) acc[23:16] <= nacc[23:16];
		if (acc_clr_q[3]) acc[31:24] <= 8'd0; else if (v_p9_acc[3]) acc[31:24] <= nacc[31:24];

		if (v_p9_wa_off[0]) b_waddr_off_r[0] <= {cs_waddr_off_01, cl1_p[16]};
		if (v_p9_wa_off[1]) b_waddr_off_r[1] <= {cs_waddr_off_01, cl1_p[16]};
		if (v_p9_wa_off[2]) b_waddr_off_r[2] <= {cs_waddr_off_23, cl1_p[16]};
		if (v_p9_wa_off[3]) b_waddr_off_r[3] <= {cs_waddr_off_23, cl1_p[16]};
		if (v_p9_wa_pl[0])  b_waddr_pl_r[0]  <= {cs_waddr_pl_01,  cl_p[16]};
		if (v_p9_wa_pl[1])  b_waddr_pl_r[1]  <= {cs_waddr_pl_01,  cl_p[16]};
		if (v_p9_wa_pl[2])  b_waddr_pl_r[2]  <= {cs_waddr_pl_23,  cl_p[16]};
		if (v_p9_wa_pl[3])  b_waddr_pl_r[3]  <= {cs_waddr_pl_23,  cl_p[16]};
		if (v_p9_wd_off[0]) b_wdata_off_q[0][12:0]  <= nacc[18:6];
		if (v_p9_wd_off[1]) b_wdata_off_q[1][12:0]  <= nacc[18:6];
		if (v_p9_wd_off[2]) b_wdata_off_q[0][25:13] <= nacc[31:19];
		if (v_p9_wd_off[3]) b_wdata_off_q[1][25:13] <= nacc[31:19];
		if (v_p9_wd_pl[0])  b_wdata_pl_q[0][12:0]   <= r_cp12[12:0];
		if (v_p9_wd_pl[1])  b_wdata_pl_q[1][12:0]   <= r_cp12[12:0];
		if (v_p9_wd_pl[2])  b_wdata_pl_q[0][25:13]  <= r_cp12[25:13];
		if (v_p9_wd_pl[3])  b_wdata_pl_q[1][25:13]  <= r_cp12[25:13];

		/* Unconditional BRAM output capture registers (0 LUTs post-RAM for Rule 4 clean) */
		r_sz_raw  <= cs_size_rdata;
		r_img_raw <= cs_img_rdata;
		r_fmt_raw <= cs_fmt_rdata;
		r_row_raw <= cs_row_rdata;

		if (ce_lf[0]) r_sz[15:0]   <= cs_size_vld_lo ? r_sz_raw[15:0]   : 16'd0;
		if (ce_lf[1]) r_sz[31:16]  <= cs_size_vld_hi ? r_sz_raw[31:16]  : 16'd0;
		if (ce_lf[2]) r_img[7:0]   <= cs_img_vld_lo  ? r_img_raw[7:0]   : 8'd0;
		if (ce_lf[2]) r_img[15:8]  <= cs_img_vld_lo  ? r_img_raw[15:8]  : 8'd0;
		if (ce_lf[3]) r_img[23:16] <= cs_img_vld_hi  ? r_img_raw[23:16] : 8'd0;
		if (ce_lf[3]) r_img[31:24] <= cs_img_vld_hi  ? r_img_raw[31:24] : 8'd0;
		if (ce_lf[5]) r_row        <= cs_row_vld_q   ? r_row_raw        : 5'd0;

		r_w0  <= r_sz[15:0] == 16'd0 ? 16'd1 : r_sz[15:0];
		r_h0  <= r_sz[31:16] == 16'd0 ? 16'd1 : r_sz[31:16];
		r_cnt <= r_img[GHCI_IMG_COUNT +: 16] == 16'd0 ? 16'd1 : r_img[GHCI_IMG_COUNT +: 16];
		r_clay_a       <= clay;
		r_clay_b0      <= clay;
		r_clay_b1_r[0] <= clay[2:0];
		r_clay_b1_r[1] <= clay[2:0];
		r_clay_b1_r[2] <= clay[2:0];
		r_clay_b1_r[3] <= clay[2:0];
		r_clay_b1_r[4] <= clay[2:0];
		r_clay_b1_r[5] <= clay[2:0];
		r_clay_b1_r[6] <= clay[2:0];
		r_clay_b1_hi   <= clay[7:3];
		r_clay_c       <= clay;
		r_bw           <= blk_wh_w[3:0];
		r_bh           <= blk_wh_w[7:4];
		r_ycbcr422     <= (ENABLE_SAMPLER_YCBCR != 0) && (r_fmt[7:0] == 8'hD0 || r_fmt[7:0] == 8'hD1);
		r_clay_b0_4  <= {6{clay[4]}};
		r_clay_c_3   <= {4{clay[3]}};
		r_clay_c_is1 <= {4{clay[2:0] == 3'd1}};
		r_is3d       <= r_img[GHCI_IMG_TYPE +: 3] == 3'd2;
	end

assign busy = r_busy;
assign rd_base   = {rd_base_vld_d2_hi ? rd_base_q[31:16] : 16'd0, rd_base_vld_d2_lo ? rd_base_q[15:0] : 16'd0};
assign rd_base_hi = rd_base_hi_vld_d2 ? rd_base_hi_q : 32'd0;
assign rd_size   = {rd_size_vld_d2_hi ? rd_size_q[31:16] : 16'd0, rd_size_vld_d2_lo ? rd_size_q[15:0] : 16'd0};
assign rd_image  = {rd_img_vld_d2_hi  ? rd_img_q[31:16]  : 16'd0, rd_img_vld_d2_lo  ? rd_img_q[15:0]  : 16'd0};
assign rd_stride = {rd_str_vld_d2_hi1 ? rd_str_q[31:24] : 8'd0, rd_str_vld_d2_hi0 ? rd_str_q[23:16] : 8'd0, rd_str_vld_d2_lo ? rd_str_q[15:0] : 16'd0};
assign rd_samp   = {rd_samp_vld_d2_hi1 ? rd_samp_q[31:24] : 8'd0, rd_samp_vld_d2_hi0 ? rd_samp_q[23:16] : 8'd0, rd_samp_vld_d2_lo ? rd_samp_q[15:0] : 16'd0};
assign rd_lod    = {rd_lod_vld_d2_hi  ? rd_lod_q[31:16]  : 16'd0, rd_lod_vld_d2_lo  ? rd_lod_q[15:0]  : 16'd0};
assign rd_loff   = {rd_loff_en_hi[0] ? rd_off0_q[25:13] : 13'd0, rd_loff_en_lo[0] ? rd_off0_q[12:0] : 13'd0, 6'd0};
assign rd_loff1  = {rd_loff_en_hi[1] ? rd_off1_q[25:13] : 13'd0, rd_loff_en_lo[1] ? rd_off1_q[12:0] : 13'd0, 6'd0};
assign rd_loff2  = {rd_loff_en_hi[2] ? rd_off2_q[25:13] : 13'd0, rd_loff_en_lo[2] ? rd_off2_q[12:0] : 13'd0, 6'd0};
assign rd_loff3  = {rd_loff_en_hi[3] ? rd_off3_q[25:13] : 13'd0, rd_loff_en_lo[3] ? rd_off3_q[12:0] : 13'd0, 6'd0};
assign rd_plane  = {rd_pl_en_hi[0]   ? rd_pl0_q[25:13]  : 13'd0, rd_pl_en_lo[0]   ? rd_pl0_q[12:0]  : 13'd0, 6'd0};
assign rd_plane1 = {rd_pl_en_hi[1]   ? rd_pl1_q[25:13]  : 13'd0, rd_pl_en_lo[1]   ? rd_pl1_q[12:0]  : 13'd0, 6'd0};
assign rd_plane2 = {rd_pl_en_hi[2]   ? rd_pl2_q[25:13]  : 13'd0, rd_pl_en_lo[2]   ? rd_pl2_q[12:0]  : 13'd0, 6'd0};
assign rd_plane3 = {rd_pl_en_hi[3]   ? rd_pl3_q[25:13]  : 13'd0, rd_pl_en_lo[3]   ? rd_pl3_q[12:0]  : 13'd0, 6'd0};
assign rd_fmt    = {rd_fmt_vld_d2_2 ? rd_fmt_q[20:14] : 7'd0, rd_fmt_vld_d2_1 ? rd_fmt_q[13:7] : 7'd0, rd_fmt_vld_d2_0 ? rd_fmt_q[6:0] : 7'd0};
	assign rd_row    = rd_row_vld_d2 ? rd_row_q[1:0] : 2'd0;
	assign rd_row64  = rd_row_vld_d2 ? rd_row_q[2]   : 1'b0;
	assign rd_tbuf   = rd_row_vld_d2 ? rd_row_q[3]   : 1'b0;
	assign rd_is1d   = rd_row_vld_d2 ? rd_row_q[4]   : 1'b0;

wire unused_ok = &{1'b0, s_fs_hi[4], s_fs_hi_1[4], s_fs_hi_2[4],
		pd_prod_w[41:26],
		ws_lo_full[10:8], hs_lo_full[10:8], dsh_lo_full[10:8],
		ps_1_a[6:0], ps_1_b[6:0], ps_1_c[6:0], ps_1_d[6:0], ps_2_lo[6:0], ps_2_hi[6:0],
		nacc[5:0], acc[5:0], r_h1_unused, cs_3_hi[4],
		p[33:32], p[5:0], r_t[31:29], r_cp[5:0], r_clay_a[4:0], r_clay_b0,
		r_clay_b1_hi, r_clay_c, load_clr_s[2], ce_lw[5:0]};
endmodule

`default_nettype wire
