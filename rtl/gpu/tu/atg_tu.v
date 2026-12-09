/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu: The texture unit (design §2.3, §3.7): addressing, cache, filter;
 * one MC client.
 *
 * Wiring of its children: atg_tu_addr
 * (descriptors and their level offsets, cube faces, LOD, wrap, addresses),
 * atg_tu_cache (the T$ on the MC port), atg_tu_filter (the 8-bit path:
 * texel conversion, compare, the filters over the passes) and atg_tu_ffilt
 * (the fp32 path of the formats of TEX_FORMAT, ta_ctl[20]).  Quads go
 * through in request order: the cache hands a pass to the filter of its
 * path when the filter of the other path is idle (has no quad), so the
 * returns of the two do not overtake each other (atg_tu_filter keeps
 * several quads of its path in its pipeline).  busy approximates STATUS.TU_BUSY: a quad on one of the links or
 * the level offsets being computed (a quad inside a child between them is
 * not seen; atg_cp_seq's SET_REG of the TU range also waits for the RX and
 * the SUs, which hold every fragment still to be textured).
 * See spec/gpu/tu/atg_tu.md.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

`ifdef CFG_TU_L1_BANKS
`define ATG_TU_DEF_L1_BANKS `CFG_TU_L1_BANKS
`else
`define ATG_TU_DEF_L1_BANKS 4
`endif

`ifdef CFG_TU_L1_CACHE_KB
`define ATG_TU_DEF_L1_CACHE_KB `CFG_TU_L1_CACHE_KB
`else
`define ATG_TU_DEF_L1_CACHE_KB 8
`endif

`ifdef CFG_TU_ENABLE_FFILT
`define ATG_TU_DEF_ENABLE_FFILT (`CFG_TU_ENABLE_FFILT != 0)
`else
`define ATG_TU_DEF_ENABLE_FFILT 1
`endif

`ifdef ATG_CONFIG_VH
`ifdef CFG_TU_ENABLE_BILINEAR
`define ATG_TU_DEF_ENABLE_BILINEAR (`CFG_TU_ENABLE_BILINEAR != 0)
`else
`define ATG_TU_DEF_ENABLE_BILINEAR 1
`endif

`ifdef CFG_ENABLE_TRILINEAR
`define ATG_TU_DEF_ENABLE_TRILINEAR (`CFG_ENABLE_TRILINEAR != 0)
`else
`define ATG_TU_DEF_ENABLE_TRILINEAR 1
`endif

`ifdef CFG_ENABLE_3D_CUBE
`define ATG_TU_DEF_ENABLE_3D_CUBE (`CFG_ENABLE_3D_CUBE != 0)
`else
`define ATG_TU_DEF_ENABLE_3D_CUBE 1
`endif

`ifdef CFG_ENABLE_BC
`define ATG_TU_DEF_ENABLE_BC (`CFG_ENABLE_BC != 0)
`else
`define ATG_TU_DEF_ENABLE_BC 1
`endif

`ifdef CFG_ENABLE_ETC2
`define ATG_TU_DEF_ENABLE_ETC2 (`CFG_ENABLE_ETC2 != 0)
`else
`define ATG_TU_DEF_ENABLE_ETC2 1
`endif

`ifdef CFG_ENABLE_ANISO
`define ATG_TU_DEF_ENABLE_ANISO (`CFG_ENABLE_ANISO != 0)
`else
`define ATG_TU_DEF_ENABLE_ANISO 1
`endif

`ifdef CFG_ENABLE_SEAMLESS_CUBE
`define ATG_TU_DEF_ENABLE_SEAMLESS_CUBE (`CFG_ENABLE_SEAMLESS_CUBE != 0)
`else
`define ATG_TU_DEF_ENABLE_SEAMLESS_CUBE 1
`endif

`ifdef CFG_ENABLE_ARRAY
`define ATG_TU_DEF_ENABLE_ARRAY (`CFG_ENABLE_ARRAY != 0)
`else
`define ATG_TU_DEF_ENABLE_ARRAY 1
`endif

`ifdef CFG_ENABLE_MSAA
`define ATG_TU_DEF_ENABLE_MSAA (`CFG_ENABLE_MSAA != 0)
`else
`define ATG_TU_DEF_ENABLE_MSAA 1
`endif

`else
`define ATG_TU_DEF_ENABLE_BILINEAR 1
`define ATG_TU_DEF_ENABLE_TRILINEAR 1
`define ATG_TU_DEF_ENABLE_3D_CUBE 1
`define ATG_TU_DEF_ENABLE_BC 1
`define ATG_TU_DEF_ENABLE_ETC2 1
`define ATG_TU_DEF_ENABLE_ANISO 1
`define ATG_TU_DEF_ENABLE_SEAMLESS_CUBE 1
`define ATG_TU_DEF_ENABLE_ARRAY 1
`define ATG_TU_DEF_ENABLE_MSAA 1
`endif

module atg_tu #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter L1_CACHE_KB = `ATG_TU_DEF_L1_CACHE_KB,
	parameter L1_BANKS = `ATG_TU_DEF_L1_BANKS,
	parameter ENABLE_BILINEAR = `ATG_TU_DEF_ENABLE_BILINEAR,
	parameter ENABLE_TRILINEAR = `ATG_TU_DEF_ENABLE_TRILINEAR,
	parameter ENABLE_3D_CUBE = `ATG_TU_DEF_ENABLE_3D_CUBE,
	parameter ENABLE_BC = `ATG_TU_DEF_ENABLE_BC,
	parameter ENABLE_ETC2 = `ATG_TU_DEF_ENABLE_ETC2,
	parameter ENABLE_ANISO = `ATG_TU_DEF_ENABLE_ANISO,
	parameter ENABLE_SEAMLESS_CUBE = `ATG_TU_DEF_ENABLE_SEAMLESS_CUBE,
	parameter ENABLE_ARRAY = `ATG_TU_DEF_ENABLE_ARRAY,
	parameter ENABLE_MSAA = `ATG_TU_DEF_ENABLE_MSAA,
	parameter ENABLE_FFILT = `ATG_TU_DEF_ENABLE_FFILT
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [9:0] st_idx,
	input wire [31:0] st_wdata,
	input wire inv,
	output wire busy,
	/* GHCI 1.0 Descriptor Table bind & invalidation (from atg_cp_seq) */
	input wire desc_bind_valid,
	input wire desc_bind_cs,
	input wire desc_bind_kind,
	input wire [2:0] desc_bind_set,
	input wire [63:0] desc_bind_va,
	input wire [15:0] desc_bind_size,
	input wire desc_inval,
	/* Requests from the SU (atg_su tx_* /tr_*) */
	input wire tx_valid,
	output wire tx_ready,
	input wire [7:0] tx_op,
	input wire [15:0] tx_slot,
	input wire [15:0] tx_samp_slot,
	input wire tx_vs,
	input wire tx_cs,
	input wire [3:0] tx_mask,
	input wire [639:0] tx_coord,
	input wire [11:0] tx_off,
	input wire [15:0] tx_tag,
	input wire tx_last,
	/* Return */
	output wire tr_valid,
	input wire tr_ready,
	output wire [15:0] tr_tag,
	output wire [511:0] tr_data,
	output wire tr_last,
	/* AMB client port (design §4.1) */
	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error,
	output reg dt_fault,
	output reg [63:0] dt_fault_addr
);
	`include "atg1_regs.vh"
	wire ta_valid, ta_ready, ta_last;
	wire [511:0] ta_addr;
	wire [15:0] ta_bord, tc_bord;
	wire [31:0] tc_lo;
	wire [127:0] ta_wts;
	wire [15:0] ta_tag;
	wire [3:0] ta_mask;
	wire [49:0] ta_ctl;
	wire [3:0]  ta_bcol_idx;
	wire [127:0] ta_value;
	wire tc_valid, tc_ready, tc_last;
	wire desc_busy;
	wire [511:0] tc_texels;
	wire [127:0] tc_wts;
	wire [15:0] tc_tag;
	wire [3:0] tc_mask;
	wire [53:0] tc_ctl_ext;
	wire [49:0] tc_ctl = tc_ctl_ext[49:0];
	wire [127:0] tc_value;

`ifndef SYNTH_ASIC
	(* keep_hierarchy = "yes" *)
`endif
	/* GHCI 1.0 Descriptor Table state & memory-fetch FSM */
	localparam [4:0] DT_IDLE = 5'd0, DT_NULL = 5'd1, DT_TEX_REQ = 5'd2, DT_TEX_RSP = 5'd3,
		DT_TEX_WR = 5'd4, DT_SAMP_REQ = 5'd5, DT_SAMP_RSP = 5'd6, DT_SAMP_WR = 5'd7,
		DT_WAIT_DESC = 5'd8, DT_ISSUE = 5'd9, DT_MIP_SUM = 5'd10,
		DT_MIP_S1 = 5'd11, DT_MIP_S2 = 5'd12, DT_MIP_S3 = 5'd13, DT_MIP_CHK = 5'd14,
		DT_MIP_S0B = 5'd15, DT_MIP_S1B = 5'd16, DT_CHK = 5'd17, DT_MIP_CHK2 = 5'd18;

	reg        desc_table_mode;
	reg        legacy_desc_wr;
	reg [15:0] tex_tbl_va_w  [0:1][0:7][0:3];
	reg [7:0]  tex_tbl_va_nz [0:1];
	reg [15:0] tex_tbl_sz  [0:1][0:7];
	reg [15:0] samp_tbl_va_w [0:1][0:7][0:3];
	reg [7:0]  samp_tbl_va_nz [0:1];
	reg [15:0] samp_tbl_sz [0:1][0:7];

	(* fsm_encoding = "one_hot" *) reg [4:0] dt_st;
	reg [7:0]  dt_op;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [7:0] dt_op_addr;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [1:0] dt_op_null, dt_op_null_b1, dt_op_null_b2, dt_op_null_b3;
	reg [15:0] dt_slot, dt_samp;
	reg        dt_vs, dt_cs;
	reg [3:0]  dt_mask;
	reg [639:0] dt_coord;
	reg [11:0] dt_off;
	reg [15:0] dt_tag;
	reg        dt_last;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [2:0] dt_wr_cnt, dt_wr_cnt_u, dt_wr_cnt_u_b, dt_wr_cnt_u2, dt_wr_cnt_u3, dt_wr_cnt_uc, dt_wr_cnt_uc_b;
	(* keep = "true", dont_touch = "true" *) reg [2:0] dt_wr_cnt_b, dt_wr_cnt_b1, dt_wr_cnt_b2, dt_wr_cnt_b3, dt_wr_cnt_c, dt_wr_cnt_d, dt_wr_cnt_d1, dt_wr_cnt_d2, dt_wr_cnt_d3;
	reg [255:0] dt_tex_raw;
	reg [127:0] dt_samp_raw;
	reg        dt_tex_valid, dt_samp_valid;
	reg        dt_tex_vs, dt_samp_vs;
	reg        dt_tex_cs, dt_samp_cs;
	reg [15:0] dt_tex_idx, dt_samp_idx;

	wire use_mem_desc = desc_table_mode || !legacy_desc_wr;
	wire dt_need_samp = (tx_op[1:0] != 2'd2) && (tx_op[1:0] != 2'd3);
	wire [18:0] dt_tex_sz_need, dt_samp_sz_need;
	wire dt_tsz_co_un, dt_ssz_co_un;
	am_add #(.W(19)) u_dt_tsz (.a({5'd0, tx_slot[12:0], 1'b0}), .b(19'd2), .ci(1'b0), .s(dt_tex_sz_need), .co(dt_tsz_co_un));
	am_add #(.W(19)) u_dt_ssz (.a({6'd0, tx_samp_slot[12:0]}), .b(19'd1), .ci(1'b0), .s(dt_samp_sz_need), .co(dt_ssz_co_un));
	reg [15:0] dt_tex_sz_r, dt_samp_sz_r;
	reg [18:0] dt_tex_sz_need_r, dt_samp_sz_need_r;
	reg        dt_tex_va_nz_r, dt_samp_va_nz_r, dt_tex_hit_r, dt_samp_hit_r, dt_need_samp_r;
	wire [18:0] dt_tsz_cmp_d, dt_ssz_cmp_d;
	wire        dt_tsz_cmp_co, dt_ssz_cmp_co;
	am_add #(.W(19)) u_dt_tsz_cmp (.a({3'd0, dt_tex_sz_r}),  .b(~dt_tex_sz_need_r),  .ci(1'b1), .s(dt_tsz_cmp_d), .co(dt_tsz_cmp_co));
	am_add #(.W(19)) u_dt_ssz_cmp (.a({3'd0, dt_samp_sz_r}), .b(~dt_samp_sz_need_r), .ci(1'b1), .s(dt_ssz_cmp_d), .co(dt_ssz_cmp_co));
	wire dt_tex_null_chk  = !dt_tex_va_nz_r  || !dt_tsz_cmp_co;
	wire dt_samp_null_chk = dt_need_samp_r && (!dt_samp_va_nz_r || !dt_ssz_cmp_co);
	wire [1:0] tx_cs_misc;
	wire dt_tex_hit_in   = dt_tex_valid && (dt_tex_cs == tx_cs_misc[0]) && (dt_tex_vs == tx_vs) && (dt_tex_idx == tx_slot);
	wire dt_samp_hit_in  = !dt_need_samp || (dt_samp_valid && (dt_samp_cs == tx_cs_misc[1]) && (dt_samp_vs == tx_vs) && (dt_samp_idx == tx_samp_slot));

	wire dt_req_active = (dt_st == DT_TEX_REQ) || (dt_st == DT_SAMP_REQ);
	wire [63:0] dt_tex_byte_addr, dt_samp_byte_addr;
	reg [63:0] dt_req_va_r, dt_tex_va_r, dt_samp_va_r;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg dt_tex_row_nz_r, dt_tex_row_nz_b_r, dt_tex_sl_nz_r, dt_tex_sl_nz_b_r;
	(* keep = "true", dont_touch = "true" *) reg [LINE_SHIFT-5:0] dt_samp_wsel_r [0:7];
	integer isw;
	wire dt_tba_co_un, dt_sba_co_un;
	am_add #(.W(64)) u_dt_tba (.a(dt_tex_va_r),  .b({46'd0, dt_slot[12:0], 5'd0}), .ci(1'b0), .s(dt_tex_byte_addr),  .co(dt_tba_co_un));
	am_add #(.W(64)) u_dt_sba (.a(dt_samp_va_r), .b({47'd0, dt_samp[12:0], 4'd0}), .ci(1'b0), .s(dt_samp_byte_addr), .co(dt_sba_co_un));
	wire dt_tex_sel_w = (dt_st == DT_TEX_REQ || dt_st == DT_TEX_RSP || dt_st == DT_MIP_SUM);
	wire [7:0] dt_tex_sel_b;
`ifdef SYNTH_KINTEX7
	genvar gdts;
	generate
	for (gdts = 0; gdts < 8; gdts = gdts + 1) begin : g_dt_tsel_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dtsb (.O(dt_tex_sel_b[gdts]), .I0(dt_tex_sel_w));
	end
	endgenerate
`else
	assign dt_tex_sel_b = {8{dt_tex_sel_w}};
`endif
	wire [63:0] dt_cur_byte_addr = {
		dt_tex_sel_b[7] ? dt_tex_byte_addr[63:56] : dt_samp_byte_addr[63:56],
		dt_tex_sel_b[6] ? dt_tex_byte_addr[55:48] : dt_samp_byte_addr[55:48],
		dt_tex_sel_b[5] ? dt_tex_byte_addr[47:40] : dt_samp_byte_addr[47:40],
		dt_tex_sel_b[4] ? dt_tex_byte_addr[39:32] : dt_samp_byte_addr[39:32],
		dt_tex_sel_b[3] ? dt_tex_byte_addr[31:24] : dt_samp_byte_addr[31:24],
		dt_tex_sel_b[2] ? dt_tex_byte_addr[23:16] : dt_samp_byte_addr[23:16],
		dt_tex_sel_b[1] ? dt_tex_byte_addr[15:8]  : dt_samp_byte_addr[15:8],
		dt_tex_sel_b[0] ? dt_tex_byte_addr[7:0]   : dt_samp_byte_addr[7:0]
	};
	wire [2:0] dt_wr_cnt_next, dt_wr_cnt_next_b, dt_wr_cnt_next_c, dt_wr_cnt_next_cb;
	wire dt_wrc_co_un, dt_wrc_b_co_un, dt_wrc_c_co_un, dt_wrc_cb_co_un;
	am_add #(.W(3)) u_dt_wrc     (.a(dt_wr_cnt_u),    .b(3'd1), .ci(1'b0), .s(dt_wr_cnt_next),    .co(dt_wrc_co_un));
	am_add #(.W(3)) u_dt_wrc_b   (.a(dt_wr_cnt_u_b),  .b(3'd1), .ci(1'b0), .s(dt_wr_cnt_next_b),  .co(dt_wrc_b_co_un));
	am_add #(.W(3)) u_dt_wrc_c   (.a(dt_wr_cnt_uc),   .b(3'd1), .ci(1'b0), .s(dt_wr_cnt_next_c),  .co(dt_wrc_c_co_un));
	am_add #(.W(3)) u_dt_wrc_c_b (.a(dt_wr_cnt_uc_b), .b(3'd1), .ci(1'b0), .s(dt_wr_cnt_next_cb), .co(dt_wrc_cb_co_un));

	wire cache_req_valid, cache_req_ready;
	wire cache_req_write;
	wire [ADDR_W-LINE_SHIFT-1:0] cache_req_line;
	wire [LINE_BYTES-1:0] cache_req_be;
	wire [LINE_BYTES*8-1:0] cache_req_wdata;
	wire [7:0] cache_req_tag;

	wire [3:0] dt_req_act_g;
	wire [LINE_BYTES/2-1:0] dt_req_act_w;
	wire [1:0] dt_req_act_be, dt_req_act_l, dt_req_act_misc;
`ifdef SYNTH_KINTEX7
	genvar gdra;
	generate
	for (gdra = 0; gdra < 4; gdra = gdra + 1) begin : g_dra_g
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_drag (.O(dt_req_act_g[gdra]), .I0(dt_req_active));
	end
	for (gdra = 0; gdra < LINE_BYTES/2; gdra = gdra + 1) begin : g_dra_w
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_draw (.O(dt_req_act_w[gdra]), .I0(dt_req_act_g[gdra >> 3]));
	end
	for (gdra = 0; gdra < 2; gdra = gdra + 1) begin : g_dra_m
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_drabe (.O(dt_req_act_be[gdra]),   .I0(dt_req_act_g[gdra]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dral  (.O(dt_req_act_l[gdra]),    .I0(dt_req_act_g[2 + gdra]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dram  (.O(dt_req_act_misc[gdra]), .I0(dt_req_act_g[gdra]));
	end
	for (gdra = 0; gdra < LINE_BYTES/2; gdra = gdra + 1) begin : g_rwdata
		assign req_wdata[gdra*16 +: 16] = dt_req_act_w[gdra] ? 16'd0 : cache_req_wdata[gdra*16 +: 16];
	end
	for (gdra = 0; gdra < 2; gdra = gdra + 1) begin : g_rbe
		assign req_be[gdra*(LINE_BYTES/2) +: (LINE_BYTES/2)] = dt_req_act_be[gdra] ? {(LINE_BYTES/2){1'b0}} : cache_req_be[gdra*(LINE_BYTES/2) +: (LINE_BYTES/2)];
	end
	endgenerate
`else
	assign req_be    = dt_req_active ? {LINE_BYTES{1'b0}} : cache_req_be;
	assign req_wdata = dt_req_active ? {(LINE_BYTES*8){1'b0}} : cache_req_wdata;
	assign dt_req_act_l    = {2{dt_req_active}};
	assign dt_req_act_misc = {2{dt_req_active}};
`endif
	assign req_valid = dt_req_act_misc[0] ? 1'b1 : cache_req_valid;
	assign req_write = dt_req_act_misc[0] ? 1'b0 : cache_req_write;
	assign req_line[15:0] = dt_req_act_l[0] ? dt_cur_byte_addr[LINE_SHIFT +: 16] : cache_req_line[15:0];
	assign req_line[ADDR_W-LINE_SHIFT-1:16] = dt_req_act_l[1] ? dt_cur_byte_addr[ADDR_W-1:LINE_SHIFT+16] : cache_req_line[ADDR_W-LINE_SHIFT-1:16];
	assign req_tag   = dt_req_act_misc[1] ? ((dt_st == DT_TEX_REQ) ? 8'h80 : 8'h81) : cache_req_tag;
	assign cache_req_ready = req_ready && !dt_req_act_misc[1];

	reg        dt_st_we;
	reg [9:0]  dt_st_idx;
	reg [31:0] dt_st_wdata;

	wire addr_tx_valid = (dt_st == DT_ISSUE) ? 1'b1 : (!use_mem_desc && (dt_st == DT_IDLE) && tx_valid);
	wire addr_tx_ready;
	assign tx_ready = (dt_st == DT_IDLE) && (use_mem_desc ? 1'b1 : addr_tx_ready);

	wire [9:0] dt_slot0_base = dt_vs ? GHCI_S_TU_VS : {1'b0, GHCI_S_TU};
	wire [1:0] dt_dim = dt_tex_raw[201:200];
	wire       dt_arr = dt_tex_raw[213];
	wire [2:0] dt_img_type = (dt_dim == 2'd2) ? 3'd2 : (dt_dim == 2'd3) ? 3'd3 : (dt_arr ? 3'd1 : 3'd0);
	wire [3:0] dt_samples_log2 = (dt_tex_raw[199:192] == 8'd4) ? 4'd2 : (dt_tex_raw[199:192] == 8'd2) ? 4'd1 : 4'd0;
	wire [1:0] dt_samps_log2_ms_lo, dt_samps_log2_ms_hi;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dslms0l (.O(dt_samps_log2_ms_lo[0]), .I0(dt_samples_log2[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dslms1l (.O(dt_samps_log2_ms_lo[1]), .I0(dt_samples_log2[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dslms0h (.O(dt_samps_log2_ms_hi[0]), .I0(dt_samples_log2[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dslms1h (.O(dt_samps_log2_ms_hi[1]), .I0(dt_samples_log2[1]));
`else
	assign dt_samps_log2_ms_lo = dt_samples_log2[1:0];
	assign dt_samps_log2_ms_hi = dt_samples_log2[1:0];
`endif
	wire dt_tex_raw_208_b, dt_tex_raw_208_c, dt_tex_raw_208_d;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tr208b (.O(dt_tex_raw_208_b), .I0(dt_tex_raw[208]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tr208c (.O(dt_tex_raw_208_c), .I0(dt_tex_raw[208]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tr208d (.O(dt_tex_raw_208_d), .I0(dt_tex_raw[208]));
`else
	assign dt_tex_raw_208_b = dt_tex_raw[208];
	assign dt_tex_raw_208_c = dt_tex_raw[208];
	assign dt_tex_raw_208_d = dt_tex_raw[208];
`endif
	wire [31:0] dt_word_img = {dt_tex_raw[111:96], dt_samples_log2, dt_img_type, dt_tex_raw_208_c, 4'd0, dt_tex_raw[123:120]};
	wire [2:0] dt_swiz_r, dt_swiz_g, dt_swiz_b, dt_swiz_a;
	am_add #(.W(3)) u_dt_swr (.a(dt_tex_raw[226:224]), .b(3'd1), .ci(1'b0), .s(dt_swiz_r), .co());
	am_add #(.W(3)) u_dt_swg (.a(dt_tex_raw[229:227]), .b(3'd1), .ci(1'b0), .s(dt_swiz_g), .co());
	am_add #(.W(3)) u_dt_swb (.a(dt_tex_raw[232:230]), .b(3'd1), .ci(1'b0), .s(dt_swiz_b), .co());
	am_add #(.W(3)) u_dt_swa (.a(dt_tex_raw[235:233]), .b(3'd1), .ci(1'b0), .s(dt_swiz_a), .co());
	wire [31:0] dt_word_fmt = {11'd0, dt_swiz_a, dt_swiz_b, dt_swiz_g, dt_swiz_r, dt_tex_raw[210], dt_tex_raw[119:112]};
	wire [31:0] dt_word_row = {30'd0, dt_tex_raw[212:211]};
	wire [1:0] dt_wrap_u = dt_samp_raw[25:24];
	wire [1:0] dt_wrap_v = dt_samp_raw[33:32];
	wire [1:0] dt_wrap_w = dt_samp_raw[41:40];
	wire [2:0] dt_wrap_mce = {(dt_samp_raw[42:40] == 3'd4), (dt_samp_raw[34:32] == 3'd4), (dt_samp_raw[26:24] == 3'd4)};
	wire [12:0] dt_lod_bias = (dt_samp_raw[79:76] == 4'h0 || dt_samp_raw[79:76] == 4'hF) ?
	                          dt_samp_raw[76:64] : (dt_samp_raw[79] ? 13'h1000 : 13'h0FFF);
	wire [31:0] dt_word_samp = {
		dt_lod_bias, 2'd0, dt_samp_raw[120],
		{dt_samp_raw[105:104], 1'b0},
		dt_samp_raw[58:56], dt_samp_raw[48],
		dt_samp_raw[16], dt_samp_raw[0], dt_samp_raw[8],
		dt_wrap_w, dt_wrap_v, dt_wrap_u
	};
	wire [11:0] dt_max_lod_inv = {~dt_samp_raw[95:88], 4'hF};
	wire [31:0] dt_word_lod = {4'd0, dt_samp_raw[115:112], dt_max_lod_inv, dt_samp_raw[87:80], 1'b0, dt_wrap_mce};

	reg [3:0]  dt_mip_idx;
	reg [15:0] dt_mip_w, dt_mip_h;
	(* keep = "true", dont_touch = "true" *) reg [15:0] dt_mip_acc_lo, dt_mip_acc_hi;
	wire [31:0] dt_mip_acc = {dt_mip_acc_hi, dt_mip_acc_lo};
	wire [3:0] dt_mip_idx_p1;
	am_add #(.W(4)) u_dt_mip_idx_add (.a(dt_mip_idx), .b(4'd1), .ci(1'b0), .s(dt_mip_idx_p1), .co());

	`include "atg_fmt_info.vh"

	function dt_is_div3;
		input [15:0] v;
		reg [3:0] sum_pos, sum_neg;
		reg [3:0] diff;
		begin
			sum_pos = {3'd0, v[0]} + {3'd0, v[2]} + {3'd0, v[4]} + {3'd0, v[6]} +
			          {3'd0, v[8]} + {3'd0, v[10]} + {3'd0, v[12]} + {3'd0, v[14]};
			sum_neg = {3'd0, v[1]} + {3'd0, v[3]} + {3'd0, v[5]} + {3'd0, v[7]} +
			          {3'd0, v[9]} + {3'd0, v[11]} + {3'd0, v[13]} + {3'd0, v[15]};
			diff = (sum_pos >= sum_neg) ? (sum_pos - sum_neg) : (sum_neg - sum_pos);
			dt_is_div3 = (diff == 4'd0) || (diff == 4'd3) || (diff == 4'd6) || (diff == 4'd9);
		end
	endfunction

	reg [2:0] dt_ra_mask_r;
	always @(posedge clk) begin
		dt_ra_mask_r <= (dt_samples_log2 != 2'd0) || (dt_tex_raw[212:211] == 2'd1) ? 3'd1 :
		                (dt_tex_raw[212:211] == 2'd2) ? 3'd3 :
		                (dt_tex_raw[212:211] == 2'd3) ? 3'd7 : 3'd0;
	end
	wire [15:0] dt_ra_mask = {13'd0, dt_ra_mask_r};
	wire [15:0] dt_mip_w_ra_sum;
	am_add #(.W(16)) u_dt_mip_w_ra (.a(dt_mip_w), .b(dt_ra_mask), .ci(1'b0), .s(dt_mip_w_ra_sum), .co());
	wire [15:0] dt_mip_w_eff = dt_mip_w_ra_sum & ~dt_ra_mask;
	wire [15:0] dt_w_p3;
	am_add #(.W(16)) u_dt_wp3 (.a(dt_mip_w), .b(16'd3), .ci(1'b0), .s(dt_w_p3), .co());
	function [31:0] tu_fmt_row_bytes;
		input [7:0] fmt;
		input [15:0] w;
		input [13:0] wb;
		begin
			case (fmt)
			/* 1B: R8_* (0x10..0x13), S8 (0x73) */
			8'h10, 8'h11, 8'h12, 8'h13, 8'h73:
				tu_fmt_row_bytes = {16'd0, w};
			/* 2B: P16 (0x01..0x03), R8G8 (0x18..0x1B), R16 (0x30..0x34), D16 (0x70) */
			8'h01, 8'h02, 8'h03,
			8'h18, 8'h19, 8'h1A, 8'h1B,
			8'h30, 8'h31, 8'h32, 8'h33, 8'h34, 8'h70:
				tu_fmt_row_bytes = {15'd0, w, 1'b0};
			/* 8B: R16G16B16A16 (0x40..0x44), R32G32 (0x5A..0x5C), D32F_S8 (0x75) */
			8'h40, 8'h41, 8'h42, 8'h43, 8'h44,
			8'h5A, 8'h5B, 8'h5C, 8'h75:
				tu_fmt_row_bytes = {13'd0, w, 3'b0};
			/* 16B: R32G32B32A32 (0x6A..0x6C) */
			8'h6A, 8'h6B, 8'h6C:
				tu_fmt_row_bytes = {12'd0, w, 4'b0};
			/* 8B/4x4-block: BC1 (0x80..0x83), BC4 (0x88..0x89), ETC2_RGB/A1 (0x90..0x93), EAC_R11 (0x96..0x97) */
			8'h80, 8'h81, 8'h82, 8'h83, 8'h88, 8'h89,
			8'h90, 8'h91, 8'h92, 8'h93, 8'h96, 8'h97:
				tu_fmt_row_bytes = {15'd0, wb, 3'b0};
			/* 16B/4x4-block: BC2/BC3/BC5/BC6H/BC7 (0x84..0x87, 0x8A..0x8F), ETC2_RGBA (0x94..0x95), EAC_RG11 (0x98..0x99) */
			8'h84, 8'h85, 8'h86, 8'h87,
			8'h8A, 8'h8B, 8'h8C, 8'h8D, 8'h8E, 8'h8F,
			8'h94, 8'h95, 8'h98, 8'h99:
				tu_fmt_row_bytes = {14'd0, wb, 4'b0};
			/* 4B: P32 (0x04..0x07), RGBA8/BGRA8 (0x20..0x2C), R16G16 (0x38..0x3C), R32 (0x52..0x54), D24/D32F/D24S8 */
			default:
				tu_fmt_row_bytes = {14'd0, w, 2'd0};
			endcase
		end
	endfunction
	function [2:0] tu_fmt_row_cls;
		input [7:0] fmt;
		begin
			case (fmt)
			8'h10, 8'h11, 8'h12, 8'h13, 8'h73:
				tu_fmt_row_cls = 3'd0;
			8'h01, 8'h02, 8'h03,
			8'h18, 8'h19, 8'h1A, 8'h1B,
			8'h30, 8'h31, 8'h32, 8'h33, 8'h34, 8'h70:
				tu_fmt_row_cls = 3'd1;
			8'h40, 8'h41, 8'h42, 8'h43, 8'h44,
			8'h5A, 8'h5B, 8'h5C, 8'h75:
				tu_fmt_row_cls = 3'd3;
			8'h6A, 8'h6B, 8'h6C:
				tu_fmt_row_cls = 3'd4;
			8'h80, 8'h81, 8'h82, 8'h83, 8'h88, 8'h89,
			8'h90, 8'h91, 8'h92, 8'h93, 8'h96, 8'h97:
				tu_fmt_row_cls = 3'd5;
			8'h84, 8'h85, 8'h86, 8'h87,
			8'h8A, 8'h8B, 8'h8C, 8'h8D, 8'h8E, 8'h8F,
			8'h94, 8'h95, 8'h98, 8'h99:
				tu_fmt_row_cls = 3'd6;
			default:
				tu_fmt_row_cls = 3'd2;
			endcase
		end
	endfunction
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [2:0]  dt_mip_fmt_cls_r, dt_mip_fmt_cls_a2_r, dt_mip_fmt_cls_b_r;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [15:0] dt_mip_w_eff_r, dt_mip_w_eff_b_r;
	reg [31:0] dt_mip_row_raw_r;
	wire [31:0] dt_mip_row_raw;
	wire [31:0] dt_mip_row_raw_a = {
		(dt_mip_fmt_cls_a2_r == 3'd0) ? dt_mip_w_eff_r[15:8] :
		(dt_mip_fmt_cls_a2_r == 3'd1) ? dt_mip_w_eff_r[14:7] :
		(dt_mip_fmt_cls_a2_r == 3'd3) ? dt_mip_w_eff_r[12:5] :
		(dt_mip_fmt_cls_a2_r == 3'd4) ? dt_mip_w_eff_r[11:4] :
		(dt_mip_fmt_cls_a2_r == 3'd5) ? dt_mip_w_eff_r[14:7] :
		(dt_mip_fmt_cls_a2_r == 3'd6) ? dt_mip_w_eff_r[13:6] :
		                                dt_mip_w_eff_r[13:6],
		(dt_mip_fmt_cls_r == 3'd0) ? dt_mip_w_eff_r[7:0] :
		(dt_mip_fmt_cls_r == 3'd1) ? {dt_mip_w_eff_r[6:0], 1'b0} :
		(dt_mip_fmt_cls_r == 3'd3) ? {dt_mip_w_eff_r[4:0], 3'b0} :
		(dt_mip_fmt_cls_r == 3'd4) ? {dt_mip_w_eff_r[3:0], 4'b0} :
		(dt_mip_fmt_cls_r == 3'd5) ? {dt_mip_w_eff_r[6:2], 3'b0} :
		(dt_mip_fmt_cls_r == 3'd6) ? {dt_mip_w_eff_r[5:2], 4'b0} :
		                             {dt_mip_w_eff_r[5:0], 2'd0}
	};
	wire [31:0] dt_mip_row_raw_b =
		(dt_mip_fmt_cls_b_r == 3'd0) ? {16'd0, dt_mip_w_eff_b_r} :
		(dt_mip_fmt_cls_b_r == 3'd1) ? {15'd0, dt_mip_w_eff_b_r, 1'b0} :
		(dt_mip_fmt_cls_b_r == 3'd3) ? {13'd0, dt_mip_w_eff_b_r, 3'b0} :
		(dt_mip_fmt_cls_b_r == 3'd4) ? {12'd0, dt_mip_w_eff_b_r, 4'b0} :
		(dt_mip_fmt_cls_b_r == 3'd5) ? {15'd0, dt_mip_w_eff_b_r[15:2], 3'b0} :
		(dt_mip_fmt_cls_b_r == 3'd6) ? {14'd0, dt_mip_w_eff_b_r[15:2], 4'b0} :
		                               {14'd0, dt_mip_w_eff_b_r, 2'd0};
	assign dt_mip_row_raw = {dt_mip_row_raw_b[31:16], dt_mip_row_raw_a[15:0]};
	wire [15:0] dt_mip_row_raw_ms_lo = dt_mip_row_raw[15:0] << dt_samps_log2_ms_lo;
	wire [15:0] dt_mip_row_raw_ms_hi =
		(dt_samps_log2_ms_hi == 2'd0) ? dt_mip_row_raw[31:16] :
		(dt_samps_log2_ms_hi == 2'd1) ? dt_mip_row_raw[30:15] :
		(dt_samps_log2_ms_hi == 2'd2) ? dt_mip_row_raw[29:14] :
		                                dt_mip_row_raw[28:13];
	wire [31:0] dt_mip_row_raw_ms = {dt_mip_row_raw_ms_hi, dt_mip_row_raw_ms_lo};
	wire dt_mip_idx0_lo, dt_mip_idx0_hi;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dmid0l (.O(dt_mip_idx0_lo), .I0(dt_mip_idx == 4'd0));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dmid0h (.O(dt_mip_idx0_hi), .I0(dt_mip_idx == 4'd0));
`else
	assign dt_mip_idx0_lo = (dt_mip_idx == 4'd0);
	assign dt_mip_idx0_hi = (dt_mip_idx == 4'd0);
`endif
	wire [31:0] dt_mip_row_eff = {
		(dt_mip_idx0_hi && dt_tex_row_nz_b_r) ? dt_tex_raw[159:144] : dt_mip_row_raw_r[31:16],
		(dt_mip_idx0_lo && dt_tex_row_nz_r)   ? dt_tex_raw[143:128] : dt_mip_row_raw_r[15:0]
	};
	wire        dt_is_blk = (dt_tex_raw[119:112] >= 8'h80) && (dt_tex_raw[119:112] <= 8'h99);
	wire [15:0] dt_h_p3;
	am_add #(.W(16)) u_dt_hp3 (.a(dt_mip_h), .b(16'd3), .ci(1'b0), .s(dt_h_p3), .co());
	wire [15:0] dt_h_eff = dt_is_blk ? {2'd0, dt_h_p3[15:2]} : dt_mip_h;
	reg [31:0] dt_row_eff_r, dt_mip_plane_eff_r;
	reg [15:0] dt_h_eff_r;
	reg        dt_row_bad_r;
	wire [47:0] dt_slice_calc;
	am_mul #(.AW(32), .BW(16), .LAT(2)) u_dt_slice_mul (
		.clk(clk), .en(1'b1), .a(dt_row_eff_r), .b(dt_h_eff_r), .p(dt_slice_calc)
	);
	wire [31:0] dt_mip_plane_64;
	am_add #(.W(32)) u_dt_mip_r64 (.a(dt_slice_calc[31:0]), .b(32'd63), .ci(1'b0), .s(dt_mip_plane_64), .co());
	wire [31:0] dt_mip_plane_eff = {
		!dt_tex_raw_208_d ? dt_mip_plane_64[31:16] : dt_slice_calc[31:16],
		!dt_tex_raw_208_b ? {dt_mip_plane_64[15:6], 6'd0} : dt_slice_calc[15:0]
	};
	wire [31:0] dt_mip_acc_next;
	am_add #(.W(32)) u_dt_mip_acc (.a(dt_mip_acc), .b(dt_mip_plane_eff_r), .ci(1'b0), .s(dt_mip_acc_next), .co());
	wire [31:0] dt_slice_cmp_d;
	wire        dt_slice_ge_acc;
	reg         dt_chk_sl_nz_r;
	reg         dt_mip_fault_r, dt_row_fault_r;
	am_add #(.W(32)) u_dt_slice_cmp (.a(dt_tex_raw[191:160]), .b(~dt_mip_acc), .ci(1'b1), .s(dt_slice_cmp_d), .co(dt_slice_ge_acc));
	wire        dt_slice_lt_acc = !dt_slice_ge_acc;
	wire [31:0] dt_slice_pitch = {dt_tex_sl_nz_b_r ? dt_tex_raw[191:176] : dt_mip_acc[31:16], dt_tex_sl_nz_r ? dt_tex_raw[175:160] : dt_mip_acc[15:0]};

	wire [1:0] dt_tex_wr_g, dt_samp_wr_g;
	wire [7:0] dt_tex_wr_b, dt_samp_wr_b;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [3:0] dt_tex_wr_cnt_r;
	wire [1:0] dt_samp_wr_cnt_b;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dtwg0 (.O(dt_tex_wr_g[0]),   .I0(dt_st == DT_TEX_WR));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dtwg1 (.O(dt_tex_wr_g[1]),   .I0(dt_st == DT_TEX_WR));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dswg0 (.O(dt_samp_wr_g[0]),  .I0(dt_st == DT_SAMP_WR));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dswg1 (.O(dt_samp_wr_g[1]),  .I0(dt_st == DT_SAMP_WR));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dswcb0 (.O(dt_samp_wr_cnt_b[0]), .I0(dt_st == DT_SAMP_WR));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dswcb1 (.O(dt_samp_wr_cnt_b[1]), .I0(dt_st == DT_SAMP_WR));
	genvar gdtwb;
	generate
	for (gdtwb = 0; gdtwb < 8; gdtwb = gdtwb + 1) begin : g_dtwr_b
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dtwb (.O(dt_tex_wr_b[gdtwb]),  .I0(dt_tex_wr_g[gdtwb >> 2]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dswb (.O(dt_samp_wr_b[gdtwb]), .I0(dt_samp_wr_g[gdtwb >> 2]));
	end
	endgenerate
`else
	assign dt_tex_wr_g      = {2{dt_st == DT_TEX_WR}};
	assign dt_samp_wr_g     = {2{dt_st == DT_SAMP_WR}};
	assign dt_samp_wr_cnt_b = {2{dt_st == DT_SAMP_WR}};
	assign dt_tex_wr_b      = {8{dt_st == DT_TEX_WR}};
	assign dt_samp_wr_b     = {8{dt_st == DT_SAMP_WR}};
`endif
	always @(*) begin
		dt_st_we = 1'b0;
		dt_st_idx = 10'd0;
		dt_st_wdata = 32'd0;
		if (dt_tex_wr_b[0]) begin
			dt_st_we = 1'b1;
			case (dt_wr_cnt_c)
			3'd0: dt_st_idx = {dt_slot0_base[9:4], 4'd0};
			3'd1: dt_st_idx = {dt_slot0_base[9:4], 4'd1};
			3'd2: dt_st_idx = {dt_slot0_base[9:4], 4'd2};
			3'd3: dt_st_idx = {dt_slot0_base[9:4], 4'd3};
			3'd4: dt_st_idx = {dt_slot0_base[9:4], 4'd6};
			3'd5: dt_st_idx = {dt_slot0_base[9:4], 4'd7};
			default: dt_st_idx = {dt_slot0_base[9:4], GHCI_TEX_BASE_HI};
			endcase
		end else if (dt_samp_wr_b[0]) begin
			dt_st_we = 1'b1;
			dt_st_idx = (dt_wr_cnt_c == 3'd0) ? {dt_slot0_base[9:4], 4'd4} : {dt_slot0_base[9:4], 4'd5};
		end
		if (dt_tex_wr_b[1]) begin
			case (dt_wr_cnt_b)
			3'd0: dt_st_wdata[3:0] = dt_tex_raw[3:0];
			3'd1: dt_st_wdata[3:0] = dt_tex_raw[67:64];
			3'd2: dt_st_wdata[3:0] = dt_word_img[3:0];
			3'd3: dt_st_wdata[3:0] = dt_slice_pitch[3:0];
			3'd4: dt_st_wdata[3:0] = dt_word_fmt[3:0];
			3'd5: dt_st_wdata[3:0] = dt_word_row[3:0];
			default: dt_st_wdata[3:0] = dt_tex_raw[35:32];
			endcase
		end else if (dt_samp_wr_b[1]) begin
			dt_st_wdata[3:0] = (dt_wr_cnt_b == 3'd0) ? dt_word_samp[3:0] : dt_word_lod[3:0];
		end
		if (dt_tex_wr_b[2]) begin
			case (dt_wr_cnt_b1)
			3'd0: dt_st_wdata[7:4] = dt_tex_raw[7:4];
			3'd1: dt_st_wdata[7:4] = dt_tex_raw[71:68];
			3'd2: dt_st_wdata[7:4] = dt_word_img[7:4];
			3'd3: dt_st_wdata[7:4] = dt_slice_pitch[7:4];
			3'd4: dt_st_wdata[7:4] = dt_word_fmt[7:4];
			3'd5: dt_st_wdata[7:4] = dt_word_row[7:4];
			default: dt_st_wdata[7:4] = dt_tex_raw[39:36];
			endcase
		end else if (dt_samp_wr_b[2]) begin
			dt_st_wdata[7:4] = (dt_wr_cnt_b1 == 3'd0) ? dt_word_samp[7:4] : dt_word_lod[7:4];
		end
		if (dt_tex_wr_b[3]) begin
			case (dt_wr_cnt_b2)
			3'd0: dt_st_wdata[11:8] = dt_tex_raw[11:8];
			3'd1: dt_st_wdata[11:8] = dt_tex_raw[75:72];
			3'd2: dt_st_wdata[11:8] = dt_word_img[11:8];
			3'd3: dt_st_wdata[11:8] = dt_slice_pitch[11:8];
			3'd4: dt_st_wdata[11:8] = dt_word_fmt[11:8];
			3'd5: dt_st_wdata[11:8] = dt_word_row[11:8];
			default: dt_st_wdata[11:8] = dt_tex_raw[43:40];
			endcase
		end else if (dt_samp_wr_b[3]) begin
			dt_st_wdata[11:8] = (dt_wr_cnt_b2 == 3'd0) ? dt_word_samp[11:8] : dt_word_lod[11:8];
		end
		if (dt_tex_wr_b[7]) begin
			case (dt_wr_cnt_b3)
			3'd0: dt_st_wdata[15:12] = dt_tex_raw[15:12];
			3'd1: dt_st_wdata[15:12] = dt_tex_raw[79:76];
			3'd2: dt_st_wdata[15:12] = dt_word_img[15:12];
			3'd3: dt_st_wdata[15:12] = dt_slice_pitch[15:12];
			3'd4: dt_st_wdata[15:12] = dt_word_fmt[15:12];
			3'd5: dt_st_wdata[15:12] = dt_word_row[15:12];
			default: dt_st_wdata[15:12] = dt_tex_raw[47:44];
			endcase
		end else if (dt_samp_wr_b[7]) begin
			dt_st_wdata[15:12] = (dt_wr_cnt_b3 == 3'd0) ? dt_word_samp[15:12] : dt_word_lod[15:12];
		end
		if (dt_tex_wr_b[4]) begin
			case (dt_wr_cnt_d)
			3'd0: dt_st_wdata[19:16] = dt_tex_raw[19:16];
			3'd1: dt_st_wdata[19:16] = dt_tex_raw[83:80];
			3'd2: dt_st_wdata[19:16] = dt_word_img[19:16];
			3'd3: dt_st_wdata[19:16] = dt_slice_pitch[19:16];
			3'd4: dt_st_wdata[19:16] = dt_word_fmt[19:16];
			3'd5: dt_st_wdata[19:16] = dt_word_row[19:16];
			default: dt_st_wdata[19:16] = dt_tex_raw[51:48];
			endcase
		end else if (dt_samp_wr_b[4]) begin
			dt_st_wdata[19:16] = (dt_wr_cnt_d == 3'd0) ? dt_word_samp[19:16] : dt_word_lod[19:16];
		end
		if (dt_tex_wr_b[6]) begin
			case (dt_wr_cnt_d1)
			3'd0: dt_st_wdata[23:20] = dt_tex_raw[23:20];
			3'd1: dt_st_wdata[23:20] = dt_tex_raw[87:84];
			3'd2: dt_st_wdata[23:20] = dt_word_img[23:20];
			3'd3: dt_st_wdata[23:20] = dt_slice_pitch[23:20];
			3'd4: dt_st_wdata[23:20] = dt_word_fmt[23:20];
			3'd5: dt_st_wdata[23:20] = dt_word_row[23:20];
			default: dt_st_wdata[23:20] = dt_tex_raw[55:52];
			endcase
		end else if (dt_samp_wr_b[6]) begin
			dt_st_wdata[23:20] = (dt_wr_cnt_d1 == 3'd0) ? dt_word_samp[23:20] : dt_word_lod[23:20];
		end
		if (dt_tex_wr_b[5]) begin
			case (dt_wr_cnt_d2)
			3'd0: dt_st_wdata[27:24] = dt_tex_raw[27:24];
			3'd1: dt_st_wdata[27:24] = dt_tex_raw[91:88];
			3'd2: dt_st_wdata[27:24] = dt_word_img[27:24];
			3'd3: dt_st_wdata[27:24] = dt_slice_pitch[27:24];
			3'd4: dt_st_wdata[27:24] = dt_word_fmt[27:24];
			3'd5: dt_st_wdata[27:24] = dt_word_row[27:24];
			default: dt_st_wdata[27:24] = dt_tex_raw[59:56];
			endcase
			case (dt_wr_cnt_d3)
			3'd0: dt_st_wdata[31:28] = dt_tex_raw[31:28];
			3'd1: dt_st_wdata[31:28] = dt_tex_raw[95:92];
			3'd2: dt_st_wdata[31:28] = dt_word_img[31:28];
			3'd3: dt_st_wdata[31:28] = dt_slice_pitch[31:28];
			3'd4: dt_st_wdata[31:28] = dt_word_fmt[31:28];
			3'd5: dt_st_wdata[31:28] = dt_word_row[31:28];
			default: dt_st_wdata[31:28] = dt_tex_raw[63:60];
			endcase
		end else if (dt_samp_wr_b[5]) begin
			dt_st_wdata[27:24] = (dt_wr_cnt_d2 == 3'd0) ? dt_word_samp[27:24] : dt_word_lod[27:24];
			dt_st_wdata[31:28] = (dt_wr_cnt_d3 == 3'd0) ? dt_word_samp[31:28] : dt_word_lod[31:28];
		end
	end

	reg        dt_st_we_r;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [3:0] dt_st_we_b_r;
	reg [9:0]  dt_st_idx_r;
	reg [31:0] dt_st_wdata_r;
`ifdef SYNTH_KINTEX7
	wire rst_inv_tu_dt, rst_inv_tu_bc;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_ritudt (.I0(rst_n), .O(rst_inv_tu_dt));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_ritubc (.I0(rst_n), .O(rst_inv_tu_bc));
`else
	wire rst_inv_tu_dt = !rst_n;
	wire rst_inv_tu_bc = !rst_n;
`endif
	always @(posedge clk or posedge rst_inv_tu_dt) begin
		if (rst_inv_tu_dt) begin
			dt_st_we_r    <= 1'b0;
			dt_st_we_b_r  <= 4'd0;
			dt_st_idx_r   <= 10'd0;
			dt_st_wdata_r <= 32'd0;
		end else begin
			dt_st_we_r    <= dt_st_we;
			dt_st_we_b_r  <= {4{dt_st_we}};
			dt_st_idx_r   <= dt_st_idx;
			dt_st_wdata_r <= dt_st_wdata;
		end
	end

`ifdef SYNTH_KINTEX7
	wire [63:0] desc_bind_va_t0, desc_bind_va_t1, desc_bind_va_s0, desc_bind_va_s1;
	wire [15:0] desc_bind_size_t0, desc_bind_size_t1, desc_bind_size_s0, desc_bind_size_s1;
	wire [31:0] st_wdata_bc0, st_wdata_bc1, st_wdata_bc2, st_wdata_bc3;
	wire [31:0] st_wdata_bc4, st_wdata_bc5, st_wdata_bc6, st_wdata_bc7;
	wire [5:0]  st_wdata_bc0_idx, st_wdata_bc0_idx_b, st_wdata_bc4_idx, st_wdata_bc4_idx_b;
	genvar g_dbv;
	generate
	for (g_dbv = 0; g_dbv < 64; g_dbv = g_dbv + 1) begin : g_dbv_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbvt0 (.I0(desc_bind_va[g_dbv]), .O(desc_bind_va_t0[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbvt1 (.I0(desc_bind_va[g_dbv]), .O(desc_bind_va_t1[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbvs0 (.I0(desc_bind_va[g_dbv]), .O(desc_bind_va_s0[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbvs1 (.I0(desc_bind_va[g_dbv]), .O(desc_bind_va_s1[g_dbv]));
	end
	for (g_dbv = 0; g_dbv < 16; g_dbv = g_dbv + 1) begin : g_dbs_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbst0 (.I0(desc_bind_size[g_dbv]), .O(desc_bind_size_t0[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbst1 (.I0(desc_bind_size[g_dbv]), .O(desc_bind_size_t1[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbss0 (.I0(desc_bind_size[g_dbv]), .O(desc_bind_size_s0[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbss1 (.I0(desc_bind_size[g_dbv]), .O(desc_bind_size_s1[g_dbv]));
	end
	for (g_dbv = 0; g_dbv < 32; g_dbv = g_dbv + 1) begin : g_bcw_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw0 (.I0(st_wdata[g_dbv]), .O(st_wdata_bc0[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw1 (.I0(st_wdata[g_dbv]), .O(st_wdata_bc1[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw2 (.I0(st_wdata[g_dbv]), .O(st_wdata_bc2[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw3 (.I0(st_wdata[g_dbv]), .O(st_wdata_bc3[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw4 (.I0(st_wdata[g_dbv]), .O(st_wdata_bc4[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw5 (.I0(st_wdata[g_dbv]), .O(st_wdata_bc5[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw6 (.I0(st_wdata[g_dbv]), .O(st_wdata_bc6[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw7 (.I0(st_wdata[g_dbv]), .O(st_wdata_bc7[g_dbv]));
	end
	for (g_dbv = 0; g_dbv < 6; g_dbv = g_dbv + 1) begin : g_bcw_idx_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw0_idx   (.I0(st_wdata[g_dbv]), .O(st_wdata_bc0_idx[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw0_idx_b (.I0(st_wdata[g_dbv]), .O(st_wdata_bc0_idx_b[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw4_idx   (.I0(st_wdata[g_dbv]), .O(st_wdata_bc4_idx[g_dbv]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcw4_idx_b (.I0(st_wdata[g_dbv]), .O(st_wdata_bc4_idx_b[g_dbv]));
	end
	endgenerate
`else
	wire [63:0] desc_bind_va_t0 = desc_bind_va;
	wire [63:0] desc_bind_va_t1 = desc_bind_va;
	wire [63:0] desc_bind_va_s0 = desc_bind_va;
	wire [63:0] desc_bind_va_s1 = desc_bind_va;
	wire [15:0] desc_bind_size_t0 = desc_bind_size;
	wire [15:0] desc_bind_size_t1 = desc_bind_size;
	wire [15:0] desc_bind_size_s0 = desc_bind_size;
	wire [15:0] desc_bind_size_s1 = desc_bind_size;
	wire [31:0] st_wdata_bc0 = st_wdata;
	wire [31:0] st_wdata_bc1 = st_wdata;
	wire [31:0] st_wdata_bc2 = st_wdata;
	wire [31:0] st_wdata_bc3 = st_wdata;
	wire [31:0] st_wdata_bc4 = st_wdata;
	wire [31:0] st_wdata_bc5 = st_wdata;
	wire [31:0] st_wdata_bc6 = st_wdata;
	wire [31:0] st_wdata_bc7 = st_wdata;
	wire [5:0]  st_wdata_bc0_idx = st_wdata[5:0];
	wire [5:0]  st_wdata_bc0_idx_b = st_wdata[5:0];
	wire [5:0]  st_wdata_bc4_idx = st_wdata[5:0];
	wire [5:0]  st_wdata_bc4_idx_b = st_wdata[5:0];
`endif

	integer dt_bp, dt_s;
	reg [31:0] bcol_tbl [0:63];
	reg [5:0]  bcol_widx;
	wire [5:0] bcol_widx_p1_a, bcol_widx_p1_a2, bcol_widx_p1_b, bcol_widx_p1_c, bcol_widx_p1_c2, bcol_widx_p1_d, bcol_widx_p1_d2;
	wire bcol_co_a, bcol_co_a2, bcol_co_b, bcol_co_c, bcol_co_c2, bcol_co_d, bcol_co_d2;
	am_add #(.W(6)) u_bcol_widx_add_a  (.a(bcol_widx_add_a_r),  .b(6'd1), .ci(1'b0), .s(bcol_widx_p1_a),  .co(bcol_co_a));
	am_add #(.W(6)) u_bcol_widx_add_a2 (.a(bcol_widx_add_a2_r), .b(6'd1), .ci(1'b0), .s(bcol_widx_p1_a2), .co(bcol_co_a2));
	am_add #(.W(6)) u_bcol_widx_add_b  (.a(bcol_widx_add_b_r),  .b(6'd1), .ci(1'b0), .s(bcol_widx_p1_b),  .co(bcol_co_b));
	am_add #(.W(6)) u_bcol_widx_add_c  (.a(bcol_widx_add_c_r),  .b(6'd1), .ci(1'b0), .s(bcol_widx_p1_c),  .co(bcol_co_c));
	am_add #(.W(6)) u_bcol_widx_add_c2 (.a(bcol_widx_add_c2_r), .b(6'd1), .ci(1'b0), .s(bcol_widx_p1_c2), .co(bcol_co_c2));
	am_add #(.W(6)) u_bcol_widx_add_d  (.a(bcol_widx_add_d_r),  .b(6'd1), .ci(1'b0), .s(bcol_widx_p1_d),  .co(bcol_co_d));
	am_add #(.W(6)) u_bcol_widx_add_d2 (.a(bcol_widx_add_d2_r), .b(6'd1), .ci(1'b0), .s(bcol_widx_p1_d2), .co(bcol_co_d2));

	wire bcol_we_w     = st_we && (st_idx == {1'b0, GHCI_S_BORDER_DATA});
	wire bcol_idx_we_w = st_we && (st_idx == {1'b0, GHCI_S_BORDER_IDX});
	wire bcol_we_w_lo, bcol_we_w_lo2, bcol_we_w_hi;
	wire bcol_we_lo0, bcol_we_lo0_b, bcol_we_lo0_c, bcol_we_lo0_d, bcol_we_lo0_e, bcol_we_lo1, bcol_we_lo1_b, bcol_we_lo1_c, bcol_we_lo1_d, bcol_we_lo1_e, bcol_we_lo2, bcol_we_lo2_b, bcol_we_lo2_c, bcol_we_lo2_d, bcol_we_lo3, bcol_we_lo3_b, bcol_we_lo3_c, bcol_we_lo3_d, bcol_we_lo3_e;
	wire bcol_we_lo_0, bcol_we_lo_0b, bcol_we_lo_1, bcol_we_lo_1b, bcol_we_lo_2, bcol_we_lo_3, bcol_we_lo_3b;
	wire bcol_we_hi_0, bcol_we_hi_0b, bcol_we_hi_1, bcol_we_hi_1b, bcol_we_hi_2, bcol_we_hi_2b, bcol_we_hi_3, bcol_we_hi_3b;
	wire bcol_idx_we_w2;
	wire bcol_idx_we0, bcol_idx_we0_b, bcol_idx_we1, bcol_idx_we2, bcol_idx_we2_b, bcol_idx_we2_c, bcol_idx_we3, bcol_idx_we4, bcol_idx_we4_b, bcol_idx_we4_c, bcol_idx_we4_d, bcol_idx_we5, bcol_idx_we5_b, bcol_idx_we5_c, bcol_idx_we6, bcol_idx_we6_b, bcol_idx_we7, bcol_idx_we7_b, bcol_idx_we7_c;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwew_lo (.O(bcol_we_w_lo),  .I0(bcol_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwew_lo2(.O(bcol_we_w_lo2), .I0(bcol_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwew_hi (.O(bcol_we_w_hi),  .I0(bcol_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel0  (.O(bcol_we_lo0),   .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel0b (.O(bcol_we_lo0_b), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel0c (.O(bcol_we_lo0_c), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel0d (.O(bcol_we_lo0_d), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel0e (.O(bcol_we_lo0_e), .I0(bcol_we_w_lo2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel1  (.O(bcol_we_lo1),   .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel1b (.O(bcol_we_lo1_b), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel1c (.O(bcol_we_lo1_c), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel1d (.O(bcol_we_lo1_d), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel1e (.O(bcol_we_lo1_e), .I0(bcol_we_w_lo2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel2  (.O(bcol_we_lo2),   .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel2b (.O(bcol_we_lo2_b), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel2c (.O(bcol_we_lo2_c), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel2d (.O(bcol_we_lo2_d), .I0(bcol_we_w_lo2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel3  (.O(bcol_we_lo3),   .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel3b (.O(bcol_we_lo3_b), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel3c (.O(bcol_we_lo3_c), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel3d (.O(bcol_we_lo3_d), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel3e (.O(bcol_we_lo3_e), .I0(bcol_we_w_lo2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel_0 (.O(bcol_we_lo_0),  .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel_0b(.O(bcol_we_lo_0b), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel_1  (.O(bcol_we_lo_1),  .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel_1b (.O(bcol_we_lo_1b), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel_2 (.O(bcol_we_lo_2),  .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel_3 (.O(bcol_we_lo_3),  .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcwel_3b(.O(bcol_we_lo_3b), .I0(bcol_we_w_lo));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcweh_0 (.O(bcol_we_hi_0),  .I0(bcol_we_w_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcweh_0b(.O(bcol_we_hi_0b), .I0(bcol_we_w_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcweh_1 (.O(bcol_we_hi_1),  .I0(bcol_we_w_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcweh_1b(.O(bcol_we_hi_1b), .I0(bcol_we_w_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcweh_2 (.O(bcol_we_hi_2),  .I0(bcol_we_w_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcweh_2b(.O(bcol_we_hi_2b), .I0(bcol_we_w_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcweh_3 (.O(bcol_we_hi_3),  .I0(bcol_we_w_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bcweh_3b(.O(bcol_we_hi_3b), .I0(bcol_we_w_hi));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe0  (.O(bcol_idx_we0),  .I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe0_b(.O(bcol_idx_we0_b),.I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe1  (.O(bcol_idx_we1),  .I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe2   (.O(bcol_idx_we2),   .I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe2b  (.O(bcol_idx_we2_b), .I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe3  (.O(bcol_idx_we3),  .I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe4  (.O(bcol_idx_we4),  .I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe4b (.O(bcol_idx_we4_b),.I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe4c (.O(bcol_idx_we4_c),.I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe5  (.O(bcol_idx_we5),  .I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe5b (.O(bcol_idx_we5_b),.I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe6  (.O(bcol_idx_we6),  .I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe7  (.O(bcol_idx_we7),  .I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe7b (.O(bcol_idx_we7_b),.I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe_w2(.O(bcol_idx_we_w2), .I0(bcol_idx_we_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe2c (.O(bcol_idx_we2_c), .I0(bcol_idx_we_w2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe4d (.O(bcol_idx_we4_d), .I0(bcol_idx_we_w2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe5c (.O(bcol_idx_we5_c), .I0(bcol_idx_we_w2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe6b (.O(bcol_idx_we6_b), .I0(bcol_idx_we_w2));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bciwe7c (.O(bcol_idx_we7_c), .I0(bcol_idx_we_w2));
`else
	assign bcol_we_w_lo = bcol_we_w; assign bcol_we_w_lo2 = bcol_we_w; assign bcol_we_w_hi = bcol_we_w;
	assign bcol_we_lo0 = bcol_we_w; assign bcol_we_lo0_b = bcol_we_w; assign bcol_we_lo0_c = bcol_we_w; assign bcol_we_lo0_d = bcol_we_w; assign bcol_we_lo0_e = bcol_we_w;
	assign bcol_we_lo1 = bcol_we_w; assign bcol_we_lo1_b = bcol_we_w; assign bcol_we_lo1_c = bcol_we_w; assign bcol_we_lo1_d = bcol_we_w; assign bcol_we_lo1_e = bcol_we_w;
	assign bcol_we_lo2 = bcol_we_w; assign bcol_we_lo2_b = bcol_we_w; assign bcol_we_lo2_c = bcol_we_w; assign bcol_we_lo2_d = bcol_we_w;
	assign bcol_we_lo3 = bcol_we_w; assign bcol_we_lo3_b = bcol_we_w; assign bcol_we_lo3_c = bcol_we_w; assign bcol_we_lo3_d = bcol_we_w; assign bcol_we_lo3_e = bcol_we_w;
	assign bcol_we_lo_0 = bcol_we_w; assign bcol_we_lo_0b = bcol_we_w; assign bcol_we_lo_1 = bcol_we_w; assign bcol_we_lo_1b = bcol_we_w; assign bcol_we_lo_2 = bcol_we_w; assign bcol_we_lo_3 = bcol_we_w; assign bcol_we_lo_3b = bcol_we_w;
	assign bcol_we_hi_0 = bcol_we_w; assign bcol_we_hi_0b = bcol_we_w; assign bcol_we_hi_1 = bcol_we_w; assign bcol_we_hi_1b = bcol_we_w; assign bcol_we_hi_2 = bcol_we_w; assign bcol_we_hi_2b = bcol_we_w; assign bcol_we_hi_3 = bcol_we_w; assign bcol_we_hi_3b = bcol_we_w;
	assign bcol_idx_we_w2 = bcol_idx_we_w;
	assign bcol_idx_we0 = bcol_idx_we_w; assign bcol_idx_we0_b = bcol_idx_we_w; assign bcol_idx_we1 = bcol_idx_we_w; assign bcol_idx_we2 = bcol_idx_we_w; assign bcol_idx_we2_b = bcol_idx_we_w; assign bcol_idx_we2_c = bcol_idx_we_w; assign bcol_idx_we3 = bcol_idx_we_w;
	assign bcol_idx_we4 = bcol_idx_we_w; assign bcol_idx_we4_b = bcol_idx_we_w; assign bcol_idx_we4_c = bcol_idx_we_w; assign bcol_idx_we4_d = bcol_idx_we_w; assign bcol_idx_we5 = bcol_idx_we_w; assign bcol_idx_we5_b = bcol_idx_we_w; assign bcol_idx_we5_c = bcol_idx_we_w; assign bcol_idx_we6 = bcol_idx_we_w; assign bcol_idx_we6_b = bcol_idx_we_w; assign bcol_idx_we7 = bcol_idx_we_w; assign bcol_idx_we7_b = bcol_idx_we_w; assign bcol_idx_we7_c = bcol_idx_we_w;
`endif
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [5:0] bcol_widx_0a, bcol_widx_0b, bcol_widx_0c, bcol_widx_b, bcol_widx_b_0b, bcol_widx_c, bcol_widx_c_0b, bcol_widx_d, bcol_widx_d_0b, bcol_widx_hi, bcol_widx_hi_0a, bcol_widx_hi_0b, bcol_widx_hi_b, bcol_widx_hi_b_0b, bcol_widx_hi_c, bcol_widx_hi_c_0b, bcol_widx_hi_d, bcol_widx_hi_d_0b;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [5:0] bcol_widx_2, bcol_widx_2_0a, bcol_widx_2_0b, bcol_widx_b_2, bcol_widx_b_2_0b, bcol_widx_c_2, bcol_widx_c_2_0b, bcol_widx_d_2, bcol_widx_d_2_0b, bcol_widx_hi_2, bcol_widx_hi_2_0b, bcol_widx_hi_b_2, bcol_widx_hi_b_2_0b, bcol_widx_hi_c_2, bcol_widx_hi_c_2_0b, bcol_widx_hi_d_2, bcol_widx_hi_d_2_0a, bcol_widx_hi_d_2_0b, bcol_widx_add_a_r, bcol_widx_add_a2_r, bcol_widx_add_b_r, bcol_widx_add_c_r, bcol_widx_add_c2_r, bcol_widx_add_d_r, bcol_widx_add_d2_r;
	wire tva_en0, tva_en1, tva_en2, tva_en3;
	wire sva_en0, sva_en1, sva_en2, sva_en3;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT2 #(.INIT(4'h4)) u_tvae0 (.O(tva_en0), .I0(desc_bind_valid), .I1(desc_bind_kind));
	(* keep = "true", dont_touch = "true" *) LUT2 #(.INIT(4'h4)) u_tvae1 (.O(tva_en1), .I0(desc_bind_valid), .I1(desc_bind_kind));
	(* keep = "true", dont_touch = "true" *) LUT2 #(.INIT(4'h4)) u_tvae2 (.O(tva_en2), .I0(desc_bind_valid), .I1(desc_bind_kind));
	(* keep = "true", dont_touch = "true" *) LUT2 #(.INIT(4'h4)) u_tvae3 (.O(tva_en3), .I0(desc_bind_valid), .I1(desc_bind_kind));
	(* keep = "true", dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_svae0 (.O(sva_en0), .I0(desc_bind_valid), .I1(desc_bind_kind));
	(* keep = "true", dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_svae1 (.O(sva_en1), .I0(desc_bind_valid), .I1(desc_bind_kind));
	(* keep = "true", dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_svae2 (.O(sva_en2), .I0(desc_bind_valid), .I1(desc_bind_kind));
	(* keep = "true", dont_touch = "true" *) LUT2 #(.INIT(4'h8)) u_svae3 (.O(sva_en3), .I0(desc_bind_valid), .I1(desc_bind_kind));
`else
	assign tva_en0 = desc_bind_valid && !desc_bind_kind;
	assign tva_en1 = desc_bind_valid && !desc_bind_kind;
	assign tva_en2 = desc_bind_valid && !desc_bind_kind;
	assign tva_en3 = desc_bind_valid && !desc_bind_kind;
	assign sva_en0 = desc_bind_valid && desc_bind_kind;
	assign sva_en1 = desc_bind_valid && desc_bind_kind;
	assign sva_en2 = desc_bind_valid && desc_bind_kind;
	assign sva_en3 = desc_bind_valid && desc_bind_kind;
`endif

	always @(posedge clk or posedge rst_inv_tu_bc) begin
		if (rst_inv_tu_bc) begin : g_bcol_rst
			integer bi;
			bcol_widx <= 6'd0;
			bcol_widx_0a <= 6'd0;
			bcol_widx_0b <= 6'd0;
			bcol_widx_0c <= 6'd0;
			bcol_widx_b <= 6'd0; bcol_widx_b_0b <= 6'd0;
			bcol_widx_c <= 6'd0;
			bcol_widx_c_0b <= 6'd0;
			bcol_widx_d <= 6'd0; bcol_widx_d_0b <= 6'd0;
			bcol_widx_hi <= 6'd0;
			bcol_widx_hi_0a <= 6'd0;
			bcol_widx_hi_0b <= 6'd0;
			bcol_widx_hi_b <= 6'd0; bcol_widx_hi_b_0b <= 6'd0;
			bcol_widx_hi_c <= 6'd0;
			bcol_widx_hi_c_0b <= 6'd0;
			bcol_widx_hi_d <= 6'd0; bcol_widx_hi_d_0b <= 6'd0;
			bcol_widx_add_a_r <= 6'd0;
			bcol_widx_add_a2_r <= 6'd0;
			bcol_widx_add_b_r <= 6'd0;
			bcol_widx_add_c_r <= 6'd0; bcol_widx_add_c2_r <= 6'd0;
			bcol_widx_add_d_r <= 6'd0; bcol_widx_add_d2_r <= 6'd0;
			bcol_widx_2 <= 6'd0;
			bcol_widx_2_0a <= 6'd0;
			bcol_widx_2_0b <= 6'd0;
			bcol_widx_b_2 <= 6'd0; bcol_widx_b_2_0b <= 6'd0;
			bcol_widx_c_2 <= 6'd0; bcol_widx_c_2_0b <= 6'd0;
			bcol_widx_d_2 <= 6'd0;
			bcol_widx_d_2_0b <= 6'd0;
			bcol_widx_hi_2 <= 6'd0;
			bcol_widx_hi_2_0b <= 6'd0;
			bcol_widx_hi_b_2 <= 6'd0;
			bcol_widx_hi_b_2_0b <= 6'd0;
			bcol_widx_hi_c_2 <= 6'd0; bcol_widx_hi_c_2_0b <= 6'd0;
			bcol_widx_hi_d_2 <= 6'd0;
			bcol_widx_hi_d_2_0a <= 6'd0;
			bcol_widx_hi_d_2_0b <= 6'd0;
			for (bi = 0; bi < 64; bi = bi + 1)
				bcol_tbl[bi] <= 32'd0;
		end else begin
			if (bcol_idx_we0) begin
				bcol_widx <= st_wdata_bc0_idx;
				bcol_widx_0a <= st_wdata_bc0_idx;
			end else if (bcol_we_lo0) begin
				bcol_widx <= bcol_widx_p1_a;
				bcol_widx_0a <= bcol_widx_p1_a;
			end
			if (bcol_idx_we0_b) begin
				bcol_widx_b <= st_wdata_bc0_idx;
				bcol_widx_b_0b <= st_wdata_bc0_idx;
			end else if (bcol_we_lo0) begin
				bcol_widx_b <= bcol_widx_p1_a;
				bcol_widx_b_0b <= bcol_widx_p1_a;
			end
			if (bcol_idx_we4) begin
				bcol_widx_0b <= st_wdata_bc0_idx;
				bcol_widx_0c <= st_wdata_bc0_idx;
			end else if (bcol_we_lo0_b) begin
				bcol_widx_0b <= bcol_widx_p1_a;
				bcol_widx_0c <= bcol_widx_p1_a;
			end
			if (bcol_idx_we4_b) begin
				bcol_widx_2 <= st_wdata_bc0_idx;
				bcol_widx_2_0a <= st_wdata_bc0_idx;
				bcol_widx_2_0b <= st_wdata_bc0_idx;
			end else if (bcol_we_lo0_c) begin
				bcol_widx_2 <= bcol_widx_p1_a2;
				bcol_widx_2_0a <= bcol_widx_p1_a2;
				bcol_widx_2_0b <= bcol_widx_p1_a2;
			end
			if (bcol_idx_we4_c) begin
				bcol_widx_b_2 <= st_wdata_bc0_idx;
				bcol_widx_add_a_r <= st_wdata_bc0_idx;
				bcol_widx_add_a2_r <= st_wdata_bc0_idx;
			end else if (bcol_we_lo0_d) begin
				bcol_widx_b_2 <= bcol_widx_p1_a2;
				bcol_widx_add_a_r <= bcol_widx_p1_a2;
				bcol_widx_add_a2_r <= bcol_widx_p1_a2;
			end
			if (bcol_idx_we4_d) begin
				bcol_widx_b_2_0b <= st_wdata_bc0_idx;
			end else if (bcol_we_lo0_e) begin
				bcol_widx_b_2_0b <= bcol_widx_p1_a2;
			end
			if (bcol_idx_we1) begin
				bcol_widx_c <= st_wdata_bc4_idx;
				bcol_widx_c_0b <= st_wdata_bc4_idx;
			end else if (bcol_we_lo1) begin
				bcol_widx_c <= bcol_widx_p1_b;
				bcol_widx_c_0b <= bcol_widx_p1_b;
			end
			if (bcol_idx_we1) begin
				bcol_widx_d <= st_wdata_bc4_idx;
				bcol_widx_d_0b <= st_wdata_bc4_idx;
			end else if (bcol_we_lo1_b) begin
				bcol_widx_d <= bcol_widx_p1_b;
				bcol_widx_d_0b <= bcol_widx_p1_b;
			end
			if (bcol_idx_we5) begin
				bcol_widx_d_2 <= st_wdata_bc4_idx;
				bcol_widx_d_2_0b <= st_wdata_bc4_idx;
			end else if (bcol_we_lo1_c) begin
				bcol_widx_d_2 <= bcol_widx_p1_b;
				bcol_widx_d_2_0b <= bcol_widx_p1_b;
			end
			if (bcol_idx_we5_b) begin
				bcol_widx_c_2 <= st_wdata_bc4_idx;
				bcol_widx_add_b_r <= st_wdata_bc4_idx;
			end else if (bcol_we_lo1_d) begin
				bcol_widx_c_2 <= bcol_widx_p1_b;
				bcol_widx_add_b_r <= bcol_widx_p1_b;
			end
			if (bcol_idx_we5_c) begin
				bcol_widx_c_2_0b <= st_wdata_bc4_idx;
			end else if (bcol_we_lo1_e) begin
				bcol_widx_c_2_0b <= bcol_widx_p1_b;
			end
			if (bcol_idx_we2) begin
				bcol_widx_hi <= st_wdata_bc0_idx_b;
				bcol_widx_hi_0a <= st_wdata_bc0_idx_b;
				bcol_widx_hi_0b <= st_wdata_bc0_idx_b;
			end else if (bcol_we_lo2) begin
				bcol_widx_hi <= bcol_widx_p1_c;
				bcol_widx_hi_0a <= bcol_widx_p1_c;
				bcol_widx_hi_0b <= bcol_widx_p1_c;
			end
			if (bcol_idx_we2_b) begin
				bcol_widx_hi_b <= st_wdata_bc0_idx_b;
				bcol_widx_add_c_r <= st_wdata_bc0_idx_b;
			end else if (bcol_we_lo2_b) begin
				bcol_widx_hi_b <= bcol_widx_p1_c;
				bcol_widx_add_c_r <= bcol_widx_p1_c;
			end
			if (bcol_idx_we2_c) begin
				bcol_widx_hi_b_0b <= st_wdata_bc0_idx_b;
				bcol_widx_add_c2_r <= st_wdata_bc0_idx_b;
			end else if (bcol_we_lo2_d) begin
				bcol_widx_hi_b_0b <= bcol_widx_p1_c2;
				bcol_widx_add_c2_r <= bcol_widx_p1_c2;
			end
			if (bcol_idx_we6) begin
				bcol_widx_hi_2 <= st_wdata_bc0_idx_b;
				bcol_widx_hi_2_0b <= st_wdata_bc0_idx_b;
			end else if (bcol_we_lo2_b) begin
				bcol_widx_hi_2 <= bcol_widx_p1_c;
				bcol_widx_hi_2_0b <= bcol_widx_p1_c;
			end
			if (bcol_idx_we6_b) begin
				bcol_widx_hi_b_2 <= st_wdata_bc0_idx_b;
				bcol_widx_hi_b_2_0b <= st_wdata_bc0_idx_b;
			end else if (bcol_we_lo2_c) begin
				bcol_widx_hi_b_2 <= bcol_widx_p1_c2;
				bcol_widx_hi_b_2_0b <= bcol_widx_p1_c2;
			end
			if (bcol_idx_we3) begin
				bcol_widx_hi_c <= st_wdata_bc4_idx_b;
				bcol_widx_hi_c_0b <= st_wdata_bc4_idx_b;
			end else if (bcol_we_lo3) begin
				bcol_widx_hi_c <= bcol_widx_p1_d;
				bcol_widx_hi_c_0b <= bcol_widx_p1_d;
			end
			if (bcol_idx_we3) begin
				bcol_widx_hi_d <= st_wdata_bc4_idx_b;
				bcol_widx_hi_d_0b <= st_wdata_bc4_idx_b;
			end else if (bcol_we_lo3_b) begin
				bcol_widx_hi_d <= bcol_widx_p1_d;
				bcol_widx_hi_d_0b <= bcol_widx_p1_d;
			end
			if (bcol_idx_we7) begin
				bcol_widx_hi_d_2 <= st_wdata_bc4_idx_b;
				bcol_widx_hi_d_2_0a <= st_wdata_bc4_idx_b;
				bcol_widx_hi_d_2_0b <= st_wdata_bc4_idx_b;
			end else if (bcol_we_lo3_c) begin
				bcol_widx_hi_d_2 <= bcol_widx_p1_d;
				bcol_widx_hi_d_2_0a <= bcol_widx_p1_d2;
				bcol_widx_hi_d_2_0b <= bcol_widx_p1_d2;
			end
			if (bcol_idx_we7_b) begin
				bcol_widx_hi_c_2 <= st_wdata_bc4_idx_b;
				bcol_widx_add_d_r <= st_wdata_bc4_idx_b;
			end else if (bcol_we_lo3_d) begin
				bcol_widx_hi_c_2 <= bcol_widx_p1_d;
				bcol_widx_add_d_r <= bcol_widx_p1_d;
			end
			if (bcol_idx_we7_c) begin
				bcol_widx_hi_c_2_0b <= st_wdata_bc4_idx_b;
				bcol_widx_add_d2_r <= st_wdata_bc4_idx_b;
			end else if (bcol_we_lo3_e) begin
				bcol_widx_hi_c_2_0b <= bcol_widx_p1_d2;
				bcol_widx_add_d2_r <= bcol_widx_p1_d2;
			end
			if (bcol_we_lo_0) begin : g_bcol_wr_lo0
				integer bi;
				for (bi = 0; bi < 4; bi = bi + 1) begin
					if (bcol_widx     == {2'd0, bi[3:0]}) bcol_tbl[bi][7:0]       <= (bi[1:0] == 2'd0) ? st_wdata_bc0[7:0]   : (bi[1:0] == 2'd1) ? st_wdata_bc1[7:0]   : (bi[1:0] == 2'd2) ? st_wdata_bc2[7:0]   : st_wdata_bc3[7:0];
					if (bcol_widx_2   == {2'd0, bi[3:0]}) bcol_tbl[bi][15:8]      <= (bi[1:0] == 2'd0) ? st_wdata_bc0[15:8]  : (bi[1:0] == 2'd1) ? st_wdata_bc1[15:8]  : (bi[1:0] == 2'd2) ? st_wdata_bc2[15:8]  : st_wdata_bc3[15:8];
				end
				for (bi = 4; bi < 8; bi = bi + 1) begin
					if (bcol_widx_0a   == {2'd0, bi[3:0]}) bcol_tbl[bi][7:0]       <= (bi[1:0] == 2'd0) ? st_wdata_bc0[7:0]   : (bi[1:0] == 2'd1) ? st_wdata_bc1[7:0]   : (bi[1:0] == 2'd2) ? st_wdata_bc2[7:0]   : st_wdata_bc3[7:0];
					if (bcol_widx_2_0a == {2'd0, bi[3:0]}) bcol_tbl[bi][15:8]      <= (bi[1:0] == 2'd0) ? st_wdata_bc0[15:8]  : (bi[1:0] == 2'd1) ? st_wdata_bc1[15:8]  : (bi[1:0] == 2'd2) ? st_wdata_bc2[15:8]  : st_wdata_bc3[15:8];
				end
			end
			if (bcol_we_lo_0b) begin : g_bcol_wr_lo0b
				integer bi;
				for (bi = 8; bi < 12; bi = bi + 1) begin
					if (bcol_widx_0b   == {2'd0, bi[3:0]}) bcol_tbl[bi][7:0]       <= (bi[1:0] == 2'd0) ? st_wdata_bc0[7:0]   : (bi[1:0] == 2'd1) ? st_wdata_bc1[7:0]   : (bi[1:0] == 2'd2) ? st_wdata_bc2[7:0]   : st_wdata_bc3[7:0];
					if (bcol_widx_2_0b == {2'd0, bi[3:0]}) bcol_tbl[bi][15:8]      <= (bi[1:0] == 2'd0) ? st_wdata_bc0[15:8]  : (bi[1:0] == 2'd1) ? st_wdata_bc1[15:8]  : (bi[1:0] == 2'd2) ? st_wdata_bc2[15:8]  : st_wdata_bc3[15:8];
				end
				for (bi = 12; bi < 16; bi = bi + 1) begin
					if (bcol_widx_0c   == {2'd0, bi[3:0]}) bcol_tbl[bi][7:0]       <= (bi[1:0] == 2'd0) ? st_wdata_bc0[7:0]   : (bi[1:0] == 2'd1) ? st_wdata_bc1[7:0]   : (bi[1:0] == 2'd2) ? st_wdata_bc2[7:0]   : st_wdata_bc3[7:0];
					if (bcol_widx_2_0b == {2'd0, bi[3:0]}) bcol_tbl[bi][15:8]      <= (bi[1:0] == 2'd0) ? st_wdata_bc0[15:8]  : (bi[1:0] == 2'd1) ? st_wdata_bc1[15:8]  : (bi[1:0] == 2'd2) ? st_wdata_bc2[15:8]  : st_wdata_bc3[15:8];
				end
			end
			if (bcol_we_lo_1) begin : g_bcol_wr_lo1
				integer bi;
				for (bi = 0; bi < 8; bi = bi + 1) begin
					if (bcol_widx_b    == {2'd1, bi[3:0]}) bcol_tbl[16 + bi][7:0]  <= (bi[1:0] == 2'd0) ? st_wdata_bc0[7:0]   : (bi[1:0] == 2'd1) ? st_wdata_bc1[7:0]   : (bi[1:0] == 2'd2) ? st_wdata_bc2[7:0]   : st_wdata_bc3[7:0];
					if (bcol_widx_b_2  == {2'd1, bi[3:0]}) bcol_tbl[16 + bi][15:8] <= (bi[1:0] == 2'd0) ? st_wdata_bc0[15:8]  : (bi[1:0] == 2'd1) ? st_wdata_bc1[15:8]  : (bi[1:0] == 2'd2) ? st_wdata_bc2[15:8]  : st_wdata_bc3[15:8];
				end
			end
			if (bcol_we_lo_1b) begin : g_bcol_wr_lo1b
				integer bi;
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_b_0b   == {2'd1, bi[3:0]}) bcol_tbl[16 + bi][7:0]  <= (bi[1:0] == 2'd0) ? st_wdata_bc0[7:0]   : (bi[1:0] == 2'd1) ? st_wdata_bc1[7:0]   : (bi[1:0] == 2'd2) ? st_wdata_bc2[7:0]   : st_wdata_bc3[7:0];
					if (bcol_widx_b_2_0b == {2'd1, bi[3:0]}) bcol_tbl[16 + bi][15:8] <= (bi[1:0] == 2'd0) ? st_wdata_bc0[15:8]  : (bi[1:0] == 2'd1) ? st_wdata_bc1[15:8]  : (bi[1:0] == 2'd2) ? st_wdata_bc2[15:8]  : st_wdata_bc3[15:8];
				end
			end
			if (bcol_we_lo_2) begin : g_bcol_wr_lo2
				integer bi;
				for (bi = 0; bi < 8; bi = bi + 1) begin
					if (bcol_widx_c   == {2'd2, bi[3:0]}) bcol_tbl[32 + bi][7:0]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[7:0]   : (bi[1:0] == 2'd1) ? st_wdata_bc5[7:0]   : (bi[1:0] == 2'd2) ? st_wdata_bc6[7:0]   : st_wdata_bc7[7:0];
					if (bcol_widx_c_2 == {2'd2, bi[3:0]}) bcol_tbl[32 + bi][15:8] <= (bi[1:0] == 2'd0) ? st_wdata_bc4[15:8]  : (bi[1:0] == 2'd1) ? st_wdata_bc5[15:8]  : (bi[1:0] == 2'd2) ? st_wdata_bc6[15:8]  : st_wdata_bc7[15:8];
				end
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_c_0b   == {2'd2, bi[3:0]}) bcol_tbl[32 + bi][7:0]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[7:0]   : (bi[1:0] == 2'd1) ? st_wdata_bc5[7:0]   : (bi[1:0] == 2'd2) ? st_wdata_bc6[7:0]   : st_wdata_bc7[7:0];
					if (bcol_widx_c_2_0b == {2'd2, bi[3:0]}) bcol_tbl[32 + bi][15:8] <= (bi[1:0] == 2'd0) ? st_wdata_bc4[15:8]  : (bi[1:0] == 2'd1) ? st_wdata_bc5[15:8]  : (bi[1:0] == 2'd2) ? st_wdata_bc6[15:8]  : st_wdata_bc7[15:8];
				end
			end
			if (bcol_we_lo_3) begin : g_bcol_wr_lo3
				integer bi;
				for (bi = 0; bi < 8; bi = bi + 1) begin
					if (bcol_widx_d    == {2'd3, bi[3:0]}) bcol_tbl[48 + bi][7:0]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[7:0]   : (bi[1:0] == 2'd1) ? st_wdata_bc5[7:0]   : (bi[1:0] == 2'd2) ? st_wdata_bc6[7:0]   : st_wdata_bc7[7:0];
					if (bcol_widx_d_2  == {2'd3, bi[3:0]}) bcol_tbl[48 + bi][15:8] <= (bi[1:0] == 2'd0) ? st_wdata_bc4[15:8]  : (bi[1:0] == 2'd1) ? st_wdata_bc5[15:8]  : (bi[1:0] == 2'd2) ? st_wdata_bc6[15:8]  : st_wdata_bc7[15:8];
				end
			end
			if (bcol_we_lo_3b) begin : g_bcol_wr_lo3b
				integer bi;
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_d_0b   == {2'd3, bi[3:0]}) bcol_tbl[48 + bi][7:0]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[7:0]   : (bi[1:0] == 2'd1) ? st_wdata_bc5[7:0]   : (bi[1:0] == 2'd2) ? st_wdata_bc6[7:0]   : st_wdata_bc7[7:0];
					if (bcol_widx_d_2_0b == {2'd3, bi[3:0]}) bcol_tbl[48 + bi][15:8] <= (bi[1:0] == 2'd0) ? st_wdata_bc4[15:8]  : (bi[1:0] == 2'd1) ? st_wdata_bc5[15:8]  : (bi[1:0] == 2'd2) ? st_wdata_bc6[15:8]  : st_wdata_bc7[15:8];
				end
			end
			if (bcol_we_hi_0) begin : g_bcol_wr_hi0
				integer bi;
				for (bi = 0; bi < 4; bi = bi + 1) begin
					if (bcol_widx_hi     == {2'd0, bi[3:0]}) bcol_tbl[bi][23:16]       <= (bi[1:0] == 2'd0) ? st_wdata_bc0[23:16] : (bi[1:0] == 2'd1) ? st_wdata_bc1[23:16] : (bi[1:0] == 2'd2) ? st_wdata_bc2[23:16] : st_wdata_bc3[23:16];
				end
				for (bi = 4; bi < 8; bi = bi + 1) begin
					if (bcol_widx_hi_0a  == {2'd0, bi[3:0]}) bcol_tbl[bi][23:16]       <= (bi[1:0] == 2'd0) ? st_wdata_bc0[23:16] : (bi[1:0] == 2'd1) ? st_wdata_bc1[23:16] : (bi[1:0] == 2'd2) ? st_wdata_bc2[23:16] : st_wdata_bc3[23:16];
				end
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_hi_0b  == {2'd0, bi[3:0]}) bcol_tbl[bi][23:16]       <= (bi[1:0] == 2'd0) ? st_wdata_bc0[23:16] : (bi[1:0] == 2'd1) ? st_wdata_bc1[23:16] : (bi[1:0] == 2'd2) ? st_wdata_bc2[23:16] : st_wdata_bc3[23:16];
				end
			end
			if (bcol_we_hi_0b) begin : g_bcol_wr_hi0b
				integer bi;
				for (bi = 0; bi < 8; bi = bi + 1) begin
					if (bcol_widx_hi_2    == {2'd0, bi[3:0]}) bcol_tbl[bi][31:24]       <= (bi[1:0] == 2'd0) ? st_wdata_bc0[31:24] : (bi[1:0] == 2'd1) ? st_wdata_bc1[31:24] : (bi[1:0] == 2'd2) ? st_wdata_bc2[31:24] : st_wdata_bc3[31:24];
				end
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_hi_2_0b == {2'd0, bi[3:0]}) bcol_tbl[bi][31:24]       <= (bi[1:0] == 2'd0) ? st_wdata_bc0[31:24] : (bi[1:0] == 2'd1) ? st_wdata_bc1[31:24] : (bi[1:0] == 2'd2) ? st_wdata_bc2[31:24] : st_wdata_bc3[31:24];
				end
			end
			if (bcol_we_hi_1) begin : g_bcol_wr_hi1
				integer bi;
				for (bi = 0; bi < 8; bi = bi + 1) begin
					if (bcol_widx_hi_b    == {2'd1, bi[3:0]}) bcol_tbl[16 + bi][23:16]  <= (bi[1:0] == 2'd0) ? st_wdata_bc0[23:16] : (bi[1:0] == 2'd1) ? st_wdata_bc1[23:16] : (bi[1:0] == 2'd2) ? st_wdata_bc2[23:16] : st_wdata_bc3[23:16];
				end
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_hi_b_0b == {2'd1, bi[3:0]}) bcol_tbl[16 + bi][23:16]  <= (bi[1:0] == 2'd0) ? st_wdata_bc0[23:16] : (bi[1:0] == 2'd1) ? st_wdata_bc1[23:16] : (bi[1:0] == 2'd2) ? st_wdata_bc2[23:16] : st_wdata_bc3[23:16];
				end
			end
			if (bcol_we_hi_1b) begin : g_bcol_wr_hi1b
				integer bi;
				for (bi = 0; bi < 8; bi = bi + 1) begin
					if (bcol_widx_hi_b_2    == {2'd1, bi[3:0]}) bcol_tbl[16 + bi][31:24]  <= (bi[1:0] == 2'd0) ? st_wdata_bc0[31:24] : (bi[1:0] == 2'd1) ? st_wdata_bc1[31:24] : (bi[1:0] == 2'd2) ? st_wdata_bc2[31:24] : st_wdata_bc3[31:24];
				end
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_hi_b_2_0b == {2'd1, bi[3:0]}) bcol_tbl[16 + bi][31:24]  <= (bi[1:0] == 2'd0) ? st_wdata_bc0[31:24] : (bi[1:0] == 2'd1) ? st_wdata_bc1[31:24] : (bi[1:0] == 2'd2) ? st_wdata_bc2[31:24] : st_wdata_bc3[31:24];
				end
			end
			if (bcol_we_hi_2) begin : g_bcol_wr_hi2
				integer bi;
				for (bi = 0; bi < 8; bi = bi + 1) begin
					if (bcol_widx_hi_c    == {2'd2, bi[3:0]}) bcol_tbl[32 + bi][23:16]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[23:16] : (bi[1:0] == 2'd1) ? st_wdata_bc5[23:16] : (bi[1:0] == 2'd2) ? st_wdata_bc6[23:16] : st_wdata_bc7[23:16];
				end
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_hi_c_0b == {2'd2, bi[3:0]}) bcol_tbl[32 + bi][23:16]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[23:16] : (bi[1:0] == 2'd1) ? st_wdata_bc5[23:16] : (bi[1:0] == 2'd2) ? st_wdata_bc6[23:16] : st_wdata_bc7[23:16];
				end
			end
			if (bcol_we_hi_2b) begin : g_bcol_wr_hi2b
				integer bi;
				for (bi = 0; bi < 8; bi = bi + 1) begin
					if (bcol_widx_hi_c_2    == {2'd2, bi[3:0]}) bcol_tbl[32 + bi][31:24]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[31:24] : (bi[1:0] == 2'd1) ? st_wdata_bc5[31:24] : (bi[1:0] == 2'd2) ? st_wdata_bc6[31:24] : st_wdata_bc7[31:24];
				end
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_hi_c_2_0b == {2'd2, bi[3:0]}) bcol_tbl[32 + bi][31:24]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[31:24] : (bi[1:0] == 2'd1) ? st_wdata_bc5[31:24] : (bi[1:0] == 2'd2) ? st_wdata_bc6[31:24] : st_wdata_bc7[31:24];
				end
			end
			if (bcol_we_hi_3) begin : g_bcol_wr_hi3
				integer bi;
				for (bi = 0; bi < 8; bi = bi + 1) begin
					if (bcol_widx_hi_d    == {2'd3, bi[3:0]}) bcol_tbl[48 + bi][23:16]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[23:16] : (bi[1:0] == 2'd1) ? st_wdata_bc5[23:16] : (bi[1:0] == 2'd2) ? st_wdata_bc6[23:16] : st_wdata_bc7[23:16];
				end
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_hi_d_0b == {2'd3, bi[3:0]}) bcol_tbl[48 + bi][23:16]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[23:16] : (bi[1:0] == 2'd1) ? st_wdata_bc5[23:16] : (bi[1:0] == 2'd2) ? st_wdata_bc6[23:16] : st_wdata_bc7[23:16];
				end
			end
			if (bcol_we_hi_3b) begin : g_bcol_wr_hi3b
				integer bi;
				for (bi = 0; bi < 4; bi = bi + 1) begin
					if (bcol_widx_hi_d_2    == {2'd3, bi[3:0]}) bcol_tbl[48 + bi][31:24]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[31:24] : (bi[1:0] == 2'd1) ? st_wdata_bc5[31:24] : (bi[1:0] == 2'd2) ? st_wdata_bc6[31:24] : st_wdata_bc7[31:24];
				end
				for (bi = 4; bi < 8; bi = bi + 1) begin
					if (bcol_widx_hi_d_2_0a == {2'd3, bi[3:0]}) bcol_tbl[48 + bi][31:24]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[31:24] : (bi[1:0] == 2'd1) ? st_wdata_bc5[31:24] : (bi[1:0] == 2'd2) ? st_wdata_bc6[31:24] : st_wdata_bc7[31:24];
				end
				for (bi = 8; bi < 16; bi = bi + 1) begin
					if (bcol_widx_hi_d_2_0b == {2'd3, bi[3:0]}) bcol_tbl[48 + bi][31:24]  <= (bi[1:0] == 2'd0) ? st_wdata_bc4[31:24] : (bi[1:0] == 2'd1) ? st_wdata_bc5[31:24] : (bi[1:0] == 2'd2) ? st_wdata_bc6[31:24] : st_wdata_bc7[31:24];
				end
			end
		end
	end

	wire [255:0] dt_rsp_raw_w  = rsp_rdata[(LINE_BYTES > 32 ? (dt_tex_byte_addr[5] ? 256 : 0) : 0) +: 256];
	wire [67:0]  dt_fmt_inf_w  = atg_fmt_info(dt_rsp_raw_w[119:112]);
	wire [22:0]  dt_fmt_feat_w = atg_fmt_feat_caps(dt_rsp_raw_w[119:112], ENABLE_ETC2 != 0, ENABLE_BC != 0, 1'b1);

`ifdef SYNTH_KINTEX7
	wire rst_inv_tu, rst_inv_tu_m, rst_inv_tu_tbl;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_ritu  (.I0(rst_n), .O(rst_inv_tu));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_ritum (.I0(rst_n), .O(rst_inv_tu_m));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_ritbl (.I0(rst_n), .O(rst_inv_tu_tbl));
	(* keep = "true" *) wire tu_sess_rst_dt = st_we && (st_idx == 10'h1FC);
	(* keep = "true" *) wire [3:0] tu_sess_rst_tbl = {4{st_we && (st_idx == 10'h1FC)}};
`else
	wire rst_inv_tu = !rst_n;
	wire rst_inv_tu_m = !rst_n;
	wire rst_inv_tu_tbl = !rst_n;
	wire tu_sess_rst_dt = st_we && (st_idx == 10'h1FC);
	wire [3:0] tu_sess_rst_tbl = {4{st_we && (st_idx == 10'h1FC)}};
`endif
	wire [3:0] dbc_g;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbcg0 (.O(dbc_g[0]), .I0(desc_bind_cs));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbcg1 (.O(dbc_g[1]), .I0(desc_bind_cs));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbcg2 (.O(dbc_g[2]), .I0(desc_bind_cs));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbcg3 (.O(dbc_g[3]), .I0(desc_bind_cs));
`else
	assign dbc_g = {4{desc_bind_cs}};
`endif
	genvar gtbp, gts, gtw;
	generate
	for (gtbp = 0; gtbp < 2; gtbp = gtbp + 1) begin : g_tbl_bp
		wire dbv_bp, dbk_bp, dbc_bp;
		wire [2:0] dbs_bp;
`ifdef SYNTH_KINTEX7
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbvbp (.O(dbv_bp), .I0(desc_bind_valid));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbkbp (.O(dbk_bp), .I0(desc_bind_kind));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbcbp (.O(dbc_bp), .I0(dbc_g[1]));
		genvar gdbs;
		for (gdbs = 0; gdbs < 3; gdbs = gdbs + 1) begin : g_dbs_bp
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbsbp (.O(dbs_bp[gdbs]), .I0(desc_bind_set[gdbs]));
		end
`else
		assign dbv_bp = desc_bind_valid;
		assign dbk_bp = desc_bind_kind;
		assign dbc_bp = desc_bind_cs;
		assign dbs_bp = desc_bind_set;
`endif
		for (gts = 0; gts < 8; gts = gts + 1) begin : g_tbl_s
			wire dbv_s, dbk_s, dbc_s;
			wire [2:0] dbs_s;
`ifdef SYNTH_KINTEX7
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbvs (.O(dbv_s), .I0(dbv_bp));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbks (.O(dbk_s), .I0(dbk_bp));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbcs (.O(dbc_s), .I0(dbc_bp));
			genvar gdbss;
			for (gdbss = 0; gdbss < 3; gdbss = gdbss + 1) begin : g_dbs_s
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbss (.O(dbs_s[gdbss]), .I0(dbs_bp[gdbss]));
			end
`else
			assign dbv_s = dbv_bp;
			assign dbk_s = dbk_bp;
			assign dbc_s = dbc_bp;
			assign dbs_s = dbs_bp;
`endif
			wire tva_wr_raw = dbv_s && !dbk_s && (dbc_s == gtbp[0]) && (dbs_s == gts[2:0]);
			wire sva_wr_raw = dbv_s &&  dbk_s && (dbc_s == gtbp[0]) && (dbs_s == gts[2:0]);
			wire tva_clr_raw = tu_sess_rst_tbl[gtbp];
			wire sva_clr_raw = tu_sess_rst_tbl[2 + gtbp];
			for (gtw = 0; gtw < 4; gtw = gtw + 1) begin : g_tbl_w
				wire tva_wr_b0, tva_wr_b1, sva_wr_b0, sva_wr_b1, tva_clr_b0, tva_clr_b1, sva_clr_b0, sva_clr_b1, tbl_rst_b;
`ifdef SYNTH_KINTEX7
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tw0 (.O(tva_wr_b0),  .I0(tva_wr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tw1 (.O(tva_wr_b1),  .I0(tva_wr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sw0 (.O(sva_wr_b0),  .I0(sva_wr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sw1 (.O(sva_wr_b1),  .I0(sva_wr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tc0 (.O(tva_clr_b0), .I0(tva_clr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tc1 (.O(tva_clr_b1), .I0(tva_clr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sc0 (.O(sva_clr_b0), .I0(sva_clr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sc1 (.O(sva_clr_b1), .I0(sva_clr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tr  (.O(tbl_rst_b),  .I0(rst_inv_tu_tbl));
`else
				assign tva_wr_b0  = tva_wr_raw;
				assign tva_wr_b1  = tva_wr_raw;
				assign sva_wr_b0  = sva_wr_raw;
				assign sva_wr_b1  = sva_wr_raw;
				assign tva_clr_b0 = tva_clr_raw;
				assign tva_clr_b1 = tva_clr_raw;
				assign sva_clr_b0 = sva_clr_raw;
				assign sva_clr_b1 = sva_clr_raw;
				assign tbl_rst_b  = rst_inv_tu_tbl;
`endif
				wire [15:0] tva_din = gtbp ? desc_bind_va_t1[16*gtw +: 16] : desc_bind_va_t0[16*gtw +: 16];
				wire [15:0] sva_din = gtbp ? desc_bind_va_s1[16*gtw +: 16] : desc_bind_va_s0[16*gtw +: 16];
				always @(posedge clk or posedge tbl_rst_b) begin
					if (tbl_rst_b)
						tex_tbl_va_w[gtbp][gts][gtw][7:0] <= 8'd0;
					else if (tva_clr_b0)
						tex_tbl_va_w[gtbp][gts][gtw][7:0] <= 8'd0;
					else if (tva_wr_b0)
						tex_tbl_va_w[gtbp][gts][gtw][7:0] <= tva_din[7:0];
				end
				always @(posedge clk or posedge tbl_rst_b) begin
					if (tbl_rst_b)
						tex_tbl_va_w[gtbp][gts][gtw][15:8] <= 8'd0;
					else if (tva_clr_b1)
						tex_tbl_va_w[gtbp][gts][gtw][15:8] <= 8'd0;
					else if (tva_wr_b1)
						tex_tbl_va_w[gtbp][gts][gtw][15:8] <= tva_din[15:8];
				end
				always @(posedge clk or posedge tbl_rst_b) begin
					if (tbl_rst_b)
						samp_tbl_va_w[gtbp][gts][gtw][7:0] <= 8'd0;
					else if (sva_clr_b0)
						samp_tbl_va_w[gtbp][gts][gtw][7:0] <= 8'd0;
					else if (sva_wr_b0)
						samp_tbl_va_w[gtbp][gts][gtw][7:0] <= sva_din[7:0];
				end
				always @(posedge clk or posedge tbl_rst_b) begin
					if (tbl_rst_b)
						samp_tbl_va_w[gtbp][gts][gtw][15:8] <= 8'd0;
					else if (sva_clr_b1)
						samp_tbl_va_w[gtbp][gts][gtw][15:8] <= 8'd0;
					else if (sva_wr_b1)
						samp_tbl_va_w[gtbp][gts][gtw][15:8] <= sva_din[15:8];
				end
			end
		end
	end
	endgenerate
	wire dt_idle_go = (dt_st == DT_IDLE) && tx_valid && use_mem_desc;
	wire [3:0]  dt_idle_go_g;
	wire [59:0] dt_idle_ce;
	wire [3:0]  tx_cs_g;
	wire [15:0] tx_cs_t, tx_cs_s;
	wire [7:0]  tx_cs_sz;
	wire        tx_cs_sz_4b;
`ifdef SYNTH_KINTEX7
	genvar gdi;
	generate
	for (gdi = 0; gdi < 4; gdi = gdi + 1) begin : g_dt_idle_g
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dig (.O(dt_idle_go_g[gdi]), .I0(dt_idle_go));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_txcsg (.O(tx_cs_g[gdi]), .I0(tx_cs));
	end
	for (gdi = 0; gdi < 8; gdi = gdi + 1) begin : g_txcs_sz
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_txcssz (.O(tx_cs_sz[gdi]), .I0(tx_cs_g[gdi >> 1]));
	end
	for (gdi = 0; gdi < 16; gdi = gdi + 1) begin : g_txcs_ts
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_txcst (.O(tx_cs_t[gdi]), .I0(tx_cs_g[gdi >> 2]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_txcss (.O(tx_cs_s[gdi]), .I0(tx_cs_g[gdi >> 2]));
	end
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_txcsm0 (.O(tx_cs_misc[0]), .I0(tx_cs_g[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_txcsm1 (.O(tx_cs_misc[1]), .I0(tx_cs_g[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_txcssz4b (.O(tx_cs_sz_4b), .I0(tx_cs_g[2]));
	for (gdi = 0; gdi < 60; gdi = gdi + 1) begin : g_dt_idle_ce
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dice (.O(dt_idle_ce[gdi]), .I0(dt_idle_go_g[gdi / 15]));
	end
	endgenerate
`else
	assign dt_idle_go_g = {4{dt_idle_go}};
	assign dt_idle_ce = {60{dt_idle_go}};
	assign tx_cs_g = {4{tx_cs}};
	assign tx_cs_t = {16{tx_cs}};
	assign tx_cs_s = {16{tx_cs}};
	assign tx_cs_sz = {8{tx_cs}};
	assign tx_cs_sz_4b = tx_cs;
	assign tx_cs_misc = {2{tx_cs}};
`endif
	wire [2:0] tx_slot_b [0:19];
	wire [2:0] tx_samp_b [0:19];
`ifdef SYNTH_KINTEX7
	wire [2:0] tx_slot_g0, tx_slot_g1, tx_samp_g0, tx_samp_g1;
	genvar gts_b, gts_k;
	generate
	for (gts_b = 0; gts_b < 3; gts_b = gts_b + 1) begin : g_txs_grp
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tsg0  (.O(tx_slot_g0[gts_b]), .I0(tx_slot[13 + gts_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tsg1  (.O(tx_slot_g1[gts_b]), .I0(tx_slot[13 + gts_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tsag0 (.O(tx_samp_g0[gts_b]), .I0(tx_samp_slot[13 + gts_b]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tsag1 (.O(tx_samp_g1[gts_b]), .I0(tx_samp_slot[13 + gts_b]));
	end
	for (gts_k = 0; gts_k < 20; gts_k = gts_k + 1) begin : g_txs_k
		for (gts_b = 0; gts_b < 3; gts_b = gts_b + 1) begin : g_txs_buf
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tsb  (.O(tx_slot_b[gts_k][gts_b]), .I0((gts_k < 10) ? tx_slot_g0[gts_b] : tx_slot_g1[gts_b]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tsab (.O(tx_samp_b[gts_k][gts_b]), .I0((gts_k < 10) ? tx_samp_g0[gts_b] : tx_samp_g1[gts_b]));
		end
	end
	endgenerate
`else
	genvar gts_k;
	generate
	for (gts_k = 0; gts_k < 20; gts_k = gts_k + 1) begin : g_txs_k
		assign tx_slot_b[gts_k] = tx_slot[15:13];
		assign tx_samp_b[gts_k] = tx_samp_slot[15:13];
	end
	endgenerate
`endif
	(* keep = "true" *) wire dt_mip_s2_ce_hi = (dt_st == DT_MIP_S2);
	wire dt_mip_s3_ce_w = (dt_st == DT_MIP_S3);
	wire dt_mip_clr_w   = (dt_st == DT_MIP_SUM) && (dt_mip_idx == 4'd0);
	wire dt_mip_s3_ce_lo, dt_mip_s3_ce_hi, dt_mip_clr_lo, dt_mip_clr_hi;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dms3l (.O(dt_mip_s3_ce_lo), .I0(dt_mip_s3_ce_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dms3h (.O(dt_mip_s3_ce_hi), .I0(dt_mip_s3_ce_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dmclrl (.O(dt_mip_clr_lo), .I0(dt_mip_clr_w));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dmclrh (.O(dt_mip_clr_hi), .I0(dt_mip_clr_w));
`else
	assign dt_mip_s3_ce_lo = dt_mip_s3_ce_w;
	assign dt_mip_s3_ce_hi = dt_mip_s3_ce_w;
	assign dt_mip_clr_lo = dt_mip_clr_w;
	assign dt_mip_clr_hi = dt_mip_clr_w;
`endif
	always @(posedge clk) begin
		if (dt_mip_s2_ce_hi)
			dt_mip_plane_eff_r[31:16] <= dt_mip_plane_eff[31:16];
		if (dt_mip_clr_lo)
			dt_mip_acc_lo <= 16'd0;
		else if (dt_mip_s3_ce_lo)
			dt_mip_acc_lo <= dt_mip_acc_next[15:0];
		if (dt_mip_clr_hi)
			dt_mip_acc_hi <= 16'd0;
		else if (dt_mip_s3_ce_hi)
			dt_mip_acc_hi <= dt_mip_acc_next[31:16];
	end
`ifdef SYNTH_KINTEX7
	wire rsp_err_dt, rsp_err_go;
	wire [1:0] dt_chk_wr_b;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rsperr_dt (.I0(rsp_error), .O(rsp_err_dt));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rsperr_go (.I0(rsp_error), .O(rsp_err_go));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dtchkw0   (.I0(dt_st == DT_CHK), .O(dt_chk_wr_b[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dtchkw1   (.I0(dt_st == DT_CHK), .O(dt_chk_wr_b[1]));
`else
	wire rsp_err_dt = rsp_error;
	wire rsp_err_go = rsp_error;
	wire [1:0] dt_chk_wr_b = {2{dt_st == DT_CHK}};
`endif
	always @(posedge clk or posedge rst_inv_tu) begin
		if (rst_inv_tu) begin
			dt_st           <= DT_IDLE;
			dt_tex_wr_cnt_r <= 4'd0;
		end else begin
			case (dt_st)
			DT_IDLE: if (tx_valid && use_mem_desc) dt_st <= DT_CHK;
			DT_CHK: begin
				if (dt_tex_null_chk || dt_samp_null_chk) dt_st <= DT_NULL;
				else if (!dt_tex_hit_r)  dt_st <= DT_TEX_REQ;
				else if (!dt_samp_hit_r) dt_st <= DT_SAMP_REQ;
				else                     dt_st <= DT_ISSUE;
			end
			DT_NULL: if (!order_out_valid && !ta_valid && !tc_valid && u_idle && f_idle && tr_ready) dt_st <= DT_IDLE;
			DT_TEX_REQ: if (req_ready) dt_st <= DT_TEX_RSP;
			DT_TEX_RSP: if (rsp_valid && rsp_tag == 8'h80) begin
				if (rsp_err_dt || dt_tex_bad_w) dt_st <= DT_NULL;
				else                            dt_st <= DT_MIP_SUM;
			end
			DT_MIP_SUM: dt_st <= DT_MIP_S0B;
			DT_MIP_S0B: dt_st <= DT_MIP_S1;
			DT_MIP_S1:  dt_st <= DT_MIP_S1B;
			DT_MIP_S1B: dt_st <= dt_row_fault_r ? DT_NULL : DT_MIP_S2;
			DT_MIP_S2:  dt_st <= DT_MIP_S3;
			DT_MIP_S3: begin
				if ((dt_img_type == 3'd2) || (dt_mip_idx_p1 >= dt_tex_raw[123:120]) || (dt_tex_raw[123:120] == 4'd0))
					dt_st <= DT_MIP_CHK;
				else
					dt_st <= DT_MIP_SUM;
			end
			DT_MIP_CHK: dt_st <= DT_MIP_CHK2;
			DT_MIP_CHK2: begin
				if (dt_mip_fault_r) dt_st <= DT_NULL;
				else begin dt_st <= DT_TEX_WR; dt_tex_wr_cnt_r <= 4'hF; end
			end
			DT_TEX_WR: begin
				if (dt_wr_cnt == 3'd6) begin
					dt_tex_wr_cnt_r <= 4'd0;
					if ((dt_op[1:0] != 2'd2) && (dt_op[1:0] != 2'd3) && !(dt_samp_valid && (dt_samp_cs == dt_cs) && (dt_samp_vs == dt_vs) && (dt_samp_idx == dt_samp)))
						dt_st <= DT_SAMP_REQ;
					else
						dt_st <= DT_WAIT_DESC;
				end
			end
			DT_SAMP_REQ: if (req_ready) dt_st <= DT_SAMP_RSP;
			DT_SAMP_RSP: if (rsp_valid && rsp_tag == 8'h81) dt_st <= rsp_err_dt ? DT_NULL : DT_SAMP_WR;
			DT_SAMP_WR:  if (dt_wr_cnt == 3'd1) dt_st <= DT_WAIT_DESC;
			DT_WAIT_DESC: if (!desc_busy && !dt_st_we_r) dt_st <= DT_ISSUE;
			DT_ISSUE:     if (addr_tx_ready) dt_st <= DT_IDLE;
			default: begin dt_st <= DT_IDLE; dt_tex_wr_cnt_r <= 4'd0; end
			endcase
		end
	end

	always @(posedge clk or posedge rst_inv_tu_m) begin
		if (rst_inv_tu_m) begin
			desc_table_mode <= 1'b0;
			legacy_desc_wr  <= 1'b0;
			dt_tex_valid    <= 1'b0;
			dt_samp_valid   <= 1'b0;
			dt_fault        <= 1'b0;
			dt_mip_idx      <= 4'd0;
			dt_row_fault_r  <= 1'b0;
			dt_chk_sl_nz_r  <= 1'b0;
			dt_mip_fault_r  <= 1'b0;
		end else begin
			dt_fault <= 1'b0;
			if (tu_sess_rst_dt) begin
				desc_table_mode <= 1'b0;
				legacy_desc_wr  <= 1'b0;
				dt_tex_valid    <= 1'b0;
				dt_samp_valid   <= 1'b0;
			end
			if (st_we && ((st_idx >= {1'b0, GHCI_S_TU} && st_idx < 10'h190) || (st_idx[9:8] == GHCI_S_TU_VS[9:8])))
				legacy_desc_wr <= 1'b1;
			if (desc_bind_valid) begin
				desc_table_mode <= 1'b1;
				legacy_desc_wr  <= 1'b0;
				dt_tex_valid    <= 1'b0;
				dt_samp_valid   <= 1'b0;
			end
			if (desc_inval || inv_tu) begin
				dt_tex_valid  <= 1'b0;
				dt_samp_valid <= 1'b0;
			end
			case (dt_st)
			DT_TEX_RSP: if (rsp_valid && rsp_tag == 8'h80) begin
				dt_mip_idx <= 4'd0;
				if (!rsp_err_dt && dt_tex_bad_w) dt_fault <= 1'b1;
				else if (!rsp_err_dt)            dt_tex_valid <= 1'b1;
			end
			DT_MIP_S1:  dt_row_fault_r <= (dt_mip_idx == 4'd0) && dt_tex_row_nz_r && (dt_tex_raw[159:128] != dt_mip_row_raw_r);
			DT_MIP_S1B: if (dt_row_fault_r) begin dt_fault <= 1'b1; dt_tex_valid <= 1'b0; end
			DT_MIP_S2:  dt_mip_plane_eff_r[15:0] <= dt_mip_plane_eff[15:0];
			DT_MIP_S3: begin
				dt_mip_idx <= dt_mip_idx_p1;
				dt_chk_sl_nz_r <= ((dt_img_type == 3'd2) || (dt_mip_idx_p1 >= dt_tex_raw[123:120]) || (dt_tex_raw[123:120] == 4'd0)) ? dt_tex_sl_nz_r : 1'b0;
			end
			DT_MIP_CHK: begin
				dt_chk_sl_nz_r <= 1'b0;
				dt_mip_fault_r <= dt_chk_sl_nz_r && dt_slice_lt_acc;
			end
			DT_MIP_CHK2: if (dt_mip_fault_r) begin dt_fault <= 1'b1; dt_tex_valid <= 1'b0; end
			DT_SAMP_RSP: if (rsp_valid && rsp_tag == 8'h81 && !rsp_err_dt) dt_samp_valid <= 1'b1;
			default: ;
			endcase
		end
	end

	wire [31:0] ta_base_hi;
	wire [15:0] ta_addr_cy;
	wire dt_issue_w = (dt_st == DT_ISSUE);
	wire [3:0]  dt_issue_g;
	wire [44:0] dt_issue_b;
	wire        inv_tu, inv_cache;
`ifdef SYNTH_KINTEX7
	genvar gd_is;
	generate
	for (gd_is = 0; gd_is < 4; gd_is = gd_is + 1) begin : g_dt_iss_g
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_disg (.O(dt_issue_g[gd_is]), .I0(dt_issue_w));
	end
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_inv_tu (.O(inv_tu), .I0(inv));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_inv_c  (.O(inv_cache), .I0(inv));
	for (gd_is = 0; gd_is < 45; gd_is = gd_is + 1) begin : g_dt_iss_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_disb (.O(dt_issue_b[gd_is]), .I0(dt_issue_g[gd_is / 12]));
	end
	endgenerate
`else
	assign dt_issue_g = {4{dt_issue_w}};
	assign dt_issue_b = {45{dt_issue_w}};
	assign inv_tu = inv;
	assign inv_cache = inv;
`endif
	/* Dedicated low-fanout texture/sample descriptor raw capture & sz table writes */
	wire dt_tex_is_blk_w = (dt_rsp_raw_w[119:112] >= 8'h80) && (dt_rsp_raw_w[119:112] <= 8'h99);
	wire dt_tex_bad_fmt_w = !dt_fmt_inf_w[0] || (dt_rsp_raw_w[208] && !dt_fmt_feat_w[0]);
	wire dt_tex_bad_sc_w = (dt_rsp_raw_w[199:192] != 8'd1) && (dt_rsp_raw_w[199:192] != 8'd2) && (dt_rsp_raw_w[199:192] != 8'd4);
	wire dt_tex_bad_ext_w = (dt_rsp_raw_w[79:64] == 16'd0) || (dt_rsp_raw_w[79:64] > 16'd16384) ||
	                        (dt_rsp_raw_w[95:80] == 16'd0) || (dt_rsp_raw_w[95:80] > 16'd16384) ||
	                        ((dt_rsp_raw_w[207:200] == 8'd0) && (dt_rsp_raw_w[95:80] != 16'd1));
	wire dt_tex_bad_depth_w =
		(dt_rsp_raw_w[207:200] == 8'd2) ? (dt_rsp_raw_w[213] || (ENABLE_3D_CUBE == 0) || (dt_rsp_raw_w[111:96] == 16'd0) || (dt_rsp_raw_w[111:96] > 16'd2048)) :
		(dt_rsp_raw_w[207:200] == 8'd3) ? ((ENABLE_3D_CUBE == 0) ? 1'b1 :
		                                   (!dt_rsp_raw_w[213] ? (dt_rsp_raw_w[111:96] != 16'd6) :
		                                    ((ENABLE_ARRAY == 0) || (dt_rsp_raw_w[111:96] == 16'd0) || (dt_rsp_raw_w[111:96] > 16'd2048) || dt_rsp_raw_w[96] || !dt_is_div3(dt_rsp_raw_w[111:96])))) :
		(!dt_rsp_raw_w[213] ? (dt_rsp_raw_w[111:96] != 16'd1) :
		                      ((ENABLE_ARRAY == 0) || (dt_rsp_raw_w[111:96] == 16'd0) || (dt_rsp_raw_w[111:96] > 16'd2048)));
	wire dt_tex_bad_w = (dt_rsp_raw_w[127:120] == 8'd0) || (dt_rsp_raw_w[127:120] > 8'd13) ||
	                    (dt_rsp_raw_w[207:200] > 8'd3) || (dt_rsp_raw_w[223:214] != 10'd0) || dt_rsp_raw_w[209] ||
	                    dt_tex_bad_fmt_w || dt_tex_bad_ext_w || dt_tex_bad_depth_w || dt_tex_bad_sc_w ||
	                    ((dt_rsp_raw_w[199:192] != 8'd1) &&
	                     ((ENABLE_MSAA == 0) || (dt_rsp_raw_w[127:120] != 8'd1) || (dt_rsp_raw_w[207:200] != 8'd1) || dt_rsp_raw_w[208] || dt_tex_is_blk_w));
	wire dt_tex_raw_go  = (dt_st == DT_TEX_RSP) && rsp_valid && (rsp_tag == 8'h80) && !rsp_err_go && !dt_tex_bad_w;
	wire dt_samp_raw_go = (dt_st == DT_SAMP_RSP) && rsp_valid && (rsp_tag == 8'h81) && !rsp_err_go;
	wire [3:0]  dt_tex_raw_ce_g;
	wire [15:0] dt_tex_raw_ce;
	wire [7:0]  dt_samp_raw_ce;
	wire [3:0]  rst_inv_dt_g;
	wire [15:0] rst_inv_raw;
	wire [7:0]  rst_inv_sraw;
	wire [15:0] rst_inv_sz_t, rst_inv_sz_s;
	wire [3:0]  rst_inv_crd_g;
	wire [39:0] rst_inv_crd;
	wire [2:0]  dt_mip_sum_ce;
	wire [3:0]  dt_req_va_ce, dt_fault_ce, dt_mip_wh_ce;
	wire [2:0]  dt_mip_s1_ce;
	wire [1:0]  dt_tex_meta_ce;
	wire [2:0]  dt_mip_s0b_ce;
	wire        dt_tex_raw_go_b, dt_samp_raw_go_b, dt_samp_meta_ce, dt_mip_wh_ld_w, dt_mip_wh_ld_h;
	wire        rst_inv_tu_va;
	wire dt_fault_go = ((dt_st == DT_TEX_RSP) && rsp_valid && (rsp_tag == 8'h80) && !rsp_err_go && dt_tex_bad_w) ||
	                   ((dt_st == DT_MIP_S1B) && dt_row_fault_r) || ((dt_st == DT_MIP_CHK2) && dt_mip_fault_r);
	wire dt_mip_wh_ld = (dt_st == DT_TEX_RSP) && rsp_valid && (rsp_tag == 8'h80) && !rsp_err_go && !dt_tex_bad_w;
	wire dt_mip_wh_en = dt_tex_raw_go || (dt_st == DT_MIP_S3);
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_rituva (.O(rst_inv_tu_va),    .I0(rst_inv_tu_dt));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dtrgob (.O(dt_tex_raw_go_b),  .I0(dt_tex_raw_go));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dsrgob (.O(dt_samp_raw_go_b), .I0(dt_samp_raw_go));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dsmce  (.O(dt_samp_meta_ce),  .I0(dt_samp_raw_go));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dmwhlw (.O(dt_mip_wh_ld_w),   .I0(dt_tex_raw_go));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dmwhlh (.O(dt_mip_wh_ld_h),   .I0(dt_tex_raw_go));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dtmce0 (.O(dt_tex_meta_ce[0]), .I0(dt_tex_raw_go_b));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dtmce1 (.O(dt_tex_meta_ce[1]), .I0(dt_tex_raw_go_b));
	genvar gtr;
	generate
	for (gtr = 0; gtr < 4; gtr = gtr + 1) begin : g_dtr_g
		(* keep = "true", dont_touch = "true" *) wire dtrg_w = (dt_st == DT_TEX_RSP) && rsp_valid && (rsp_tag == 8'h80) && !rsp_err_go && !dt_tex_bad_w;
		assign dt_tex_raw_ce_g[gtr] = dtrg_w;
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ridtg (.O(rst_inv_dt_g[gtr]), .I0(rst_inv_tu_dt));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ricrdg (.O(rst_inv_crd_g[gtr]), .I0(rst_inv_tu_dt));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_drvace (.O(dt_req_va_ce[gtr]), .I0(dt_req_active));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dftce  (.O(dt_fault_ce[gtr]), .I0(dt_fault_go));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dmwhce (.O(dt_mip_wh_ce[gtr]), .I0(dt_mip_wh_en));
	end
	for (gtr = 0; gtr < 3; gtr = gtr + 1) begin : g_dms1_ce
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dms1 (.O(dt_mip_s1_ce[gtr]), .I0(dt_st == DT_MIP_S1));
	end
	for (gtr = 0; gtr < 3; gtr = gtr + 1) begin : g_dmsum_ce
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dmsum (.O(dt_mip_sum_ce[gtr]), .I0(dt_st == DT_MIP_SUM));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dms0b (.O(dt_mip_s0b_ce[gtr]), .I0(dt_st == DT_MIP_S0B));
	end
	for (gtr = 0; gtr < 16; gtr = gtr + 1) begin : g_dtr_ce
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dtrce (.O(dt_tex_raw_ce[gtr]), .I0(dt_tex_raw_ce_g[gtr >> 2]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_riraw (.O(rst_inv_raw[gtr]), .I0(rst_inv_dt_g[gtr >> 2]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_riszt (.O(rst_inv_sz_t[gtr]), .I0(rst_inv_dt_g[gtr >> 2]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_riszs (.O(rst_inv_sz_s[gtr]), .I0(rst_inv_dt_g[gtr >> 2]));
	end
	for (gtr = 0; gtr < 8; gtr = gtr + 1) begin : g_dsr_ce
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dsrce (.O(dt_samp_raw_ce[gtr]), .I0(dt_samp_raw_go_b));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_risraw (.O(rst_inv_sraw[gtr]), .I0(rst_inv_dt_g[gtr >> 1]));
	end
	for (gtr = 0; gtr < 40; gtr = gtr + 1) begin : g_dt_crd_rst
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ricrd (.O(rst_inv_crd[gtr]), .I0(rst_inv_crd_g[gtr / 10]));
	end
	endgenerate
`else
	assign rst_inv_tu_va = rst_inv_tu_dt;
	assign dt_tex_raw_go_b = dt_tex_raw_go;
	assign dt_samp_raw_go_b = dt_samp_raw_go;
	assign dt_samp_meta_ce  = dt_samp_raw_go;
	assign dt_mip_wh_ld_w = dt_mip_wh_ld;
	assign dt_mip_wh_ld_h = dt_mip_wh_ld;
	assign dt_tex_meta_ce = {2{dt_tex_raw_go}};
	assign dt_tex_raw_ce_g = {4{dt_tex_raw_go}};
	assign dt_tex_raw_ce = {16{dt_tex_raw_go}};
	assign dt_samp_raw_ce = {8{dt_samp_raw_go}};
	assign rst_inv_dt_g = {4{rst_inv_tu_dt}};
	assign rst_inv_raw = {16{rst_inv_tu_dt}};
	assign rst_inv_sraw = {8{rst_inv_tu_dt}};
	assign rst_inv_sz_t = {16{rst_inv_tu_dt}};
	assign rst_inv_sz_s = {16{rst_inv_tu_dt}};
	assign rst_inv_crd_g = {4{rst_inv_tu_dt}};
	assign rst_inv_crd = {40{rst_inv_tu_dt}};
	assign dt_mip_sum_ce = {3{dt_st == DT_MIP_SUM}};
	assign dt_mip_s0b_ce = {3{dt_st == DT_MIP_S0B}};
	assign dt_req_va_ce = {4{dt_req_active}};
	assign dt_fault_ce = {4{dt_fault_go}};
	assign dt_mip_wh_ce = {4{dt_mip_wh_en}};
	assign dt_mip_s1_ce = {3{dt_st == DT_MIP_S1}};
`endif
	always @(posedge clk or posedge rst_inv_tu_va) begin
		if (rst_inv_tu_va) begin
			for (dt_bp = 0; dt_bp < 2; dt_bp = dt_bp + 1)
				for (dt_s = 0; dt_s < 8; dt_s = dt_s + 1) begin
					tex_tbl_va_nz[dt_bp][dt_s] <= 1'b0;
					samp_tbl_va_nz[dt_bp][dt_s] <= 1'b0;
				end
		end else begin
			if (tu_sess_rst_tbl[0]) begin : g_tu_sr0
				integer tj;
				for (tj = 0; tj < 8; tj = tj + 1) tex_tbl_va_nz[0][tj] <= 1'b0;
			end
			if (tu_sess_rst_tbl[1]) begin : g_tu_sr1
				integer tj;
				for (tj = 0; tj < 8; tj = tj + 1) tex_tbl_va_nz[1][tj] <= 1'b0;
			end
			if (tu_sess_rst_tbl[2]) begin : g_tu_sr2
				integer tj;
				for (tj = 0; tj < 8; tj = tj + 1) samp_tbl_va_nz[0][tj] <= 1'b0;
			end
			if (tu_sess_rst_tbl[3]) begin : g_tu_sr3
				integer tj;
				for (tj = 0; tj < 8; tj = tj + 1) samp_tbl_va_nz[1][tj] <= 1'b0;
			end
			if (tva_en0 && !dbc_g[2]) tex_tbl_va_nz[0][desc_bind_set] <= (desc_bind_va_t0 != 64'd0);
			if (tva_en1 && dbc_g[2])  tex_tbl_va_nz[1][desc_bind_set] <= (desc_bind_va_t1 != 64'd0);
			if (sva_en0 && !dbc_g[3]) samp_tbl_va_nz[0][desc_bind_set] <= (desc_bind_va_s0 != 64'd0);
			if (sva_en1 && dbc_g[3])  samp_tbl_va_nz[1][desc_bind_set] <= (desc_bind_va_s1 != 64'd0);
		end
	end
	always @(posedge clk) begin
		if (dt_idle_ce[0]) begin
			dt_op       <= tx_op;
			dt_op_addr  <= tx_op;
			dt_vs       <= tx_vs;
			dt_cs       <= tx_cs_misc[0];
			dt_mask     <= tx_mask;
		end
		if (dt_idle_ce[54]) begin
			dt_op_null    <= tx_op[1:0];
			dt_op_null_b1 <= tx_op[1:0];
			dt_op_null_b2 <= tx_op[1:0];
			dt_op_null_b3 <= tx_op[1:0];
		end
		if (dt_chk_wr_b[0]) begin
			dt_wr_cnt   <= 3'd0; dt_wr_cnt_b <= 3'd0; dt_wr_cnt_b1 <= 3'd0;
		end else if (dt_tex_raw_go || dt_samp_raw_go || (dt_tex_wr_cnt_r[0] && dt_wr_cnt_u2 == 3'd6)) begin
			dt_wr_cnt   <= 3'd0; dt_wr_cnt_b <= 3'd0; dt_wr_cnt_b1 <= 3'd0;
		end else if (dt_tex_wr_cnt_r[0]) begin
			dt_wr_cnt   <= dt_wr_cnt_next; dt_wr_cnt_b <= dt_wr_cnt_next; dt_wr_cnt_b1 <= dt_wr_cnt_next;
		end else if (dt_samp_wr_cnt_b[0] && dt_wr_cnt_u2 != 3'd1) begin
			dt_wr_cnt   <= 3'd1; dt_wr_cnt_b <= 3'd1; dt_wr_cnt_b1 <= 3'd1;
		end
		if (dt_chk_wr_b[0]) begin
			dt_wr_cnt_u <= 3'd0; dt_wr_cnt_u_b <= 3'd0; dt_wr_cnt_u2 <= 3'd0; dt_wr_cnt_b2 <= 3'd0; dt_wr_cnt_b3 <= 3'd0;
		end else if (dt_tex_raw_go || dt_samp_raw_go || (dt_tex_wr_cnt_r[2] && dt_wr_cnt_u2 == 3'd6)) begin
			dt_wr_cnt_u <= 3'd0; dt_wr_cnt_u_b <= 3'd0; dt_wr_cnt_u2 <= 3'd0; dt_wr_cnt_b2 <= 3'd0; dt_wr_cnt_b3 <= 3'd0;
		end else if (dt_tex_wr_cnt_r[2]) begin
			dt_wr_cnt_u <= dt_wr_cnt_next; dt_wr_cnt_u_b <= dt_wr_cnt_next_b; dt_wr_cnt_u2 <= dt_wr_cnt_next; dt_wr_cnt_b2 <= dt_wr_cnt_next_b; dt_wr_cnt_b3 <= dt_wr_cnt_next_b;
		end else if (dt_samp_wr_cnt_b[0] && dt_wr_cnt_u2 != 3'd1) begin
			dt_wr_cnt_u <= 3'd1; dt_wr_cnt_u_b <= 3'd1; dt_wr_cnt_u2 <= 3'd1; dt_wr_cnt_b2 <= 3'd1; dt_wr_cnt_b3 <= 3'd1;
		end
		if (dt_chk_wr_b[1]) begin
			dt_wr_cnt_c <= 3'd0; dt_wr_cnt_d <= 3'd0; dt_wr_cnt_d1 <= 3'd0;
		end else if (dt_tex_raw_go || dt_samp_raw_go || (dt_tex_wr_cnt_r[1] && dt_wr_cnt_u3 == 3'd6)) begin
			dt_wr_cnt_c <= 3'd0; dt_wr_cnt_d <= 3'd0; dt_wr_cnt_d1 <= 3'd0;
		end else if (dt_tex_wr_cnt_r[1]) begin
			dt_wr_cnt_c <= dt_wr_cnt_next_c; dt_wr_cnt_d <= dt_wr_cnt_next_c; dt_wr_cnt_d1 <= dt_wr_cnt_next_c;
		end else if (dt_samp_wr_cnt_b[1] && dt_wr_cnt_u3 != 3'd1) begin
			dt_wr_cnt_c <= 3'd1; dt_wr_cnt_d <= 3'd1; dt_wr_cnt_d1 <= 3'd1;
		end
		if (dt_chk_wr_b[1]) begin
			dt_wr_cnt_u3 <= 3'd0; dt_wr_cnt_uc <= 3'd0; dt_wr_cnt_uc_b <= 3'd0; dt_wr_cnt_d2 <= 3'd0; dt_wr_cnt_d3 <= 3'd0;
		end else if (dt_tex_raw_go || dt_samp_raw_go || (dt_tex_wr_cnt_r[3] && dt_wr_cnt_u3 == 3'd6)) begin
			dt_wr_cnt_u3 <= 3'd0; dt_wr_cnt_uc <= 3'd0; dt_wr_cnt_uc_b <= 3'd0; dt_wr_cnt_d2 <= 3'd0; dt_wr_cnt_d3 <= 3'd0;
		end else if (dt_tex_wr_cnt_r[3]) begin
			dt_wr_cnt_u3 <= dt_wr_cnt_next_cb; dt_wr_cnt_uc <= dt_wr_cnt_next_c; dt_wr_cnt_uc_b <= dt_wr_cnt_next_cb; dt_wr_cnt_d2 <= dt_wr_cnt_next_cb; dt_wr_cnt_d3 <= dt_wr_cnt_next_cb;
		end else if (dt_samp_wr_cnt_b[1] && dt_wr_cnt_u3 != 3'd1) begin
			dt_wr_cnt_u3 <= 3'd1; dt_wr_cnt_uc <= 3'd1; dt_wr_cnt_uc_b <= 3'd1; dt_wr_cnt_d2 <= 3'd1; dt_wr_cnt_d3 <= 3'd1;
		end
		if (dt_st == DT_SAMP_REQ) begin
			for (isw = 0; isw < 8; isw = isw + 1)
				dt_samp_wsel_r[isw] <= dt_samp_byte_addr[LINE_SHIFT-1:4];
		end
		if (dt_samp_meta_ce) begin
			dt_samp_vs  <= dt_vs;
			dt_samp_cs  <= dt_cs;
			dt_samp_idx <= dt_samp;
		end
		if (dt_idle_ce[1])  dt_slot <= tx_slot;
		if (dt_idle_ce[53]) dt_samp <= tx_samp_slot;
		if (dt_idle_ce[2]) begin
			dt_tex_va_r[3:0]    <= tex_tbl_va_w[tx_cs_t[0]][tx_slot_b[0]][0][3:0];
			dt_tex_va_r[7:4]    <= tex_tbl_va_w[tx_cs_t[1]][tx_slot_b[1]][0][7:4];
			dt_tex_va_r[11:8]   <= tex_tbl_va_w[tx_cs_t[2]][tx_slot_b[2]][0][11:8];
			dt_tex_va_r[15:12]  <= tex_tbl_va_w[tx_cs_t[3]][tx_slot_b[3]][0][15:12];
		end
		if (dt_idle_ce[3]) begin
			dt_tex_va_r[19:16]  <= tex_tbl_va_w[tx_cs_t[4]][tx_slot_b[4]][1][3:0];
			dt_tex_va_r[23:20]  <= tex_tbl_va_w[tx_cs_t[5]][tx_slot_b[5]][1][7:4];
			dt_tex_va_r[27:24]  <= tex_tbl_va_w[tx_cs_t[6]][tx_slot_b[6]][1][11:8];
			dt_tex_va_r[31:28]  <= tex_tbl_va_w[tx_cs_t[7]][tx_slot_b[7]][1][15:12];
		end
		if (dt_idle_ce[4]) begin
			dt_tex_va_r[35:32]  <= tex_tbl_va_w[tx_cs_t[8]][tx_slot_b[8]][2][3:0];
			dt_tex_va_r[39:36]  <= tex_tbl_va_w[tx_cs_t[9]][tx_slot_b[9]][2][7:4];
			dt_tex_va_r[43:40]  <= tex_tbl_va_w[tx_cs_t[10]][tx_slot_b[10]][2][11:8];
			dt_tex_va_r[47:44]  <= tex_tbl_va_w[tx_cs_t[11]][tx_slot_b[11]][2][15:12];
		end
		if (dt_idle_ce[5]) begin
			dt_tex_va_r[51:48]  <= tex_tbl_va_w[tx_cs_t[12]][tx_slot_b[12]][3][3:0];
			dt_tex_va_r[55:52]  <= tex_tbl_va_w[tx_cs_t[13]][tx_slot_b[13]][3][7:4];
			dt_tex_va_r[59:56]  <= tex_tbl_va_w[tx_cs_t[14]][tx_slot_b[14]][3][11:8];
			dt_tex_va_r[63:60]  <= tex_tbl_va_w[tx_cs_t[15]][tx_slot_b[15]][3][15:12];
		end
		if (dt_idle_ce[6]) begin
			dt_samp_va_r[3:0]   <= samp_tbl_va_w[tx_cs_s[0]][tx_samp_b[0]][0][3:0];
			dt_samp_va_r[7:4]   <= samp_tbl_va_w[tx_cs_s[1]][tx_samp_b[1]][0][7:4];
			dt_samp_va_r[11:8]  <= samp_tbl_va_w[tx_cs_s[2]][tx_samp_b[2]][0][11:8];
			dt_samp_va_r[15:12] <= samp_tbl_va_w[tx_cs_s[3]][tx_samp_b[3]][0][15:12];
		end
		if (dt_idle_ce[7]) begin
			dt_samp_va_r[19:16] <= samp_tbl_va_w[tx_cs_s[4]][tx_samp_b[4]][1][3:0];
			dt_samp_va_r[23:20] <= samp_tbl_va_w[tx_cs_s[5]][tx_samp_b[5]][1][7:4];
			dt_samp_va_r[27:24] <= samp_tbl_va_w[tx_cs_s[6]][tx_samp_b[6]][1][11:8];
			dt_samp_va_r[31:28] <= samp_tbl_va_w[tx_cs_s[7]][tx_samp_b[7]][1][15:12];
		end
		if (dt_idle_ce[8]) begin
			dt_samp_va_r[35:32] <= samp_tbl_va_w[tx_cs_s[8]][tx_samp_b[8]][2][3:0];
			dt_samp_va_r[39:36] <= samp_tbl_va_w[tx_cs_s[9]][tx_samp_b[9]][2][7:4];
			dt_samp_va_r[43:40] <= samp_tbl_va_w[tx_cs_s[10]][tx_samp_b[10]][2][11:8];
			dt_samp_va_r[47:44] <= samp_tbl_va_w[tx_cs_s[11]][tx_samp_b[11]][2][15:12];
		end
		if (dt_idle_ce[9]) begin
			dt_samp_va_r[51:48] <= samp_tbl_va_w[tx_cs_s[12]][tx_samp_b[12]][3][3:0];
			dt_samp_va_r[55:52] <= samp_tbl_va_w[tx_cs_s[13]][tx_samp_b[13]][3][7:4];
			dt_samp_va_r[59:56] <= samp_tbl_va_w[tx_cs_s[14]][tx_samp_b[14]][3][11:8];
			dt_samp_va_r[63:60] <= samp_tbl_va_w[tx_cs_s[15]][tx_samp_b[15]][3][15:12];
		end
		if (dt_idle_ce[10]) begin
			dt_tex_sz_r[3:0]   <= tex_tbl_sz[tx_cs_sz[0]][tx_slot_b[16]][3:0];
			dt_tex_sz_r[7:4]   <= tex_tbl_sz[tx_cs_sz[1]][tx_slot_b[17]][7:4];
			dt_tex_sz_r[11:8]  <= tex_tbl_sz[tx_cs_sz[2]][tx_slot_b[18]][11:8];
			dt_tex_sz_r[15:12] <= tex_tbl_sz[tx_cs_sz[3]][tx_slot_b[19]][15:12];
		end
		if (dt_idle_ce[56]) begin
			dt_samp_sz_r[1:0]  <= samp_tbl_sz[tx_cs_sz[4]][tx_samp_b[16]][1:0];
			dt_samp_sz_r[3:2]  <= samp_tbl_sz[tx_cs_sz_4b][tx_samp_b[16]][3:2];
			dt_samp_sz_r[7:4]  <= samp_tbl_sz[tx_cs_sz[5]][tx_samp_b[17]][7:4];
			dt_samp_sz_r[11:8] <= samp_tbl_sz[tx_cs_sz[6]][tx_samp_b[18]][11:8];
			dt_samp_sz_r[15:12]<= samp_tbl_sz[tx_cs_sz[7]][tx_samp_b[19]][15:12];
			dt_tex_va_nz_r     <= tex_tbl_va_nz[tx_cs_misc[0]][tx_slot_b[16]];
			dt_samp_va_nz_r    <= samp_tbl_va_nz[tx_cs_misc[1]][tx_samp_b[16]];
			dt_tex_hit_r       <= dt_tex_hit_in;
			dt_samp_hit_r      <= dt_samp_hit_in;
			dt_need_samp_r     <= dt_need_samp;
		end
		if (dt_idle_ce[11]) dt_tex_sz_need_r  <= dt_tex_sz_need;
		if (dt_idle_ce[57]) dt_samp_sz_need_r <= dt_samp_sz_need;
		if (dt_idle_ce[58]) begin dt_tag <= tx_tag; dt_last <= tx_last; end
		if (dt_idle_ce[52]) dt_off <= tx_off;
		if (dt_tex_meta_ce[0]) begin
			dt_tex_idx <= dt_slot;
		end
		if (dt_tex_meta_ce[1]) begin
			dt_tex_row_nz_r   <= (dt_rsp_raw_w[159:128] != 32'd0);
			dt_tex_row_nz_b_r <= (dt_rsp_raw_w[159:128] != 32'd0);
			dt_tex_sl_nz_r    <= (dt_rsp_raw_w[191:160] != 32'd0);
			dt_tex_sl_nz_b_r  <= (dt_rsp_raw_w[191:160] != 32'd0);
			dt_tex_vs         <= dt_vs;
			dt_tex_cs         <= dt_cs;
		end
		if (dt_mip_sum_ce[0]) dt_mip_w_eff_r   <= dt_mip_w_eff;
		if (dt_mip_sum_ce[1]) dt_mip_w_eff_b_r <= dt_mip_w_eff;
		if (dt_mip_sum_ce[2]) begin
			dt_mip_fmt_cls_r    <= tu_fmt_row_cls(dt_tex_raw[119:112]);
			dt_mip_fmt_cls_a2_r <= tu_fmt_row_cls(dt_tex_raw[119:112]);
			dt_mip_fmt_cls_b_r  <= tu_fmt_row_cls(dt_tex_raw[119:112]);
		end
		if (dt_mip_s0b_ce[0]) dt_mip_row_raw_r[15:0]  <= dt_mip_row_raw_ms[15:0];
		if (dt_mip_s0b_ce[1]) dt_mip_row_raw_r[31:16] <= dt_mip_row_raw_ms[31:16];
		if (dt_mip_s0b_ce[2]) dt_h_eff_r              <= dt_h_eff;
		if (dt_mip_s1_ce[0]) dt_row_eff_r[15:0]  <= dt_mip_row_eff[15:0];
		if (dt_mip_s1_ce[1]) dt_row_eff_r[23:16] <= dt_mip_row_eff[23:16];
		if (dt_mip_s1_ce[2]) dt_row_eff_r[31:24] <= dt_mip_row_eff[31:24];
		if (dt_mip_wh_ce[0]) dt_mip_w[7:0]  <= dt_mip_wh_ld_w ? dt_rsp_raw_w[71:64] : ((dt_mip_w[15:1] != 15'd0) ? dt_mip_w[8:1] : 8'd1);
		if (dt_mip_wh_ce[1]) dt_mip_w[15:8] <= dt_mip_wh_ld_w ? dt_rsp_raw_w[79:72] : {1'b0, dt_mip_w[15:9]};
		if (dt_mip_wh_ce[2]) dt_mip_h[7:0]  <= dt_mip_wh_ld_h ? dt_rsp_raw_w[87:80] : ((dt_mip_h[15:1] != 15'd0) ? dt_mip_h[8:1] : 8'd1);
		if (dt_mip_wh_ce[3]) dt_mip_h[15:8] <= dt_mip_wh_ld_h ? dt_rsp_raw_w[95:88] : {1'b0, dt_mip_h[15:9]};
		if (dt_req_va_ce[0]) dt_req_va_r[15:0]  <= dt_cur_byte_addr[15:0];
		if (dt_req_va_ce[1]) dt_req_va_r[31:16] <= dt_cur_byte_addr[31:16];
		if (dt_req_va_ce[2]) dt_req_va_r[47:32] <= dt_cur_byte_addr[47:32];
		if (dt_req_va_ce[3]) dt_req_va_r[63:48] <= dt_cur_byte_addr[63:48];
	end
	always @(posedge clk or posedge rst_inv_tu_dt) begin
		if (rst_inv_tu_dt) begin
			dt_fault_addr <= 64'd0;
		end else begin
			if (dt_fault_ce[0]) dt_fault_addr[15:0]  <= dt_req_va_r[15:0];
			if (dt_fault_ce[1]) dt_fault_addr[31:16] <= dt_req_va_r[31:16];
			if (dt_fault_ce[2]) dt_fault_addr[47:32] <= dt_req_va_r[47:32];
			if (dt_fault_ce[3]) dt_fault_addr[63:48] <= dt_req_va_r[63:48];
		end
	end
	genvar gtr_l, gcrd_l;
	generate
	for (gtr_l = 0; gtr_l < 16; gtr_l = gtr_l + 1) begin : g_tex_raw_ff
		always @(posedge clk or posedge rst_inv_raw[gtr_l]) begin
			if (rst_inv_raw[gtr_l])       dt_tex_raw[gtr_l*16 +: 16] <= 16'd0;
			else if (dt_tex_raw_ce[gtr_l]) dt_tex_raw[gtr_l*16 +: 16] <= dt_rsp_raw_w[gtr_l*16 +: 16];
		end
	end
	for (gtr_l = 0; gtr_l < 8; gtr_l = gtr_l + 1) begin : g_samp_raw_ff
		always @(posedge clk or posedge rst_inv_sraw[gtr_l]) begin
			if (rst_inv_sraw[gtr_l])       dt_samp_raw[gtr_l*16 +: 16] <= 16'd0;
			else if (dt_samp_raw_ce[gtr_l]) dt_samp_raw[gtr_l*16 +: 16] <= rsp_rdata[{dt_samp_wsel_r[gtr_l], 7'd0} + 16*gtr_l +: 16];
		end
	end
	for (gcrd_l = 0; gcrd_l < 40; gcrd_l = gcrd_l + 1) begin : g_dt_crd_ff
		always @(posedge clk or posedge rst_inv_crd[gcrd_l]) begin
			if (rst_inv_crd[gcrd_l])           dt_coord[gcrd_l*16 +: 16] <= 16'd0;
			else if (dt_idle_ce[12 + gcrd_l])  dt_coord[gcrd_l*16 +: 16] <= tx_coord[gcrd_l*16 +: 16];
		end
	end
	endgenerate
	genvar gsz_c, gsz_s;
	generate
	for (gsz_c = 0; gsz_c < 2; gsz_c = gsz_c + 1) begin : g_sz_c
		wire dbv_sz, dbk_sz, dbc_sz;
		wire [2:0] dbs_sz;
`ifdef SYNTH_KINTEX7
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbvsz (.O(dbv_sz), .I0(desc_bind_valid));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbksz (.O(dbk_sz), .I0(desc_bind_kind));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbcsz (.O(dbc_sz), .I0(dbc_g[0]));
		genvar gdsz;
		for (gdsz = 0; gdsz < 3; gdsz = gdsz + 1) begin : g_dbs_sz
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dbssz (.O(dbs_sz[gdsz]), .I0(desc_bind_set[gdsz]));
		end
`else
		assign dbv_sz = desc_bind_valid; assign dbk_sz = desc_bind_kind;
		assign dbc_sz = desc_bind_cs; assign dbs_sz = desc_bind_set;
`endif
		for (gsz_s = 0; gsz_s < 8; gsz_s = gsz_s + 1) begin : g_sz_s
			wire tsz_we = dbv_sz && !dbk_sz && (dbc_sz == gsz_c[0]) && (dbs_sz == gsz_s[2:0]);
			wire ssz_we = dbv_sz &&  dbk_sz && (dbc_sz == gsz_c[0]) && (dbs_sz == gsz_s[2:0]);
			wire [15:0] tsz_din = gsz_c ? desc_bind_size_t1 : desc_bind_size_t0;
			wire [15:0] ssz_din = gsz_c ? desc_bind_size_s1 : desc_bind_size_s0;
			always @(posedge clk or posedge rst_inv_sz_t[gsz_c*8 + gsz_s]) begin
				if (rst_inv_sz_t[gsz_c*8 + gsz_s]) tex_tbl_sz[gsz_c][gsz_s]  <= 16'd0;
				else if (tu_sess_rst_tbl[gsz_c])   tex_tbl_sz[gsz_c][gsz_s]  <= 16'd0;
				else if (tsz_we)                   tex_tbl_sz[gsz_c][gsz_s]  <= tsz_din;
			end
			always @(posedge clk or posedge rst_inv_sz_s[gsz_c*8 + gsz_s]) begin
				if (rst_inv_sz_s[gsz_c*8 + gsz_s])   samp_tbl_sz[gsz_c][gsz_s] <= 16'd0;
				else if (tu_sess_rst_tbl[2 + gsz_c]) samp_tbl_sz[gsz_c][gsz_s] <= 16'd0;
				else if (ssz_we)                     samp_tbl_sz[gsz_c][gsz_s] <= ssz_din;
			end
		end
	end
	endgenerate
	wire [639:0] addr_tx_coord;
	genvar gd_cr;
	generate
	for (gd_cr = 0; gd_cr < 40; gd_cr = gd_cr + 1) begin : g_addr_crd
		assign addr_tx_coord[gd_cr*16 +: 16] = dt_issue_b[gd_cr] ? dt_coord[gd_cr*16 +: 16] : tx_coord[gd_cr*16 +: 16];
	end
	endgenerate

	atg_tu_addr #(
		.ENABLE_BILINEAR(ENABLE_BILINEAR),
		.ENABLE_TRILINEAR(ENABLE_TRILINEAR),
		.ENABLE_3D_CUBE(ENABLE_3D_CUBE),
		.ENABLE_BC(ENABLE_BC),
		.ENABLE_ETC2(ENABLE_ETC2),
		.ENABLE_ANISO(ENABLE_ANISO),
		.ENABLE_SEAMLESS_CUBE(ENABLE_SEAMLESS_CUBE),
		.ENABLE_ARRAY(ENABLE_ARRAY),
		.ENABLE_MSAA(ENABLE_MSAA),
		.ENABLE_FFILT(ENABLE_FFILT)
	) addr (
		.clk(clk), .rst_n(rst_n), .st_we(dt_st_we_b_r[0] ? 1'b1 : st_we),
		.st_idx(dt_st_we_b_r[1] ? dt_st_idx_r : st_idx),
		.st_wdata({dt_st_we_b_r[3] ? dt_st_wdata_r[31:16] : st_wdata[31:16], dt_st_we_b_r[2] ? dt_st_wdata_r[15:0] : st_wdata[15:0]}),
		.desc_busy(desc_busy),
		.tx_valid(addr_tx_valid), .tx_ready(addr_tx_ready), .tx_op(dt_issue_b[40] ? dt_op_addr : tx_op),
		.tx_slot(dt_issue_b[41] ? 6'd0 : tx_slot[5:0]),
		.tx_samp_slot(dt_issue_b[41] ? 6'd0 : tx_samp_slot[5:0]),
		.tx_vs(dt_issue_b[42] ? dt_vs : tx_vs), .tx_mask(dt_issue_b[42] ? dt_mask : tx_mask),
		.tx_coord(addr_tx_coord), .tx_off(dt_issue_b[43] ? dt_off : tx_off),
		.tx_tag(dt_issue_b[44] ? dt_tag : tx_tag),
		.tx_last(dt_issue_b[44] ? dt_last : tx_last),
		.ta_valid(ta_valid), .ta_ready(ta_ready), .ta_addr(ta_addr), .ta_base_hi(ta_base_hi), .ta_addr_cy(ta_addr_cy), .ta_bord(ta_bord),
		.ta_wts(ta_wts), .ta_tag(ta_tag), .ta_mask(ta_mask), .ta_ctl(ta_ctl), .ta_bcol_idx(ta_bcol_idx), .ta_value(ta_value),
		.ta_last(ta_last)
	);

`ifndef SYNTH_ASIC
	(* keep_hierarchy = "yes" *)
`endif
	atg_tu_cache #(
		.ADDR_W(ADDR_W),
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.TC_BYTES(L1_CACHE_KB * 1024),
		.NBANKS(L1_BANKS),
		.CTL_W(54)
	) cache (
		.clk(clk), .rst_n(rst_n), .inv(inv_cache),
		.ta_valid(ta_valid), .ta_ready(ta_ready), .ta_addr(ta_addr), .ta_base_hi(ta_base_hi), .ta_addr_cy(ta_addr_cy), .ta_bord(ta_bord),
		.ta_wts(ta_wts), .ta_tag(ta_tag), .ta_mask(ta_mask), .ta_ctl({ta_bcol_idx, ta_ctl}), .ta_value(ta_value),
		.ta_last(ta_last),
		.tc_valid(tc_valid), .tc_ready(tc_ready), .tc_texels(tc_texels), .tc_bord(tc_bord),
		.tc_lo(tc_lo), .tc_wts(tc_wts),
		.tc_tag(tc_tag), .tc_mask(tc_mask), .tc_ctl(tc_ctl_ext), .tc_value(tc_value), .tc_last(tc_last),
		.req_valid(cache_req_valid), .req_ready(cache_req_ready), .req_write(cache_req_write), .req_line(cache_req_line), .req_be(cache_req_be), .req_wdata(cache_req_wdata), .req_tag(cache_req_tag), .rsp_valid(rsp_valid && !rsp_tag[7]), .rsp_write(rsp_write), .rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata), .rsp_error(rsp_error)
	);

	/* The two paths: passes are dispatched to the appropriate filter path
	 * (filter for 8-bit/UNORM8, ffilt for fp32) without mutual idle waiting.
	 * An in-order commit FIFO records the issue sequence of quads so that
	 * results from both paths return to the SU in strictly in-order fashion. */
	wire u_ready, f_ready, u_idle, f_idle;
	wire u_tr_valid, u_tr_ready, u_tr_last;
	wire [15:0] u_tr_tag;
	wire [511:0] u_tr_data;

	wire f_tr_valid_raw, f_tr_ready_raw, f_tr_last_raw;
	wire [15:0] f_tr_tag_raw;
	wire [511:0] f_tr_data_raw;

	wire [528:0] f_fifo_out;
	wire f_tr_valid, f_tr_ready, f_tr_last;
	wire [15:0] f_tr_tag;
	wire [511:0] f_tr_data;
	wire [2:0] f_fifo_count;
	wire f_fifo_in_ready;

`ifndef SYNTH_ASIC
	(* keep_hierarchy = "yes" *)
`endif
	atg_tu_outq #(.W(529)) u_ffilt_outq (
		.clk(clk), .rst_n(rst_n),
		.in_valid(f_tr_valid_raw),
		.in_ready(f_fifo_in_ready),
		.in_data({f_tr_last_raw, f_tr_tag_raw, f_tr_data_raw}),
		.out_valid(f_tr_valid),
		.out_ready(f_tr_ready),
		.out_data(f_fifo_out),
		.count(f_fifo_count)
	);
	assign f_tr_ready_raw = f_fifo_in_ready;
	assign f_tr_data = f_fifo_out[511:0];
	assign f_tr_tag = f_fifo_out[527:512];
	assign f_tr_last = f_fifo_out[528];

	/* Order FIFO: records the path (0: filter, 1: ffilt) of each committed quad */
	wire f32 = (ENABLE_FFILT != 0) && tc_ctl[20];
	wire [1:0]  f32_ord_g, order_push_ord_g;
	wire [14:0] order_push_ord;
	wire        f32_flt;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_f32og0 (.O(f32_ord_g[0]), .I0(f32));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_f32og1 (.O(f32_ord_g[1]), .I0(f32));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_f32flt (.O(f32_flt),      .I0(f32));
`else
	assign f32_ord_g = {2{f32}};
	assign f32_flt = f32;
`endif
	wire order_in_valid = tc_valid && tc_ready && !tc_ctl[4];
	wire order_out_valid, order_out_ready;
	wire [4:0] order_count;

	/* Inline 16-entry order storage (8-way banked mem for fanout <= 9) + registered head copies */
	(* keep = "true" *) wire rst_sync = !rst_n;
	(* keep = "true", dont_touch = "true" *) reg [3:0] ord_wp [0:7];
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [3:0] ord_wp_q2 [0:7];
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg [3:0] ord_wp_q3 [0:7];
	(* keep = "true", dont_touch = "true" *) reg [3:0] ord_rp [0:7];
	reg [4:0] ord_cnt_r;
	reg       ord_valid_r;
	wire order_in_ready = !ord_cnt_r[4];
	assign order_out_valid = ord_valid_r;
	assign order_count = ord_cnt_r;
	wire [4:0] ord_cnt_inc = ord_cnt_r ^ {&ord_cnt_r[3:0], &ord_cnt_r[2:0], &ord_cnt_r[1:0], ord_cnt_r[0], 1'b1};
	wire [4:0] ord_cnt_dec = ord_cnt_r ^ {!(&ord_cnt_r[3:0]) ? 1'b0 : 1'b1,
	                                      (ord_cnt_r[2:0] == 3'd0), (ord_cnt_r[1:0] == 2'd0), !ord_cnt_r[0], 1'b1};
	(* max_fanout = 16 *) wire order_push = order_in_valid && order_in_ready;
	wire order_pop  = order_out_valid && order_out_ready;
	(* max_fanout = 16 *) wire order_push_w = tc_valid && !tc_ctl[4] && order_in_ready && (f32 ? f_ready : u_ready);
	(* max_fanout = 16 *) wire take_n_cond  = !ord_valid_r || (order_pop && (ord_cnt_r == 5'd1));
	wire [7:0] order_pop_b;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opog0 (.O(order_push_ord_g[0]), .I0(order_push));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opog1 (.O(order_push_ord_g[1]), .I0(order_push));
	genvar gop;
	generate
	for (gop = 0; gop < 8; gop = gop + 1) begin : g_ord_pop_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opb (.O(order_pop_b[gop]), .I0(order_pop));
	end
	for (gop = 0; gop < 15; gop = gop + 1) begin : g_ord_push_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_opord (.O(order_push_ord[gop]), .I0(order_push_ord_g[gop >= 6]));
	end
	endgenerate
`else
	assign order_pop_b = {8{order_pop}};
	assign order_push_ord = {15{order_push}};
`endif
	integer gbi;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			for (gbi = 0; gbi < 8; gbi = gbi + 1) begin
				ord_wp[gbi] <= 4'd0;
				ord_wp_q2[gbi] <= 4'd0;
				ord_wp_q3[gbi] <= 4'd0;
				ord_rp[gbi] <= 4'd0;
			end
			ord_cnt_r   <= 5'd0;
			ord_valid_r <= 1'b0;
		end else begin
			for (gbi = 0; gbi < 4; gbi = gbi + 1) begin
				if (order_push_ord[8])  ord_wp[gbi]        <= ord_wp[gbi] ^ {&ord_wp[gbi][2:0], &ord_wp[gbi][1:0], ord_wp[gbi][0], 1'b1};
				if (order_push_ord[9])  ord_wp[4 + gbi]    <= ord_wp[4 + gbi] ^ {&ord_wp[4 + gbi][2:0], &ord_wp[4 + gbi][1:0], ord_wp[4 + gbi][0], 1'b1};
				if (order_push_ord[11]) ord_wp_q2[gbi]     <= ord_wp_q2[gbi] ^ {&ord_wp_q2[gbi][2:0], &ord_wp_q2[gbi][1:0], ord_wp_q2[gbi][0], 1'b1};
				if (order_push_ord[12]) ord_wp_q2[4 + gbi] <= ord_wp_q2[4 + gbi] ^ {&ord_wp_q2[4 + gbi][2:0], &ord_wp_q2[4 + gbi][1:0], ord_wp_q2[4 + gbi][0], 1'b1};
				if (order_push_ord[13]) ord_wp_q3[gbi]     <= ord_wp_q3[gbi] ^ {&ord_wp_q3[gbi][2:0], &ord_wp_q3[gbi][1:0], ord_wp_q3[gbi][0], 1'b1};
				if (order_push_ord[14]) ord_wp_q3[4 + gbi] <= ord_wp_q3[4 + gbi] ^ {&ord_wp_q3[4 + gbi][2:0], &ord_wp_q3[4 + gbi][1:0], ord_wp_q3[4 + gbi][0], 1'b1};
			end
			for (gbi = 0; gbi < 8; gbi = gbi + 1) begin
				if (order_pop_b[gbi])  ord_rp[gbi] <= ord_rp[gbi] ^ {&ord_rp[gbi][2:0], &ord_rp[gbi][1:0], ord_rp[gbi][0], 1'b1};
			end
			if (order_push_ord[10] && !order_pop) begin
				ord_cnt_r   <= ord_cnt_inc;
				ord_valid_r <= 1'b1;
			end else if (!order_push_ord[10] && order_pop) begin
				ord_cnt_r   <= ord_cnt_dec;
				if (ord_cnt_r == 5'd1)
					ord_valid_r <= 1'b0;
			end
		end
	end
	wire [67:0] ord_path_rep;
	(* keep = "true", dont_touch = "true" *) reg [15:0] ord_mem [0:7];
	genvar gb, gof;
	generate
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_ord_bank
			wire [3:0] wp_n    = ord_wp[gb];
			wire [3:0] wp_n_q2 = ord_wp_q2[gb];
			wire [3:0] wp_n_q3 = ord_wp_q3[gb];
			wire [3:0] rp_n = ord_rp[gb] ^ {&ord_rp[gb][2:0], &ord_rp[gb][1:0], ord_rp[gb][0], 1'b1};
			wire       mem_rd = ord_mem[gb][rp_n];
			wire       f32_b0, f32_b1, order_push_w_b;
			wire       take_n = order_push_w_b && take_n_cond;
`ifdef SYNTH_KINTEX7
			(* keep = "true", dont_touch = "true" *) LUT6 #(.INIT(64'h2020_0020_2000_0000)) u_opwb (
				.O(order_push_w_b), .I0(tc_valid), .I1(tc_ctl[4]), .I2(order_in_ready), .I3(f32), .I4(f_ready), .I5(u_ready)
			);
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_f32b0 (.O(f32_b0), .I0(f32_ord_g[gb >> 2]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_f32b1 (.O(f32_b1), .I0(f32_ord_g[gb >> 2]));
`else
			assign order_push_w_b = order_push_w;
			assign f32_b0 = f32;
			assign f32_b1 = f32;
`endif
			always @(posedge clk) begin
				if (order_push_ord[gb] && !wp_n[3])               ord_mem[gb][{1'b0, wp_n[2:0]}]       <= f32_b0;
				if (order_push_ord[gb] &&  wp_n_q2[3:2] == 2'b10) ord_mem[gb][{2'b10, wp_n_q2[1:0]}]   <= f32_b0;
				if (order_push_ord[gb] &&  wp_n_q3[3:2] == 2'b11) ord_mem[gb][{2'b11, wp_n_q3[1:0]}]   <= f32_b0;
			end
			for (gof = 0; gof < 9; gof = gof + 1) begin : g_ord_rep
				localparam integer BIT_IDX = gb * 9 + gof;
				if (BIT_IDX < 68) begin : g_bit
					(* keep = "true", dont_touch = "true" *) reg head_bit;
					always @(posedge clk or posedge rst_sync) begin
						if (rst_sync)
							head_bit <= 1'b0;
						else if (take_n)
							head_bit <= f32_b1;
						else if (order_pop_b[gb])
							head_bit <= mem_rd;
					end
					assign ord_path_rep[BIT_IDX] = head_bit;
				end
			end
		end
	endgenerate

	wire order_can_take = tc_ctl[4] || order_in_ready;
	assign tc_ready = (f32 ? f_ready : u_ready) && order_can_take;

`ifndef SYNTH_ASIC
	(* keep_hierarchy = "yes" *)
`endif
	atg_tu_filter #(
		.ENABLE_BILINEAR(ENABLE_BILINEAR)
	) filter (
		.clk(clk), .rst_n(rst_n),
		.tc_valid(tc_valid && !f32_flt && order_can_take), .tc_ready(u_ready), .tc_texels(tc_texels),
		.tc_wts(tc_wts), .tc_tag(tc_tag), .tc_mask(tc_mask), .tc_ctl(tc_ctl),
		.tc_value(tc_value), .tc_last(tc_last), .idle(u_idle),
		.tr_valid(u_tr_valid), .tr_ready(u_tr_ready), .tr_tag(u_tr_tag), .tr_data(u_tr_data),
		.tr_last(u_tr_last)
	);

	wire [127:0] bcol_custom_w;
	wire [1:0]   bcol_sel0_g, bcol_sel1_g;
	wire [31:0]  bcol_sel0, bcol_sel1;
	wire [15:0]  bcol_sel2;
	wire [7:0]   bcol_sel3;
`ifdef SYNTH_KINTEX7
	genvar gbc;
	generate
	for (gbc = 0; gbc < 2; gbc = gbc + 1) begin : g_bcol_sg
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bs0g (.O(bcol_sel0_g[gbc]), .I0(tc_ctl_ext[50]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bs1g (.O(bcol_sel1_g[gbc]), .I0(tc_ctl_ext[51]));
	end
	for (gbc = 0; gbc < 32; gbc = gbc + 1) begin : g_bcol_s01
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bs0 (.O(bcol_sel0[gbc]), .I0(bcol_sel0_g[gbc >> 4]));
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bs1 (.O(bcol_sel1[gbc]), .I0(bcol_sel1_g[gbc >> 4]));
	end
	for (gbc = 0; gbc < 16; gbc = gbc + 1) begin : g_bcol_s2
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bs2 (.O(bcol_sel2[gbc]), .I0(tc_ctl_ext[52]));
	end
	for (gbc = 0; gbc < 8; gbc = gbc + 1) begin : g_bcol_s3
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_bs3 (.O(bcol_sel3[gbc]), .I0(tc_ctl_ext[53]));
	end
	for (gbc = 0; gbc < 128; gbc = gbc + 1) begin : g_bcol_mux
		wire [5:0] bcol_rd_idx = {bcol_sel3[gbc >> 4], bcol_sel2[gbc >> 3], bcol_sel1[gbc >> 2], bcol_sel0[gbc >> 2], gbc[6:5]};
		assign bcol_custom_w[gbc] = bcol_tbl[bcol_rd_idx][gbc % 32];
	end
	endgenerate
`else
	assign bcol_sel0 = {32{tc_ctl_ext[50]}};
	assign bcol_sel1 = {32{tc_ctl_ext[51]}};
	assign bcol_sel2 = {16{tc_ctl_ext[52]}};
	assign bcol_sel3 = {8{tc_ctl_ext[53]}};
	assign bcol_custom_w = {bcol_tbl[{tc_ctl_ext[53:50], 2'd3}], bcol_tbl[{tc_ctl_ext[53:50], 2'd2}], bcol_tbl[{tc_ctl_ext[53:50], 2'd1}], bcol_tbl[{tc_ctl_ext[53:50], 2'd0}]};
`endif

	generate
	if (ENABLE_FFILT != 0) begin : g_ffilt
`ifndef SYNTH_ASIC
		(* keep_hierarchy = "yes" *)
`endif
		atg_tu_ffilt ffilt (
			.clk(clk), .rst_n(rst_n),
			.tc_valid(tc_valid && f32_flt && order_can_take), .tc_ready(f_ready), .tc_texels(tc_texels),
			.tc_bord(tc_bord), .tc_lo(tc_lo), .tc_wts(tc_wts), .tc_tag(tc_tag), .tc_mask(tc_mask),
			.tc_ctl(tc_ctl), .i_bcol_custom(bcol_custom_w),
			.tc_last(tc_last), .idle(f_idle),
			.tr_valid(f_tr_valid_raw), .tr_ready(f_tr_ready_raw), .tr_tag(f_tr_tag_raw), .tr_data(f_tr_data_raw),
			.tr_last(f_tr_last_raw)
		);
	end else begin : g_no_ffilt
		assign f_ready = 1'b1;
		assign f_idle = 1'b1;
		assign f_tr_valid_raw = 1'b0;
		assign f_tr_tag_raw = 16'd0;
		assign f_tr_data_raw = 512'd0;
		assign f_tr_last_raw = 1'b0;
	end
	endgenerate

	/* In-order return based on order_fifo (using replicated scalar FFs per 8b slice) */
	wire dt_null_active = (dt_st == DT_NULL) && !order_out_valid && !ta_valid && !tc_valid && u_idle && f_idle;
	wire [3:0]  dt_null_act_g;
	wire [31:0] dt_null_act_b;
	wire        dt_null_act_tr;
`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dnatr (.O(dt_null_act_tr), .I0(dt_null_active));
	genvar gdna;
	generate
	for (gdna = 0; gdna < 4; gdna = gdna + 1) begin : g_dna_g
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dnag (.O(dt_null_act_g[gdna]), .I0(dt_null_active));
	end
	for (gdna = 0; gdna < 32; gdna = gdna + 1) begin : g_dna_buf
		(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_dnab (.O(dt_null_act_b[gdna]), .I0(dt_null_act_g[gdna >> 3]));
	end
	endgenerate
`else
	assign dt_null_act_g = {4{dt_null_active}};
	assign dt_null_act_b = {32{dt_null_active}};
	assign dt_null_act_tr = dt_null_active;
`endif
	wire [511:0] dt_null_data = {
		(dt_op_null_b3 == 2'd3) ? 128'd0 : {32'h3F800000, 32'd0, 32'd0, 32'd0},
		(dt_op_null_b2 == 2'd3) ? 128'd0 : {32'h3F800000, 32'd0, 32'd0, 32'd0},
		(dt_op_null_b1 == 2'd3) ? 128'd0 : {32'h3F800000, 32'd0, 32'd0, 32'd0},
		(dt_op_null    == 2'd3) ? 128'd0 : {32'h3F800000, 32'd0, 32'd0, 32'd0}
	};
	wire cur_is_f32 = ord_path_rep[66];
	genvar gs;
	generate
	for (gs = 0; gs < 64; gs = gs + 1) begin : g_tr_mux
		assign tr_data[gs*8 +: 8] = dt_null_act_b[gs >> 1] ? dt_null_data[gs*8 +: 8] :
			(ord_path_rep[gs] ? f_tr_data[gs*8 +: 8] : u_tr_data[gs*8 +: 8]);
	end
	endgenerate
	assign tr_valid = dt_null_active || (order_out_valid && (ord_path_rep[66] ? f_tr_valid : u_tr_valid));
	assign tr_tag[7:0]  = dt_null_act_tr ? dt_tag[7:0]  : (ord_path_rep[64] ? f_tr_tag[7:0]  : u_tr_tag[7:0]);
	assign tr_tag[15:8] = dt_null_act_tr ? dt_tag[15:8] : (ord_path_rep[67] ? f_tr_tag[15:8] : u_tr_tag[15:8]);
	assign tr_last  = dt_null_active ? dt_last : (ord_path_rep[65] ? f_tr_last : u_tr_last);

	wire tr_fire = tr_valid && tr_ready;
	assign u_tr_ready = !dt_null_active && order_out_valid && !cur_is_f32 && tr_ready;
	assign f_tr_ready = !dt_null_active && order_out_valid &&  cur_is_f32 && tr_ready;
	assign order_out_ready = !dt_null_active && tr_fire;

	assign busy = ta_valid || tc_valid || tr_valid || desc_busy || (dt_st != DT_IDLE) ||
		!u_idle || !f_idle || order_out_valid || f_tr_valid;

	/* Anisotropic filtering engine (Phase 004 / ws002-p004) */
	wire aniso_req_ready;
	wire aniso_samp_valid;
	wire [31:0] aniso_samp_u, aniso_samp_v;
	wire [16:0] aniso_samp_weight;
	wire aniso_res_valid;
	wire [31:0] aniso_res_texel;

	generate
	if (ENABLE_ANISO) begin : g_aniso
		atg_tu_aniso #(.MAX_SAMPLES(16)) u_aniso (
			.clk(clk),
			.rst_n(rst_n),
			.req_valid(1'b0),
			.req_ready(aniso_req_ready),
			.dudx(32'd0),
			.dudy(32'd0),
			.dvdx(32'd0),
			.dvdy(32'd0),
			.max_aniso(4'd0),	/* 4'd0 encodes 16x */
			.samp_valid(aniso_samp_valid),
			.samp_ready(1'b1),
			.samp_u(aniso_samp_u),
			.samp_v(aniso_samp_v),
			.samp_weight(aniso_samp_weight),
			.filt_valid(1'b0),
			.filt_texel(32'd0),
			.res_valid(aniso_res_valid),
			.res_texel(aniso_res_texel)
		);
	end else begin : g_no_aniso
		assign aniso_req_ready = 1'b0;
		assign aniso_samp_valid = 1'b0;
		assign aniso_samp_u = 32'd0;
		assign aniso_samp_v = 32'd0;
		assign aniso_samp_weight = 17'd0;
		assign aniso_res_valid = 1'b0;
		assign aniso_res_texel = 32'd0;
	end
	endgenerate

	wire unused_tu_ok = &{1'b0, f_fifo_count, order_count,
		aniso_req_ready, aniso_samp_valid,
		aniso_samp_u, aniso_samp_v, aniso_samp_weight, aniso_res_valid, aniso_res_texel,
		tc_bord, tc_lo, f_tr_ready_raw, dt_tsz_co_un, dt_ssz_co_un, dt_tba_co_un, dt_sba_co_un, dt_wrc_co_un};
endmodule

`default_nettype wire
