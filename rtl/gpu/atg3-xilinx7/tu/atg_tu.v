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

`ifdef CFG_ENABLE_BC6H
`define ATG_TU_DEF_ENABLE_BC6H (`CFG_ENABLE_BC6H != 0)
`else
`define ATG_TU_DEF_ENABLE_BC6H 0
`endif

`ifdef CFG_ENABLE_BC7
`define ATG_TU_DEF_ENABLE_BC7 (`CFG_ENABLE_BC7 != 0)
`else
`define ATG_TU_DEF_ENABLE_BC7 0
`endif

`ifdef ATG_CONFIG_VH
`ifdef CFG_TU_ENABLE_BILINEAR
`define ATG_TU_DEF_ENABLE_BILINEAR (`CFG_TU_ENABLE_BILINEAR != 0)
`else
`define ATG_TU_DEF_ENABLE_BILINEAR 1
`endif

`ifdef CFG_TU_ENABLE_MIPMAP
`define ATG_TU_DEF_ENABLE_MIPMAP (`CFG_TU_ENABLE_MIPMAP != 0)
`else
`define ATG_TU_DEF_ENABLE_MIPMAP 1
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
`define ATG_TU_DEF_ENABLE_MIPMAP 1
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
	parameter ENABLE_MIPMAP = `ATG_TU_DEF_ENABLE_MIPMAP,
	parameter ENABLE_TRILINEAR = `ATG_TU_DEF_ENABLE_TRILINEAR,
	parameter ENABLE_3D_CUBE = `ATG_TU_DEF_ENABLE_3D_CUBE,
	parameter ENABLE_BC = `ATG_TU_DEF_ENABLE_BC,
	parameter ENABLE_BC6H = `ATG_TU_DEF_ENABLE_BC6H,	/* with ENABLE_BC */
	parameter ENABLE_BC7 = `ATG_TU_DEF_ENABLE_BC7,	/* with ENABLE_BC */
	parameter ENABLE_ETC2 = `ATG_TU_DEF_ENABLE_ETC2,
	parameter ENABLE_ANISO = `ATG_TU_DEF_ENABLE_ANISO,
	parameter ENABLE_SEAMLESS_CUBE = `ATG_TU_DEF_ENABLE_SEAMLESS_CUBE,
	parameter ENABLE_ARRAY = `ATG_TU_DEF_ENABLE_ARRAY,
	parameter ENABLE_MSAA = `ATG_TU_DEF_ENABLE_MSAA,
	parameter ENABLE_FFILT = `ATG_TU_DEF_ENABLE_FFILT,
	/* Reductions for a small FPGA (both 0: the full unit).  NEAREST_ONLY:
	 * the 8-bit path filters nearest in one pass (atg_tu_filter); needs
	 * ENABLE_BILINEAR, ENABLE_TRILINEAR and ENABLE_3D_CUBE 0.  ONE_TAP: one
	 * texel a lane (atg_tu_foot): no gather; needs ENABLE_BILINEAR,
	 * ENABLE_3D_CUBE, ENABLE_BC, ENABLE_ETC2 and ENABLE_FFILT 0 (texels of
	 * at most 4 bytes). */
	parameter NEAREST_ONLY = 0,
	parameter ONE_TAP = 0,
	/* GHCI 1.1 (v003) optional feature parameters (default 0 for minimal FPGA area) */
	parameter GHCI_MINOR = 0,
	parameter ENABLE_TEXEL_BUFFER = 0,
	parameter ENABLE_ASTC = 0,
	parameter ENABLE_ASTC_HDR = 0,
	parameter ENABLE_SAMPLER_MINMAX = 0,
	parameter ENABLE_MIRROR_CLAMP_TO_EDGE = 1,
	parameter ENABLE_SAMPLER_YCBCR = 0,
	parameter ENABLE_NON_UNIFORM_TEX_IDX = 0,
	parameter ENABLE_DEPTH32F_S8 = 0,
	parameter ENABLE_STENCIL8 = 0
) (
input wire clk,
input wire rst_n,
	input wire sess_abort,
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
	localparam [8:0] S_YCBCR_TBL_LO = 9'h1F6;
	localparam [8:0] S_YCBCR_TBL_HI = 9'h1F7;
wire ta_valid, ta_ready, ta_last;
wire [511:0] ta_addr;
	wire [15:0] ta_tbuf_hi;
wire [15:0] ta_bord, tc_bord;
wire [31:0] tc_lo;
wire [127:0] ta_wts;
wire [15:0] ta_tag;
wire [3:0] ta_mask;
wire [49:0] ta_ctl;
wire [3:0]  ta_bcol_idx;
	wire [1:0]  ta_red_mode;
	wire        ta_ycbcr_en;
	wire [3:0]  ta_ycbcr_idx;
wire [127:0] ta_value;
wire tc_valid, tc_ready, tc_last;
	wire desc_busy, cache_busy;
wire [511:0] tc_texels;
wire [127:0] tc_wts;
wire [15:0] tc_tag;
wire [3:0] tc_mask;
	wire [60:0] tc_ctl_ext;
wire [49:0] tc_ctl = tc_ctl_ext[49:0];
	wire [1:0]  tc_red_mode  = tc_ctl_ext[55:54];
	wire        tc_ycbcr_en  = tc_ctl_ext[56];
	wire [3:0]  tc_ycbcr_cfg = tc_ctl_ext[60:57];
wire [127:0] tc_value;


	/* GHCI 1.0 / 1.1 Descriptor Table state & memory-fetch FSM */
	localparam [7:0] DT_MAX_MIP_LEVELS = (ENABLE_MIPMAP != 0) ? 8'd15 : 8'd1;
	localparam [4:0] DT_IDLE = 5'd0, DT_NULL = 5'd1, DT_TEX_REQ = 5'd2, DT_TEX_RSP = 5'd3,
		DT_TEX_WR = 5'd4, DT_SAMP_REQ = 5'd5, DT_SAMP_RSP = 5'd6, DT_SAMP_WR = 5'd7,
		DT_WAIT_DESC = 5'd8, DT_ISSUE = 5'd9, DT_MIP_SUM = 5'd10, DT_TEX_CHK = 5'd11,
		DT_MIP_WAIT = 5'd12, DT_TEX_CHK2 = 5'd13, DT_MIP_SUM2 = 5'd14, DT_TOTAL_WAIT = 5'd15,
		DT_YCBCR_REQ = 5'd16, DT_YCBCR_RSP = 5'd17, DT_OP_CHK = 5'd18,
		DT_MIP_BLK = 5'd19, DT_MIP_BLK2 = 5'd20, DT_MIP_BLK3 = 5'd21,
		DT_SAMP_CHK = 5'd22, DT_REQ_PREP = 5'd23, DT_YCBCR_CHK = 5'd24;

	reg [63:0] ycbcr_tbl_va;
	reg [63:0] dt_req_addr_r;
	reg [1:0]  dt_req_kind_r;
	reg        dt_req_active_r;
	reg [7:0]  dt_req_tag_r;
	reg [3:0]  dt_ycbcr_cfg_tmp;
	reg        dt_ycbcr_bad_lo_r, dt_ycbcr_bad_hi_r;
	reg        dt_ycbcr_valid;
	reg [3:0]  dt_ycbcr_idx;
	reg [3:0]  dt_ycbcr_cfg;	/* {ycbcr_range[0], ycbcr_model[2:0]} */

reg        desc_table_mode;
reg        legacy_desc_wr;
(* ram_style = "distributed" *) reg [79:0] tex_tbl_mem  [0:15];
(* ram_style = "distributed" *) reg [79:0] samp_tbl_mem [0:15];
reg [15:0] tex_tbl_vld;
reg [15:0] samp_tbl_vld;

reg [4:0]  dt_st;
reg [7:0]  dt_op;
reg [15:0] dt_slot, dt_samp;
reg        dt_vs, dt_cs;
reg [3:0]  dt_mask;
reg [639:0] dt_coord;
reg [11:0] dt_off;
reg [15:0] dt_tag;
reg        dt_last;
reg [2:0]  dt_wr_cnt;
reg [255:0] dt_tex_raw;
reg [127:0] dt_samp_raw;
reg        dt_tex_valid, dt_samp_valid;
reg        dt_tex_vs, dt_samp_vs;
reg        dt_tex_cs, dt_samp_cs;
reg [15:0] dt_tex_idx, dt_samp_idx;

wire use_mem_desc = desc_table_mode || !legacy_desc_wr;
wire dt_need_samp = (tx_op[1:0] != 2'd2) && (tx_op[1:0] != 2'd3);
	/* Legacy descriptor slots span 16 entries; a slot beyond that reads as a null descriptor. */
wire leg_oob = !use_mem_desc && ((|tx_slot[15:4]) || (dt_need_samp && (|tx_samp_slot[15:4])));
wire [18:0] dt_tex_sz_need, dt_samp_sz_need;
wire dt_tsz_co_un, dt_ssz_co_un;
	am_add #(.W(19)) u_dt_tsz (.a({5'd0, tx_slot[12:0], 1'b0}), .b(19'd2), .ci(1'b0), .s(dt_tex_sz_need), .co(dt_tsz_co_un));
	am_add #(.W(19)) u_dt_ssz (.a({6'd0, tx_samp_slot[12:0]}), .b(19'd1), .ci(1'b0), .s(dt_samp_sz_need), .co(dt_ssz_co_un));
wire [3:0] dt_tex_in_idx   = {tx_cs, tx_slot[15:13]};
wire [3:0] dt_samp_in_idx  = {tx_cs, tx_samp_slot[15:13]};
wire [3:0] dt_tex_cur_idx  = {dt_cs, dt_slot[15:13]};
wire [3:0] dt_samp_cur_idx = {dt_cs, dt_samp[15:13]};
wire [79:0] dt_tex_in_ent   = tex_tbl_mem[dt_tex_in_idx];
wire [79:0] dt_samp_in_ent  = samp_tbl_mem[dt_samp_in_idx];
wire [79:0] dt_tex_cur_ent  = tex_tbl_mem[dt_tex_cur_idx];
wire [79:0] dt_samp_cur_ent = samp_tbl_mem[dt_samp_cur_idx];
wire dt_tex_null_in  = !tex_tbl_vld[dt_tex_in_idx] || (dt_tex_sz_need > {3'd0, dt_tex_in_ent[15:0]});
wire dt_samp_null_in = dt_need_samp && (!samp_tbl_vld[dt_samp_in_idx] || (dt_samp_sz_need > {3'd0, dt_samp_in_ent[15:0]}));
wire dt_tex_hit_in   = dt_tex_valid && (dt_tex_cs == tx_cs) && (dt_tex_vs == tx_vs) && (dt_tex_idx == tx_slot);
wire dt_samp_hit_in  = !dt_need_samp || (dt_samp_valid && (dt_samp_cs == tx_cs) && (dt_samp_vs == tx_vs) && (dt_samp_idx == tx_samp_slot));

wire [63:0] dt_tex_byte_addr, dt_samp_byte_addr, dt_ycbcr_byte_addr;
wire dt_tba_co_un, dt_sba_co_un, dt_yba_co_un;
	am_add #(.W(64)) u_dt_tba (.a(dt_tex_cur_ent[79:16]),  .b({46'd0, dt_slot[12:0], 5'd0}), .ci(1'b0), .s(dt_tex_byte_addr),  .co(dt_tba_co_un));
	am_add #(.W(64)) u_dt_sba (.a(dt_samp_cur_ent[79:16]), .b({47'd0, dt_samp[12:0], 4'd0}), .ci(1'b0), .s(dt_samp_byte_addr), .co(dt_sba_co_un));
	am_add #(.W(64)) u_dt_yba (.a(ycbcr_tbl_va),           .b({54'd0, dt_samp_raw[127:124], 6'd0}), .ci(1'b0), .s(dt_ycbcr_byte_addr), .co(dt_yba_co_un));
reg        dt_bad_a_r, dt_bad_b_r, dt_bad_c_r, dt_tex_is_null_r;
wire [2:0] dt_wr_cnt_next;
wire dt_wrc_co_un;
	am_add #(.W(3)) u_dt_wrc (.a(dt_wr_cnt), .b(3'd1), .ci(1'b0), .s(dt_wr_cnt_next), .co(dt_wrc_co_un));

wire cache_req_valid, cache_req_ready;
wire cache_req_write;
wire [ADDR_W-LINE_SHIFT-1:0] cache_req_line;
wire [LINE_BYTES-1:0] cache_req_be;
wire [LINE_BYTES*8-1:0] cache_req_wdata;
wire [7:0] cache_req_tag;

/* Read-only TU AMB request output skid slice: isolates TU DT/cache request
 * and MC-tree arbiter timing across full-chip routing. */
wire tu_req_valid_i = dt_req_active_r ? 1'b1 : cache_req_valid;
wire tu_req_ready_i;
wire [ADDR_W-LINE_SHIFT-1:0] tu_req_line_i = dt_req_active_r ? dt_req_addr_r[ADDR_W-1:LINE_SHIFT] : cache_req_line;
wire [7:0] tu_req_tag_i = dt_req_active_r ? dt_req_tag_r : cache_req_tag;
assign cache_req_ready = tu_req_ready_i && !dt_req_active_r;

	am_skid #(.W((ADDR_W - LINE_SHIFT) + 8), .RST_DATA(0)) u_tu_req_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(tu_req_valid_i), .in_ready(tu_req_ready_i), .in_data({tu_req_line_i, tu_req_tag_i}),
		.out_valid(req_valid), .out_ready(req_ready), .out_data({req_line, req_tag})
	);
assign req_write = 1'b0;
assign req_be    = {LINE_BYTES{1'b0}};
assign req_wdata = {(LINE_BYTES*8){1'b0}};

	wire [127:0] dt_rsp_samp128 = rsp_rdata[{dt_req_addr_r[LINE_SHIFT-1:4], 7'd0} +: 128];
reg        dt_st_we;
reg [9:0]  dt_st_idx;
reg [31:0] dt_st_wdata;

	wire addr_tx_valid = !sess_abort && ((dt_st == DT_ISSUE) ? 1'b1 : (!use_mem_desc && !leg_oob && (dt_st == DT_IDLE) && tx_valid));
wire addr_tx_ready;
	assign tx_ready = !sess_abort && (dt_st == DT_IDLE) && ((use_mem_desc || leg_oob) ? 1'b1 : addr_tx_ready);

wire [9:0] dt_slot0_base = dt_vs ? GHCI_S_TU_VS : {1'b0, GHCI_S_TU};
wire [1:0] dt_dim = dt_tex_raw[201:200];
wire       dt_arr = dt_tex_raw[213];
wire [2:0] dt_img_type = (dt_dim == 2'd2) ? 3'd2 : (dt_dim == 2'd3) ? 3'd3 : (dt_arr ? 3'd1 : 3'd0);
wire [3:0] dt_samples_log2 = (dt_tex_raw[199:192] == 8'd4) ? 4'd2 : (dt_tex_raw[199:192] == 8'd2) ? 4'd1 : 4'd0;
wire [31:0] dt_word_img = {dt_tex_raw[111:96], dt_samples_log2, dt_img_type, dt_tex_raw[208], 4'd0, dt_tex_raw[123:120]};
wire [2:0] dt_swiz_r = dt_tex_raw[226:224] + 3'd1;
wire [2:0] dt_swiz_g = dt_tex_raw[229:227] + 3'd1;
wire [2:0] dt_swiz_b = dt_tex_raw[232:230] + 3'd1;
wire [2:0] dt_swiz_a = dt_tex_raw[235:233] + 3'd1;
wire [31:0] dt_word_fmt = {11'd0, dt_swiz_a, dt_swiz_b, dt_swiz_g, dt_swiz_r, dt_tex_raw[210], dt_tex_raw[119:112]};
	wire [31:0] dt_word_row = {27'd0, (dt_tex_raw[207:200] == 8'd0), dt_tex_raw[214], dt_tex_raw[215], dt_tex_raw[212:211]};
wire [1:0] dt_wrap_u = dt_samp_raw[25:24];
wire [1:0] dt_wrap_v = dt_samp_raw[33:32];
wire [1:0] dt_wrap_w = dt_samp_raw[41:40];
wire [2:0] dt_wrap_mce = {(dt_samp_raw[42:40] == 3'd4), (dt_samp_raw[34:32] == 3'd4), (dt_samp_raw[26:24] == 3'd4)};
wire [12:0] dt_lod_bias = (dt_samp_raw[79:76] == 4'h0 || dt_samp_raw[79:76] == 4'hF) ?
	                          dt_samp_raw[76:64] : (dt_samp_raw[79] ? 13'h1000 : 13'h0FFF);
wire [31:0] dt_word_samp = {
		dt_lod_bias, dt_samp_raw[122:121], dt_samp_raw[120],
		{dt_samp_raw[105:104], 1'b0},
		dt_samp_raw[58:56], dt_samp_raw[48],
		dt_samp_raw[16], dt_samp_raw[0], dt_samp_raw[8],
		dt_wrap_w, dt_wrap_v, dt_wrap_u
	};
wire [11:0] dt_max_lod_inv = {~dt_samp_raw[95:88], 4'hF};
	wire [3:0]  dt_ycbcr_cfg_eff = (ENABLE_SAMPLER_YCBCR != 0 && dt_samp_raw[123]) ? dt_ycbcr_cfg : 4'd0;
	wire [31:0] dt_word_lod = {dt_ycbcr_cfg_eff, dt_samp_raw[115:112], dt_max_lod_inv, dt_samp_raw[87:80],
		(ENABLE_SAMPLER_YCBCR != 0 && dt_samp_raw[123]), dt_wrap_mce};

reg [3:0]  dt_mip_idx;
reg [2:0]  dt_mip_wait_cnt;
	reg [31:0] dt_mip_row_raw_r, dt_mip_row_eff_r, dt_mip_row_ms_r;
	reg [47:0] dt_mip_acc_48, dt_mip_acc_next_r, dt_total_acc_48, dt_total_acc_next_r;
	reg [47:0] dt_slice_calc_r, dt_mip_plane_eff_r;
	reg        dt_mip_r64_co_r, dt_mip_acc_gt_4g_r, dt_slice_lt_acc_r, dt_total_acc_gt_4g_r, dt_total_mul_gt_4g_r;
	reg        dt_slice_ne_acc_r;	/* a 3D image takes the computed slice only */
	reg [7:0]  dt_blk_wh_r;
	reg [15:0] dt_mip_w_eff_r, dt_wb_eff_r, dt_wb_vp_r, dt_h_vp_r, dt_w_p3_r, dt_h_p3_r;
	reg [22:0] dt_wb_s1_r, dt_h_s1_r;
reg [15:0] dt_h_eff_r;
	reg [15:0] dt_mip_w, dt_mip_h, dt_mip_d;
	reg        dt_fmt_ok_r, dt_fmt_utb_ok_r, dt_fmt_mm_ok_r, dt_fmt_is_blk_r;
	reg [4:0]  dt_fmt_bytes_r;	/* one-hot: 1, 2, 4, 8 or 16 */
	reg        dt_mul_total_r;
wire [3:0] dt_mip_idx_p1;
	am_add #(.W(4)) u_dt_mip_idx_add (.a(dt_mip_idx), .b(4'd1), .ci(1'b0), .s(dt_mip_idx_p1), .co());

	`include "atg_fmt_info.vh"
	`include "atg_fmt_v003.vh"
	`include "atg_tu_fmt_v003.vh"

wire [15:0] dt_ra_mask = (dt_samples_log2 != 4'd0) ? 16'd1 :
	                         dt_tex_raw[208] ? 16'd3 :
	                         dt_tex_raw[215] ? 16'd0 :
	                         (dt_tex_raw[212:211] == 2'd1) ? 16'd1 :
	                         (dt_tex_raw[212:211] == 2'd2) ? 16'd3 :
	                         (dt_tex_raw[212:211] == 2'd3) ? 16'd7 : 16'd0;
wire [15:0] dt_mip_w_ra_sum;
	am_add #(.W(16)) u_dt_mip_w_ra (.a(dt_mip_w), .b(dt_ra_mask), .ci(1'b0), .s(dt_mip_w_ra_sum), .co());
wire [15:0] dt_mip_w_eff = dt_mip_w_ra_sum & ~dt_ra_mask;
	wire [7:0]  dt_blk_wh = atg_fmt_blk_wh_v3(dt_tex_raw[119:112]);
wire [15:0] dt_w_p3;
	am_add #(.W(16)) u_dt_wp3 (.a(dt_mip_w), .b(16'd3), .ci(1'b0), .s(dt_w_p3), .co());
	wire [15:0] dt_wb_vp = dt_mip_w + {12'd0, dt_blk_wh_r[3:0]} - 16'd1;
	wire [15:0] dt_h_vp  = dt_mip_h + {12'd0, dt_blk_wh_r[7:4]} - 16'd1;
	wire [22:0] dt_wb_s1 = (ENABLE_ASTC != 0) ? tu_div_s1(dt_wb_vp_r, dt_blk_wh_r[3:0]) : 23'd0;
	wire [22:0] dt_h_s1  = (ENABLE_ASTC != 0) ? tu_div_s1(dt_h_vp_r,  dt_blk_wh_r[7:4]) : 23'd0;
	wire [15:0] dt_wb_eff = (ENABLE_ASTC != 0 && dt_fmt_is_blk_r) ? tu_div_s2(dt_wb_s1_r) : dt_w_p3_r;
	function [31:0] tu_fmt_row_bytes;
	input [7:0] fmt;
	input [15:0] w;
		input [15:0] wb;
		reg [15:0] w_half;
		begin
			w_half = {1'b0, w[15:1]} + {15'd0, w[0]};
			case (fmt)
			/* 1B: R8_* (0x10..0x13), S8 (0x73), Y'CbCr multi-planar Y plane (0xD2..0xD5) */
			8'h10, 8'h11, 8'h12, 8'h13, 8'h73,
			8'hD2, 8'hD3, 8'hD4, 8'hD5:
				tu_fmt_row_bytes = {16'd0, w};
			/* 2B: P16 (0x01..0x03), R8G8 (0x18..0x1B), R16 (0x30..0x34), D16 (0x70) */
			8'h01, 8'h02, 8'h03,
			8'h18, 8'h19, 8'h1A, 8'h1B,
			8'h30, 8'h31, 8'h32, 8'h33, 8'h34, 8'h70:
				tu_fmt_row_bytes = {15'd0, w, 1'b0};
			/* Y'CbCr 422 packed (0xD0..0xD1): 4B per 2x1 macropixel */
			8'hD0, 8'hD1:
				tu_fmt_row_bytes = {14'd0, w_half, 2'b00};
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
				tu_fmt_row_bytes = {13'd0, wb, 3'b0};
			/* 16B/block: BC2/BC3/BC5/BC6H/BC7, ETC2_RGBA, EAC_RG11, ASTC LDR/HDR (0xA0..0xBB, 0xC0..0xCD) */
			8'h84, 8'h85, 8'h86, 8'h87,
			8'h8A, 8'h8B, 8'h8C, 8'h8D, 8'h8E, 8'h8F,
			8'h94, 8'h95, 8'h98, 8'h99,
			8'hA0, 8'hA1, 8'hA2, 8'hA3, 8'hA4, 8'hA5, 8'hA6, 8'hA7,
			8'hA8, 8'hA9, 8'hAA, 8'hAB, 8'hAC, 8'hAD, 8'hAE, 8'hAF,
			8'hB0, 8'hB1, 8'hB2, 8'hB3, 8'hB4, 8'hB5, 8'hB6, 8'hB7,
			8'hB8, 8'hB9, 8'hBA, 8'hBB,
			8'hC0, 8'hC1, 8'hC2, 8'hC3, 8'hC4, 8'hC5, 8'hC6, 8'hC7,
			8'hC8, 8'hC9, 8'hCA, 8'hCB, 8'hCC, 8'hCD:
				tu_fmt_row_bytes = {12'd0, wb, 4'b0};
			/* 4B: P32 (0x04..0x07), RGBA8/BGRA8 (0x20..0x2C), R16G16 (0x38..0x3C), R32 (0x52..0x54), D24/D32F/D24S8 */
			default:
				tu_fmt_row_bytes = {14'd0, w, 2'd0};
			endcase
		end
	endfunction
	wire [31:0] dt_mip_row_base = tu_fmt_row_bytes(dt_tex_raw[119:112], dt_mip_w_eff_r, dt_wb_eff_r);
	wire [31:0] dt_mip_row_r64_sum;
	am_add #(.W(32)) u_dt_row_r64 (.a(dt_mip_row_base), .b(32'd63), .ci(1'b0), .s(dt_mip_row_r64_sum), .co());
	wire [31:0] dt_mip_row_raw = dt_tex_raw[215] ? {dt_mip_row_r64_sum[31:6], 6'd0} : dt_mip_row_base;
wire [15:0] dt_h_p3;
	am_add #(.W(16)) u_dt_hp3 (.a(dt_mip_h), .b(16'd3), .ci(1'b0), .s(dt_h_p3), .co());
	wire [15:0] dt_h_eff = dt_fmt_is_blk_r ? ((ENABLE_ASTC != 0) ? tu_div_s2(dt_h_s1_r) : dt_h_p3_r) : (dt_tex_raw[208] ? {dt_h_p3_r[13:0], 2'b00} : dt_mip_h);
wire [47:0] dt_slice_calc;
	am_mul #(.AW(32), .BW(16), .LAT(3)) u_dt_slice_mul (
		.clk(clk), .en(1'b1), .a(dt_mip_row_eff_r), .b(dt_h_eff_r), .p(dt_slice_calc)
	);
	wire [47:0] dt_mip_plane_64;
	wire        dt_mip_r64_co;
	am_add #(.W(48)) u_dt_mip_r64 (.a(dt_slice_calc_r), .b(48'd63), .ci(1'b0), .s(dt_mip_plane_64), .co(dt_mip_r64_co));
	wire [47:0] dt_mip_plane_eff = {dt_mip_plane_64[47:6], 6'd0};
	wire [47:0] dt_mip_acc_next;
	wire        dt_mip_acc_co;
	am_add #(.W(48)) u_dt_mip_acc (.a(dt_mip_acc_48), .b(dt_mip_plane_eff_r), .ci(1'b0), .s(dt_mip_acc_next), .co(dt_mip_acc_co));
	wire [47:0] dt_total_acc_next;
	wire        dt_total_acc_co;
	am_add #(.W(48)) u_dt_total_acc (.a(dt_total_acc_48), .b(dt_slice_calc_r), .ci(1'b0), .s(dt_total_acc_next), .co(dt_total_acc_co));
	wire [31:0] dt_slice_pitch = dt_tex_raw[214] ? 32'd0 :
		(dt_tex_raw[191:160] != 32'd0) ? dt_tex_raw[191:160] : dt_mip_acc_48[31:0];
	wire dt_mip_acc_gt_4g   = dt_mip_r64_co_r || dt_mip_acc_co || (dt_mip_acc_next[47:33] != 15'd0) ||
		(dt_mip_acc_next[32] && (dt_mip_acc_next[31:0] != 32'd0));
	wire dt_total_mul_gt_4g = (dt_slice_calc_r[47:33] != 15'd0) ||
		(dt_slice_calc_r[32] && (dt_slice_calc_r[31:0] != 32'd0));
	wire dt_total_acc_gt_4g = dt_total_acc_co || (dt_total_acc_next[47:33] != 15'd0) ||
		(dt_total_acc_next[32] && (dt_total_acc_next[31:0] != 32'd0));

	always @(*) begin
		dt_st_we = 1'b0;
		dt_st_idx = 10'd0;
		dt_st_wdata = 32'd0;
		if (dt_st == DT_TEX_WR) begin
			dt_st_we = 1'b1;
			case (dt_wr_cnt)
			3'd0: begin dt_st_idx = {dt_slot0_base[9:4], 4'd0}; dt_st_wdata = dt_tex_raw[31:0]; end
			3'd1: begin dt_st_idx = {dt_slot0_base[9:4], 4'd1}; dt_st_wdata = dt_tex_raw[95:64]; end
			3'd2: begin dt_st_idx = {dt_slot0_base[9:4], 4'd2}; dt_st_wdata = dt_word_img; end
			3'd3: begin dt_st_idx = {dt_slot0_base[9:4], 4'd3}; dt_st_wdata = dt_slice_pitch; end
			3'd4: begin dt_st_idx = {dt_slot0_base[9:4], 4'd6}; dt_st_wdata = dt_word_fmt; end
			3'd5: begin dt_st_idx = {dt_slot0_base[9:4], 4'd7}; dt_st_wdata = dt_word_row; end
			default: begin dt_st_idx = {dt_slot0_base[9:4], GHCI_TEX_BASE_HI}; dt_st_wdata = dt_tex_raw[63:32]; end
			endcase
		end else if (dt_st == DT_SAMP_WR) begin
			dt_st_we = 1'b1;
			if (dt_wr_cnt == 3'd0) begin
				dt_st_idx = {dt_slot0_base[9:4], 4'd4};
				dt_st_wdata = dt_word_samp;
			end else begin
				dt_st_idx = {dt_slot0_base[9:4], 4'd5};
				dt_st_wdata = dt_word_lod;
			end
		end
	end

	integer dt_bp, dt_s;
reg [31:0] bcol_tbl [0:63];
reg [5:0]  bcol_widx;
wire [5:0] bcol_widx_p1;
wire bcol_co_unused;
	am_add #(.W(6)) u_bcol_widx_add (.a(bcol_widx), .b(6'd1), .ci(1'b0), .s(bcol_widx_p1), .co(bcol_co_unused));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin : g_bcol_rst
			integer bi;
			bcol_widx <= 6'd0;
			for (bi = 0; bi < 64; bi = bi + 1)
				bcol_tbl[bi] <= 32'd0;
		end else if (st_we && (st_idx == {1'b0, GHCI_S_BORDER_IDX})) begin
			bcol_widx <= st_wdata[5:0];
		end else if (st_we && (st_idx == {1'b0, GHCI_S_BORDER_DATA})) begin
			bcol_tbl[bcol_widx] <= st_wdata;
			bcol_widx <= bcol_widx_p1;
		end
	end

wire [255:0] dt_rsp_raw_w  = rsp_rdata[(LINE_BYTES > 32 ? (dt_req_addr_r[5] ? 256 : 0) : 0) +: 256];
	wire [67:0]  dt_fmt_inf_w  = atg_fmt_info_v3(dt_rsp_raw_w[119:112]);
	wire         dt_ghci11_en  = (GHCI_MINOR != 0) || (ENABLE_TEXEL_BUFFER != 0) || (ENABLE_ASTC != 0) || (ENABLE_SAMPLER_YCBCR != 0);
	wire [31:0]  dt_fmt_feat_w = atg_fmt_feat_v3(
		dt_rsp_raw_w[119:112],
		(ENABLE_ETC2 != 0),
		(ENABLE_BC != 0),
		1'b1,
		(ENABLE_ASTC != 0) && (ENABLE_FFILT != 0),
		(ENABLE_ASTC_HDR != 0) && (ENABLE_ASTC != 0) && (ENABLE_FFILT != 0),
		(ENABLE_SAMPLER_YCBCR != 0) && (ENABLE_FFILT != 0),
		1'b1,
		(ENABLE_TEXEL_BUFFER != 0),
		1'b1, 1'b1, 1'b1, 1'b1, 1'b1,
		dt_ghci11_en,
		(ENABLE_DEPTH32F_S8 != 0),
		(ENABLE_STENCIL8 != 0),
		(ENABLE_BC6H != 0),
		(ENABLE_BC7 != 0)
);
	wire [31:0]  dt_fmt_feat2_w = atg_fmt_feat2_hi_v3(
		dt_rsp_raw_w[119:112], dt_fmt_feat_w, 1'b1,
		(ENABLE_SAMPLER_MINMAX != 0),
		(ENABLE_SAMPLER_YCBCR != 0) && (ENABLE_FFILT != 0)
	);
	wire         dt_op_need_samp = (dt_op[1:0] != 2'd2) && (dt_op[1:0] != 2'd3);
	wire         dt_tex_is_ycbcr = (dt_tex_raw[119:112] >= 8'hD0) && (dt_tex_raw[119:112] <= 8'hD5);
	wire         dt_op_bad_tbuf  = dt_tex_raw[214] && !((dt_op[1:0] == 2'd2 && !dt_op[2] && dt_off == 12'd0) || (dt_op[1:0] == 2'd3));
	wire         dt_op_bad_ycc   = dt_tex_is_ycbcr && ((dt_op[1:0] == 2'd2) || (dt_op[1:0] == 2'd0 && dt_op[3]) || dt_op[2] ||
		((dt_op[1:0] != 2'd3) && !dt_samp_raw[123]));
	wire         dt_fmt_ffilt_ok_w = (ENABLE_FFILT != 0) ||
		((dt_rsp_raw_w[119:112] >= 8'hD0) && (dt_rsp_raw_w[119:112] <= 8'hD5)) ||
		(dt_rsp_raw_w[119:112] == 8'h10) || (dt_rsp_raw_w[119:112] == 8'h18) ||
		(dt_rsp_raw_w[119:112] == 8'h20) || (dt_rsp_raw_w[119:112] == 8'h28);
	wire         dt_fmt_tiled_ok_w = !dt_rsp_raw_w[208] ||
		(!dt_fmt_inf_w[14] && ((dt_fmt_inf_w[5:1] == 5'd2) || (dt_fmt_inf_w[5:1] == 5'd4)));
	wire         dt_op_bad_one_tap = (ONE_TAP != 0) && (dt_op[1:0] == 2'd0) && dt_op[3];
	wire         dt_op_bad_mm    = dt_op_need_samp && (dt_samp_raw[122:121] != 2'd0) && !dt_fmt_mm_ok_r;

wire u_ready, f_ready, u_idle, f_idle;
wire order_out_valid, order_out_ready;
	always @(posedge clk) begin
		if (desc_bind_valid) begin
			if (!desc_bind_kind)
				tex_tbl_mem[{desc_bind_cs, desc_bind_set}] <= {desc_bind_va, desc_bind_size};
			else
				samp_tbl_mem[{desc_bind_cs, desc_bind_set}] <= {desc_bind_va, desc_bind_size};
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			desc_table_mode <= 1'b0;
			legacy_desc_wr  <= 1'b0;
			tex_tbl_vld     <= 16'd0;
			samp_tbl_vld    <= 16'd0;
			ycbcr_tbl_va    <= 64'd0;
			dt_req_addr_r   <= 64'd0;
			dt_req_kind_r   <= 2'd0;
			dt_req_active_r <= 1'b0;
			dt_req_tag_r    <= 8'h80;
			dt_ycbcr_cfg_tmp <= 4'd0;
			dt_ycbcr_bad_lo_r <= 1'b0;
			dt_ycbcr_bad_hi_r <= 1'b0;
			dt_ycbcr_valid  <= 1'b0;
			dt_ycbcr_idx    <= 4'd0;
			dt_ycbcr_cfg    <= 4'd0;
			dt_st           <= DT_IDLE;
			dt_op         <= 8'd0;
			dt_slot       <= 16'd0;
			dt_samp       <= 16'd0;
			dt_vs         <= 1'b0;
			dt_cs         <= 1'b0;
			dt_mask       <= 4'd0;
			dt_coord      <= 640'd0;
			dt_off        <= 12'd0;
			dt_tag        <= 16'd0;
			dt_last       <= 1'b0;
			dt_wr_cnt     <= 3'd0;
			dt_tex_raw    <= 256'd0;
			dt_samp_raw   <= 128'd0;
			dt_tex_valid  <= 1'b0;
			dt_samp_valid <= 1'b0;
			dt_tex_vs     <= 1'b0;
			dt_samp_vs    <= 1'b0;
			dt_tex_cs     <= 1'b0;
			dt_samp_cs    <= 1'b0;
			dt_tex_idx    <= 16'd0;
			dt_samp_idx   <= 16'd0;
			dt_fault      <= 1'b0;
			dt_fault_addr <= 64'd0;
			dt_bad_a_r    <= 1'b0;
			dt_bad_b_r    <= 1'b0;
			dt_bad_c_r    <= 1'b0;
			dt_tex_is_null_r  <= 1'b0;
			dt_mip_wait_cnt   <= 3'd0;
			dt_mip_row_raw_r  <= 32'd0;
			dt_mip_row_eff_r  <= 32'd0;
			dt_mip_row_ms_r   <= 32'd0;
			dt_mip_acc_48     <= 48'd0;
			dt_mip_acc_next_r <= 48'd0;
			dt_total_acc_48   <= 48'd0;
			dt_total_acc_next_r <= 48'd0;
			dt_slice_calc_r   <= 48'd0;
			dt_mip_plane_eff_r <= 48'd0;
			dt_mip_r64_co_r   <= 1'b0;
			dt_mip_acc_gt_4g_r <= 1'b0;
			dt_slice_lt_acc_r <= 1'b0;
			dt_slice_ne_acc_r <= 1'b0;
			dt_total_acc_gt_4g_r <= 1'b0;
			dt_total_mul_gt_4g_r <= 1'b0;
			dt_blk_wh_r       <= 8'h11;
			dt_mip_w_eff_r    <= 16'd0;
			dt_wb_eff_r       <= 16'd0;
			dt_wb_vp_r        <= 16'd0;
			dt_h_vp_r         <= 16'd0;
			dt_w_p3_r         <= 16'd0;
			dt_h_p3_r         <= 16'd0;
			dt_wb_s1_r        <= 23'd0;
			dt_h_s1_r         <= 23'd0;
			dt_h_eff_r        <= 16'd0;
			dt_mip_idx        <= 4'd0;
			dt_mip_w          <= 16'd0;
			dt_mip_h          <= 16'd0;
			dt_mip_d          <= 16'd1;
			dt_fmt_ok_r       <= 1'b0;
			dt_fmt_utb_ok_r   <= 1'b0;
			dt_fmt_bytes_r    <= 5'd0;
			dt_fmt_mm_ok_r    <= 1'b0;
			dt_fmt_is_blk_r   <= 1'b0;
			dt_mul_total_r    <= 1'b0;
		end else if (sess_abort) begin
			dt_fault      <= 1'b0;
			dt_tex_valid  <= 1'b0;
			dt_samp_valid <= 1'b0;
			dt_ycbcr_valid <= 1'b0;
			if (st_we && (st_idx == 10'h1FC)) begin
				desc_table_mode <= 1'b0;
				legacy_desc_wr  <= 1'b0;
				tex_tbl_vld     <= 16'd0;
				samp_tbl_vld    <= 16'd0;
				ycbcr_tbl_va    <= 64'd0;
			dt_req_addr_r   <= 64'd0;
			end
			if (st_we && (st_idx == {1'b0, S_YCBCR_TBL_LO}))
				ycbcr_tbl_va[31:0]  <= st_wdata;
			if (st_we && (st_idx == {1'b0, S_YCBCR_TBL_HI}))
				ycbcr_tbl_va[63:32] <= st_wdata;
			/* Drain in-flight DT AMB responses without issuing new requests */
			dt_req_active_r <= 1'b0;
			if ((dt_st == DT_TEX_RSP) && !(rsp_valid && rsp_tag == 8'h80))
				dt_st <= DT_TEX_RSP;
			else if ((dt_st == DT_SAMP_RSP) && !(rsp_valid && rsp_tag == 8'h81))
				dt_st <= DT_SAMP_RSP;
			else if ((ENABLE_SAMPLER_YCBCR != 0) && (dt_st == DT_YCBCR_RSP) && !(rsp_valid && rsp_tag == 8'h82))
				dt_st <= DT_YCBCR_RSP;
			else if ((dt_st == DT_TEX_REQ) && tu_req_ready_i)
				dt_st <= DT_TEX_RSP;
			else if ((dt_st == DT_SAMP_REQ) && tu_req_ready_i)
				dt_st <= DT_SAMP_RSP;
			else if ((ENABLE_SAMPLER_YCBCR != 0) && (dt_st == DT_YCBCR_REQ) && tu_req_ready_i)
				dt_st <= DT_YCBCR_RSP;
			else
				dt_st <= DT_IDLE;
		end else begin
			dt_fault      <= 1'b0;
			if (st_we && (st_idx == 10'h1FC)) begin
				desc_table_mode <= 1'b0;
				legacy_desc_wr  <= 1'b0;
				dt_tex_valid    <= 1'b0;
				dt_samp_valid   <= 1'b0;
				dt_ycbcr_valid  <= 1'b0;
				tex_tbl_vld     <= 16'd0;
				samp_tbl_vld    <= 16'd0;
				ycbcr_tbl_va    <= 64'd0;
			dt_req_addr_r   <= 64'd0;
			end
			if (st_we && (st_idx == {1'b0, S_YCBCR_TBL_LO})) begin
				ycbcr_tbl_va[31:0] <= st_wdata;
				dt_samp_valid      <= 1'b0;
				dt_ycbcr_valid     <= 1'b0;
			end
			if (st_we && (st_idx == {1'b0, S_YCBCR_TBL_HI})) begin
				ycbcr_tbl_va[63:32] <= st_wdata;
				dt_samp_valid       <= 1'b0;
				dt_ycbcr_valid      <= 1'b0;
			end
			if (st_we && ((st_idx >= {1'b0, GHCI_S_TU} && st_idx < 10'h190) || (st_idx[9:8] == GHCI_S_TU_VS[9:8])))
				legacy_desc_wr <= 1'b1;
			if (desc_bind_valid) begin
				desc_table_mode <= 1'b1;
				legacy_desc_wr  <= 1'b0;
				dt_tex_valid    <= 1'b0;
				dt_samp_valid   <= 1'b0;
				dt_ycbcr_valid  <= 1'b0;
				if (!desc_bind_kind)
					tex_tbl_vld[{desc_bind_cs, desc_bind_set}] <= (desc_bind_va != 64'd0);
				else
					samp_tbl_vld[{desc_bind_cs, desc_bind_set}] <= (desc_bind_va != 64'd0);
			end
			if (desc_inval || inv) begin
				dt_tex_valid   <= 1'b0;
				dt_samp_valid  <= 1'b0;
				dt_ycbcr_valid <= 1'b0;
			end

			case (dt_st)
			DT_IDLE: begin
				if (tx_valid && (use_mem_desc || leg_oob)) begin
				dt_op    <= tx_op;
				dt_slot  <= tx_slot;
				dt_samp  <= tx_samp_slot;
				dt_vs    <= tx_vs;
				dt_cs    <= tx_cs;
				dt_mask  <= tx_mask;
				dt_coord <= tx_coord;
				dt_off   <= tx_off;
				dt_tag   <= tx_tag;
				dt_last  <= tx_last;
				dt_wr_cnt <= 3'd0;
				if (leg_oob || dt_tex_null_in)
					dt_st <= DT_NULL;
				/* A null sampler comes first, so that the result of an
				 * instruction on a texel buffer does not depend on the cache. */
				else if (dt_samp_null_in)
					dt_st <= DT_NULL;
				else if (dt_tex_hit_in && dt_tex_raw[214] && dt_need_samp)
					dt_st <= DT_OP_CHK;
				else if (!dt_tex_hit_in) begin
					dt_req_kind_r <= 2'd0;
					dt_st <= DT_REQ_PREP;
				end else if (!dt_samp_hit_in) begin
					dt_req_kind_r <= 2'd1;
					dt_st <= DT_REQ_PREP;
				end else
					dt_st <= DT_OP_CHK;
				end
			end
			DT_REQ_PREP: begin
				dt_req_addr_r   <= (dt_req_kind_r == 2'd0) ? dt_tex_byte_addr :
				                   (dt_req_kind_r == 2'd1) ? dt_samp_byte_addr : dt_ycbcr_byte_addr;
				dt_req_tag_r    <= (dt_req_kind_r == 2'd0) ? 8'h80 :
				                   (dt_req_kind_r == 2'd1) ? 8'h81 : 8'h82;
				dt_req_active_r <= 1'b1;
				dt_st           <= (dt_req_kind_r == 2'd0) ? DT_TEX_REQ :
				                   (dt_req_kind_r == 2'd1) ? DT_SAMP_REQ :
				                   ((ENABLE_SAMPLER_YCBCR != 0) ? DT_YCBCR_REQ : DT_NULL);
			end
			DT_NULL: if (!order_out_valid && !addr_busy && !ta_valid && !cache_busy && !tc_valid && u_idle && f_idle && tr_ready)
				dt_st <= DT_IDLE;
			DT_TEX_REQ: begin
				if (tu_req_ready_i) begin
					dt_req_active_r <= 1'b0;
					dt_st <= DT_TEX_RSP;
				end
			end
			DT_TEX_RSP: if (rsp_valid && rsp_tag == 8'h80) begin
				dt_tex_valid <= 1'b0;
				if (rsp_error) begin
					/* Primary bus/MMU/PROT fault is already reported by atg_mc/atg_mmu;
					 * drain downstream via DT_NULL without raising a secondary dt_fault. */
					dt_st <= DT_NULL;
				end else begin
					dt_tex_raw      <= dt_rsp_raw_w;
					dt_fmt_ok_r     <= dt_fmt_inf_w[0] && dt_fmt_ffilt_ok_w && dt_fmt_tiled_ok_w &&
					                   (dt_rsp_raw_w[208] ? dt_fmt_feat_w[0] : dt_fmt_feat_w[9]);
					dt_fmt_utb_ok_r <= dt_fmt_feat_w[18];
					dt_fmt_bytes_r  <= dt_fmt_inf_w[5:1];
					dt_fmt_mm_ok_r  <= dt_rsp_raw_w[208] ? dt_fmt_feat2_w[2] : dt_fmt_feat2_w[14];
					dt_fmt_is_blk_r <= dt_fmt_inf_w[14];
					dt_st           <= DT_TEX_CHK;
				end
			end
			DT_TEX_CHK: begin : g_dt_tex_chk
			reg [255:0] raw_v;
				reg bad_sc, bad_ext, bad_depth, bad_fmt, is_blk_v, is_ycc_v, is_tbuf_v, is_row64_v;
				reg bad_tbuf, bad_row64, bad_ycc, bad_align, bad_swz;
				reg tbuf_big, cnt_lo_nz;
				raw_v = dt_tex_raw;
				is_blk_v   = dt_fmt_is_blk_r;
				is_ycc_v   = (raw_v[119:112] >= 8'hD0) && (raw_v[119:112] <= 8'hD5);
				is_tbuf_v  = raw_v[214];
				is_row64_v = raw_v[215];
				bad_fmt    = !dt_fmt_ok_r;
				bad_sc     = (raw_v[199:192] != 8'd1) && (raw_v[199:192] != 8'd2) && (raw_v[199:192] != 8'd4);
				bad_ext    = is_tbuf_v ? (raw_v[95:64] == 32'd0) :
				             ((raw_v[79:64] == 16'd0) || (raw_v[79:64] > 16'd16384) ||
				          (raw_v[95:80] == 16'd0) || (raw_v[95:80] > 16'd16384) ||
				              ((raw_v[207:200] == 8'd0) && (raw_v[95:80] != 16'd1)) ||
				              ((raw_v[207:200] == 8'd3) && (raw_v[79:64] != raw_v[95:80])));
				bad_align  = !is_tbuf_v && (raw_v[5:0] != 6'd0);
				bad_swz    = (raw_v[255:236] != 20'd0) ||
				             (raw_v[226] && raw_v[225]) || (raw_v[229] && raw_v[228]) ||
				             (raw_v[232] && raw_v[231]) || (raw_v[235] && raw_v[234]);
				bad_depth = 1'b0;
				if (raw_v[207:200] == 8'd2) begin
					if (raw_v[213] || (ENABLE_3D_CUBE == 0) || (raw_v[111:96] == 16'd0) || (raw_v[111:96] > 16'd2048) ||
					    (raw_v[79:64] > 16'd2048) || (raw_v[95:80] > 16'd2048))
						bad_depth = 1'b1;
				end else if (raw_v[207:200] == 8'd3) begin
					if (ENABLE_3D_CUBE == 0)
						bad_depth = 1'b1;
					else
						/* an arrayed cube map is not allowed */
						bad_depth = raw_v[213] || (raw_v[111:96] != 16'd6);
				end else begin
					if (!raw_v[213])
						bad_depth = (raw_v[111:96] != 16'd1);
					else
						bad_depth = (ENABLE_ARRAY == 0) || (raw_v[111:96] == 16'd0) || (raw_v[111:96] > 16'd2048);
				end
				/* A texel buffer of more than 2^32 bytes: its count
				 * against 2^32 / the element size. */
				cnt_lo_nz = |raw_v[91:64];
				tbuf_big  = (dt_fmt_bytes_r[1] && raw_v[95] && (|raw_v[94:92] || cnt_lo_nz)) ||
				            (dt_fmt_bytes_r[2] && (raw_v[95] || (raw_v[94] && (|raw_v[93:92] || cnt_lo_nz)))) ||
				            (dt_fmt_bytes_r[3] && (|raw_v[95:94] || (raw_v[93] && (raw_v[92] || cnt_lo_nz)))) ||
				            (dt_fmt_bytes_r[4] && (|raw_v[95:93] || (raw_v[92] && cnt_lo_nz)));
				bad_tbuf = is_tbuf_v && (
					(ENABLE_TEXEL_BUFFER == 0) || !dt_fmt_utb_ok_r || tbuf_big ||
					(raw_v[3:0] != 4'd0) || (raw_v[207:200] != 8'd0) ||
					(raw_v[127:120] != 8'd1) || (raw_v[199:192] != 8'd1) ||
					(raw_v[111:96] != 16'd1) || raw_v[208] || raw_v[210] ||
					(raw_v[212:211] != 2'd0) || raw_v[213] || is_row64_v ||
					(raw_v[159:128] != 32'd0) || (raw_v[191:160] != 32'd0)
	);
				bad_row64 = is_row64_v && (
					(GHCI_MINOR == 0) || raw_v[208] || is_blk_v || is_ycc_v ||
					(raw_v[199:192] != 8'd1) || is_tbuf_v
	);
				bad_ycc = is_ycc_v && (
					(ENABLE_SAMPLER_YCBCR == 0) || (raw_v[207:200] != 8'd1) ||
					(raw_v[127:120] != 8'd1) || raw_v[213] || (raw_v[199:192] != 8'd1) ||
					raw_v[208] || raw_v[210]
				);
				dt_tex_is_null_r <= (raw_v == 256'd0);
				dt_bad_a_r <= bad_fmt || bad_ext || bad_sc || bad_align || bad_swz || (raw_v[127:120] == 8'd0) || (raw_v[127:120] > DT_MAX_MIP_LEVELS);
				dt_bad_b_r <= bad_depth || (raw_v[207:200] > 8'd3) || (raw_v[223:216] != 8'd0) || raw_v[209] || bad_tbuf || bad_row64 || bad_ycc;
				dt_bad_c_r <= (raw_v[199:192] != 8'd1) &&
				              ((ENABLE_MSAA == 0) || (raw_v[127:120] != 8'd1) || (raw_v[207:200] != 8'd1) || raw_v[208] || is_blk_v);
				dt_st <= DT_TEX_CHK2;
			end
			DT_TEX_CHK2: begin
				if (dt_tex_is_null_r) begin
					/* GHCI 1.1: all-zero 32B texture descriptor is a null descriptor (no fault) */
					dt_st <= DT_NULL;
				end else if (dt_bad_a_r || dt_bad_b_r || dt_bad_c_r || dt_op_bad_tbuf) begin
					dt_fault <= 1'b1;
					dt_fault_addr <= dt_req_addr_r;
					dt_st <= DT_NULL;
				end else begin
					dt_tex_valid    <= 1'b1;
					dt_tex_vs       <= dt_vs;
					dt_tex_cs       <= dt_cs;
					dt_tex_idx      <= dt_slot;
					dt_wr_cnt       <= 3'd0;
					dt_mip_idx      <= 4'd0;
					dt_mip_w        <= dt_tex_raw[79:64];
					dt_mip_h        <= dt_tex_raw[95:80];
					dt_mip_d        <= dt_tex_raw[111:96];
					dt_mip_acc_48   <= 48'd0;
					dt_total_acc_48 <= 48'd0;
					dt_mul_total_r  <= 1'b0;
					dt_blk_wh_r     <= dt_blk_wh;
					if (dt_tex_raw[214]) begin
						/* TEXEL_BUFFER: skip mip-chain accumulation */
						dt_st <= DT_TEX_WR;
					end else begin
						dt_st <= DT_MIP_BLK;
					end
				end
			end
			DT_MIP_BLK: begin
				dt_mip_w_eff_r <= dt_mip_w_eff;
				dt_wb_vp_r     <= dt_wb_vp;
				dt_h_vp_r      <= dt_h_vp;
				dt_w_p3_r      <= {2'd0, dt_w_p3[15:2]};
				dt_h_p3_r      <= {2'd0, dt_h_p3[15:2]};
				dt_st          <= DT_MIP_BLK2;
			end
			DT_MIP_BLK2: begin
				dt_wb_s1_r <= dt_wb_s1;
				dt_h_s1_r  <= dt_h_s1;
				dt_st      <= DT_MIP_BLK3;
			end
			DT_MIP_BLK3: begin
				dt_wb_eff_r <= dt_wb_eff;
				dt_h_eff_r  <= dt_h_eff;
				dt_st       <= DT_MIP_SUM;
			end
			DT_MIP_SUM: begin
				dt_mip_row_raw_r <= dt_mip_row_raw;
				dt_st            <= DT_MIP_SUM2;
			end
			DT_MIP_SUM2: begin : g_dt_mip_sum2
			reg [31:0] row_ms_v;
				row_ms_v         = dt_mip_row_raw_r << dt_samples_log2;
				dt_mip_row_ms_r  <= row_ms_v;
				dt_mip_row_eff_r <= (dt_mip_idx == 4'd0 && dt_tex_raw[159:128] != 32'd0) ? dt_tex_raw[159:128] : row_ms_v;
				dt_mip_wait_cnt  <= 3'd0;
				dt_st            <= DT_MIP_WAIT;
			end
			DT_MIP_WAIT: begin
				dt_slice_calc_r    <= dt_slice_calc;
				dt_mip_plane_eff_r <= dt_mip_plane_eff;
				dt_mip_r64_co_r    <= dt_mip_r64_co;
				if ((dt_mip_wait_cnt == 3'd0) && (dt_mip_idx == 4'd0) &&
				    (dt_tex_raw[159:128] != 32'd0) && (dt_tex_raw[159:128] != dt_mip_row_ms_r)) begin
					dt_fault <= 1'b1;
					dt_fault_addr <= dt_req_addr_r;
					dt_tex_valid <= 1'b0;
					dt_st <= DT_NULL;
				end else if (dt_mip_wait_cnt < 3'd5) begin
					dt_mip_wait_cnt <= dt_mip_wait_cnt + 3'd1;
				end else if (dt_mip_wait_cnt == 3'd5) begin
					dt_mip_acc_next_r  <= dt_mip_acc_next;
					dt_mip_acc_gt_4g_r <= dt_mip_acc_gt_4g;
					dt_mip_wait_cnt    <= 3'd6;
				end else if (dt_mip_wait_cnt == 3'd6) begin
					dt_slice_lt_acc_r  <= ({16'd0, dt_tex_raw[191:160]} < dt_mip_acc_next_r);
					dt_slice_ne_acc_r  <= ({16'd0, dt_tex_raw[191:160]} != dt_mip_acc_next_r);
					dt_mip_wait_cnt    <= 3'd7;
				end else begin
					if (dt_mip_acc_gt_4g_r) begin
						dt_fault <= 1'b1;
						dt_fault_addr <= dt_req_addr_r;
						dt_tex_valid <= 1'b0;
						dt_st <= DT_NULL;
					end else if (dt_img_type == 3'd2) begin
						/* 3D image: validate level-0 slice_pitch_bytes and compute plane_l * depth_l */
						if ((dt_mip_idx == 4'd0) && (dt_tex_raw[191:160] != 32'd0) &&
						    ((dt_tex_raw[165:160] != 6'd0) || dt_slice_ne_acc_r)) begin
							dt_fault <= 1'b1;
							dt_fault_addr <= dt_req_addr_r;
							dt_tex_valid <= 1'b0;
							dt_st <= DT_NULL;
						end else if (dt_mip_acc_next_r[32] && (dt_mip_d > 16'd1)) begin
							dt_fault <= 1'b1;
							dt_fault_addr <= dt_req_addr_r;
							dt_tex_valid <= 1'b0;
							dt_st <= DT_NULL;
						end else begin
							dt_mip_row_eff_r <= (dt_mip_idx == 4'd0 && dt_tex_raw[191:160] != 32'd0) ?
							                    dt_tex_raw[191:160] : dt_mip_acc_next_r[31:0];
							dt_h_eff_r       <= dt_mip_d;
							dt_mip_wait_cnt  <= 3'd0;
							dt_mul_total_r   <= dt_mip_acc_next_r[32];
							dt_st            <= DT_TOTAL_WAIT;
						end
					end else begin
						dt_mip_acc_48 <= dt_mip_acc_next_r;
						dt_mip_w      <= (dt_mip_w[15:1] != 15'd0) ? {1'b0, dt_mip_w[15:1]} : 16'd1;
						dt_mip_h      <= (dt_mip_h[15:1] != 15'd0) ? {1'b0, dt_mip_h[15:1]} : 16'd1;
						dt_mip_idx    <= dt_mip_idx_p1;
						if ((dt_mip_idx_p1 >= dt_tex_raw[123:120]) || (dt_tex_raw[123:120] == 4'd0)) begin
							if ((dt_tex_raw[191:160] != 32'd0) &&
							    ((dt_tex_raw[165:160] != 6'd0) || dt_slice_lt_acc_r)) begin
								dt_fault <= 1'b1;
								dt_fault_addr <= dt_req_addr_r;
								dt_tex_valid <= 1'b0;
								dt_st <= DT_NULL;
							end else if (dt_mip_acc_next_r[32] && (dt_tex_raw[111:96] > 16'd1)) begin
								dt_fault <= 1'b1;
								dt_fault_addr <= dt_req_addr_r;
								dt_tex_valid <= 1'b0;
								dt_st <= DT_NULL;
							end else if (dt_mip_acc_next_r[32] || (dt_tex_raw[111:96] <= 16'd1)) begin
								/* layers == 1 and <= 2^32 bytes: skip total-bytes multiply */
								dt_st <= DT_TEX_WR;
							end else begin
								/* Check eff_slice_pitch * layers <= 2^32 bytes */
								dt_mip_row_eff_r <= (dt_tex_raw[191:160] != 32'd0) ?
								                    dt_tex_raw[191:160] : dt_mip_acc_next_r[31:0];
								dt_h_eff_r       <= dt_tex_raw[111:96];
								dt_mip_wait_cnt  <= 3'd0;
								dt_mul_total_r   <= 1'b0;
								dt_st            <= DT_TOTAL_WAIT;
							end
						end else begin
							dt_st <= DT_MIP_BLK;
						end
					end
				end
			end
			DT_TOTAL_WAIT: begin
				dt_slice_calc_r      <= dt_slice_calc;
				dt_total_acc_next_r  <= dt_total_acc_next;
				dt_total_acc_gt_4g_r <= dt_total_acc_gt_4g;
				dt_total_mul_gt_4g_r <= dt_total_mul_gt_4g;
				if (dt_mip_wait_cnt < 3'd5) begin
					dt_mip_wait_cnt <= dt_mip_wait_cnt + 3'd1;
				end else if (dt_img_type == 3'd2) begin
					/* 3D level total_bytes += plane_l * depth_l */
					if ((!dt_mul_total_r && dt_total_acc_gt_4g_r) ||
					    (dt_mul_total_r && (dt_total_acc_48 != 48'd0))) begin
						dt_fault <= 1'b1;
						dt_fault_addr <= dt_req_addr_r;
						dt_tex_valid <= 1'b0;
						dt_st <= DT_NULL;
					end else begin
						dt_total_acc_48 <= dt_mul_total_r ? 48'h0001_0000_0000 : dt_total_acc_next_r;
						dt_mip_acc_48   <= 48'd0;
						dt_mip_w        <= (dt_mip_w[15:1] != 15'd0) ? {1'b0, dt_mip_w[15:1]} : 16'd1;
						dt_mip_h        <= (dt_mip_h[15:1] != 15'd0) ? {1'b0, dt_mip_h[15:1]} : 16'd1;
						dt_mip_d        <= (dt_mip_d[15:1] != 15'd0) ? {1'b0, dt_mip_d[15:1]} : 16'd1;
						dt_mip_idx      <= dt_mip_idx_p1;
						if ((dt_mip_idx_p1 >= dt_tex_raw[123:120]) || (dt_tex_raw[123:120] == 4'd0)) begin
							dt_st <= DT_TEX_WR;
						end else begin
							dt_st <= DT_MIP_BLK;
						end
					end
				end else begin
					/* Non-3D arrayed/cube image: check eff_slice_pitch * layers <= 2^32 bytes */
					if (dt_total_mul_gt_4g_r) begin
						dt_fault <= 1'b1;
						dt_fault_addr <= dt_req_addr_r;
						dt_tex_valid <= 1'b0;
						dt_st <= DT_NULL;
					end else begin
						dt_st <= DT_TEX_WR;
					end
				end
			end
			DT_TEX_WR: begin
				if (dt_wr_cnt == 3'd6) begin
					dt_wr_cnt <= 3'd0;
					if ((dt_op[1:0] != 2'd2) && (dt_op[1:0] != 2'd3) && !(dt_samp_valid && (dt_samp_cs == dt_cs) && (dt_samp_vs == dt_vs) && (dt_samp_idx == dt_samp))) begin
						dt_req_kind_r <= 2'd1;
						dt_st <= DT_REQ_PREP;
					end else
						dt_st <= DT_WAIT_DESC;
				end else begin
					dt_wr_cnt <= dt_wr_cnt_next;
				end
			end
			DT_SAMP_REQ: begin
				if (tu_req_ready_i) begin
					dt_req_active_r <= 1'b0;
					dt_st <= DT_SAMP_RSP;
				end
			end
			DT_SAMP_RSP: if (rsp_valid && rsp_tag == 8'h81) begin
				dt_samp_valid <= 1'b0;
				if (rsp_error) begin
					/* Primary bus/MMU/PROT fault is already reported by atg_mc/atg_mmu;
					 * drain downstream via DT_NULL without raising a secondary dt_fault. */
					dt_st <= DT_NULL;
				end else begin
					dt_samp_raw <= dt_rsp_samp128;
					dt_st       <= DT_SAMP_CHK;
				end
			end
			DT_SAMP_CHK: begin : g_dt_samp_chk
				reg bad_addr, bad_mm, bad_ycc, bad_samp;
				bad_addr = (dt_samp_raw[31:24] > ((ENABLE_MIRROR_CLAMP_TO_EDGE != 0) ? 8'd4 : 8'd3)) ||
				           (dt_samp_raw[39:32] > ((ENABLE_MIRROR_CLAMP_TO_EDGE != 0) ? 8'd4 : 8'd3)) ||
				           (dt_samp_raw[47:40] > ((ENABLE_MIRROR_CLAMP_TO_EDGE != 0) ? 8'd4 : 8'd3));
				bad_samp = (|dt_samp_raw[7:1]) || (|dt_samp_raw[15:9]) || (|dt_samp_raw[23:17]) ||
				           (|dt_samp_raw[55:49]) || (|dt_samp_raw[63:59]) ||
				           (|dt_samp_raw[111:106]) ||
				           /* the border color index, of a custom border color only */
				           ((dt_samp_raw[105:104] == 2'd3) && (|dt_samp_raw[119:116]));
				bad_mm   = (dt_samp_raw[122:121] == 2'd3) ||
				           ((dt_samp_raw[122:121] != 2'd0) && ((ENABLE_SAMPLER_MINMAX == 0) || dt_samp_raw[48] || dt_samp_raw[123]));
				bad_ycc  = (dt_samp_raw[123] && ((ENABLE_SAMPLER_YCBCR == 0) || (ycbcr_tbl_va == 64'd0) ||
				            dt_samp_raw[48] || (dt_samp_raw[122:121] != 2'd0) || dt_samp_raw[120] ||
				            (dt_samp_raw[31:24] != 8'd2) || (dt_samp_raw[39:32] != 8'd2) || (dt_samp_raw[47:40] != 8'd2))) ||
				           (!dt_samp_raw[123] && (dt_samp_raw[127:124] != 4'd0));
				if (bad_addr || bad_samp || bad_mm || bad_ycc) begin
					dt_fault      <= 1'b1;
					dt_fault_addr <= dt_req_addr_r;
					dt_st         <= DT_NULL;
				end else if ((ENABLE_SAMPLER_YCBCR != 0) && dt_samp_raw[123] &&
				             !(dt_ycbcr_valid && (dt_ycbcr_idx == dt_samp_raw[127:124]))) begin
					dt_samp_vs    <= dt_vs;
					dt_samp_cs    <= dt_cs;
					dt_samp_idx   <= dt_samp;
					dt_req_kind_r <= 2'd2;
					dt_st         <= DT_REQ_PREP;
				end else begin
					dt_samp_valid <= 1'b1;
					dt_samp_vs    <= dt_vs;
					dt_samp_cs    <= dt_cs;
					dt_samp_idx   <= dt_samp;
					dt_wr_cnt     <= 3'd0;
					dt_st         <= DT_SAMP_WR;
				end
			end
			DT_YCBCR_REQ: begin
				if (ENABLE_SAMPLER_YCBCR != 0) begin
					if (tu_req_ready_i) begin
						dt_req_active_r <= 1'b0;
						dt_st <= DT_YCBCR_RSP;
					end
				end else begin
					dt_req_active_r <= 1'b0;
					dt_st <= DT_IDLE;
				end
			end
			DT_YCBCR_RSP: begin
				if (ENABLE_SAMPLER_YCBCR != 0) begin
					if (rsp_valid && rsp_tag == 8'h82) begin
						if (rsp_error) begin
							dt_st <= DT_NULL;
						end else begin
							dt_ycbcr_cfg_tmp  <= {rsp_rdata[8], rsp_rdata[2:0]};
							dt_ycbcr_bad_lo_r <= (rsp_rdata[7:0] > 8'd4) || (rsp_rdata[15:8] > 8'd1) ||
							                     (rsp_rdata[23:16] > 8'd1) || (rsp_rdata[31:24] > 8'd1) ||
							                     (rsp_rdata[39:32] > 8'd1) || (rsp_rdata[47:40] > 8'd1);
							dt_ycbcr_bad_hi_r <= (rsp_rdata[63:48] != 16'd0) ||
							                     (rsp_rdata[69:64] != 6'd0) || (rsp_rdata[101:96] != 6'd0) ||
							                     (rsp_rdata[133:128] != 6'd0) || (rsp_rdata[197:192] != 6'd0);
							dt_st             <= DT_YCBCR_CHK;
						end
					end
				end else begin
					dt_st <= DT_IDLE;
				end
			end
			DT_YCBCR_CHK: begin
				if (ENABLE_SAMPLER_YCBCR != 0) begin
					if (dt_ycbcr_bad_lo_r || dt_ycbcr_bad_hi_r) begin
						dt_fault      <= 1'b1;
						dt_fault_addr <= dt_req_addr_r;
						dt_st         <= DT_NULL;
					end else begin
						dt_ycbcr_cfg   <= dt_ycbcr_cfg_tmp;
						dt_ycbcr_idx   <= dt_samp_raw[127:124];
						dt_ycbcr_valid <= 1'b1;
						dt_samp_valid  <= 1'b1;
						dt_wr_cnt      <= 3'd0;
						dt_st          <= DT_SAMP_WR;
					end
				end else begin
					dt_st <= DT_IDLE;
				end
			end
			DT_SAMP_WR: begin
				if (dt_wr_cnt == 3'd1) begin
					dt_st <= DT_WAIT_DESC;
				end else begin
					dt_wr_cnt <= 3'd1;
				end
			end
			DT_WAIT_DESC: if (!desc_busy) begin
				dt_st <= DT_OP_CHK;
			end
			DT_OP_CHK: begin
				if (dt_op_bad_tbuf || dt_op_bad_ycc || dt_op_bad_mm || dt_op_bad_one_tap) begin
					dt_fault <= 1'b1;
					dt_fault_addr <= dt_samp_byte_addr;
					dt_st <= DT_NULL;
				end else begin
					dt_st <= DT_ISSUE;
				end
			end
			DT_ISSUE: if (addr_tx_ready) begin
				dt_st <= DT_IDLE;
			end
			default: dt_st <= DT_IDLE;
			endcase
		end
	end

wire [31:0] ta_base_hi;
wire [15:0] ta_addr_cy;
wire addr_busy;
	atg_tu_addr #(
		.ENABLE_BILINEAR(ENABLE_BILINEAR),
		.ENABLE_MIPMAP(ENABLE_MIPMAP),
		.ENABLE_TRILINEAR(ENABLE_TRILINEAR),
		.ENABLE_3D_CUBE(ENABLE_3D_CUBE),
		.ENABLE_BC(ENABLE_BC),
		.ENABLE_BC6H(ENABLE_BC6H),
		.ENABLE_BC7(ENABLE_BC7),
		.ENABLE_ETC2(ENABLE_ETC2),
		.ENABLE_ANISO(ENABLE_ANISO),
		.ENABLE_SEAMLESS_CUBE(ENABLE_SEAMLESS_CUBE),
		.ENABLE_ARRAY(ENABLE_ARRAY),
		.ENABLE_MSAA(ENABLE_MSAA),
		.ENABLE_FFILT(ENABLE_FFILT),
		.ONE_TAP(ONE_TAP),
		.ENABLE_TEXEL_BUFFER(ENABLE_TEXEL_BUFFER),
		.ENABLE_ASTC(ENABLE_ASTC),
		.ENABLE_ASTC_HDR(ENABLE_ASTC_HDR),
		.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX),
		.ENABLE_SAMPLER_YCBCR(ENABLE_SAMPLER_YCBCR)
	) addr (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.st_we(dt_st_we ? 1'b1 : st_we), .st_idx(dt_st_we ? dt_st_idx : st_idx), .st_wdata(dt_st_we ? dt_st_wdata : st_wdata),
		.desc_busy(desc_busy), .addr_busy(addr_busy),
		.tx_valid(addr_tx_valid), .tx_ready(addr_tx_ready), .tx_op((dt_st == DT_ISSUE) ? dt_op : tx_op),
		.tx_slot((dt_st == DT_ISSUE) ? 6'd0 : tx_slot[5:0]),
		.tx_samp_slot((dt_st == DT_ISSUE) ? 6'd0 : tx_samp_slot[5:0]),
		.tx_vs((dt_st == DT_ISSUE) ? dt_vs : tx_vs), .tx_mask((dt_st == DT_ISSUE) ? dt_mask : tx_mask),
		.tx_coord((dt_st == DT_ISSUE) ? dt_coord : tx_coord), .tx_off((dt_st == DT_ISSUE) ? dt_off : tx_off),
		.tx_tag((dt_st == DT_ISSUE) ? dt_tag : tx_tag),
		.tx_last((dt_st == DT_ISSUE) ? dt_last : tx_last),
		.ta_valid(ta_valid), .ta_ready(ta_ready), .ta_addr(ta_addr), .ta_base_hi(ta_base_hi), .ta_addr_cy(ta_addr_cy),
		.ta_tbuf_hi(ta_tbuf_hi), .ta_bord(ta_bord),
		.ta_wts(ta_wts), .ta_tag(ta_tag), .ta_mask(ta_mask), .ta_ctl(ta_ctl), .ta_bcol_idx(ta_bcol_idx),
		.ta_red_mode(ta_red_mode), .ta_ycbcr_en(ta_ycbcr_en), .ta_ycbcr_idx(ta_ycbcr_idx),
		.ta_value(ta_value), .ta_last(ta_last)
	);


	atg_tu_cache #(
		.ADDR_W(ADDR_W),
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.TC_BYTES(L1_CACHE_KB * 1024),
		.NBANKS(L1_BANKS),
		.CTL_W(61)
	) cache (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort), .inv(inv), .cache_busy(cache_busy),
		.ta_valid(ta_valid), .ta_ready(ta_ready), .ta_addr(ta_addr), .ta_base_hi(ta_base_hi), .ta_addr_cy(ta_addr_cy),
		.ta_tbuf_hi(ta_tbuf_hi), .ta_bord(ta_bord),
		.ta_wts(ta_wts), .ta_tag(ta_tag), .ta_mask(ta_mask),
		.ta_ctl({ta_ycbcr_idx, ta_ycbcr_en, ta_red_mode, ta_bcol_idx, ta_ctl}),
		.ta_value(ta_value), .ta_last(ta_last),
		.tc_valid(tc_valid), .tc_ready(tc_ready), .tc_texels(tc_texels), .tc_bord(tc_bord),
		.tc_lo(tc_lo), .tc_wts(tc_wts),
		.tc_tag(tc_tag), .tc_mask(tc_mask), .tc_ctl(tc_ctl_ext), .tc_value(tc_value), .tc_last(tc_last),
		.req_valid(cache_req_valid), .req_ready(cache_req_ready), .req_write(cache_req_write), .req_line(cache_req_line), .req_be(cache_req_be), .req_wdata(cache_req_wdata), .req_tag(cache_req_tag), .rsp_valid(rsp_valid && !rsp_tag[7]), .rsp_write(rsp_write), .rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata), .rsp_error(rsp_error)
	);

	/* The two paths: passes are dispatched to the appropriate filter path
	 * (filter for 8-bit/UNORM8, ffilt for fp32) without mutual idle waiting.
	 * An in-order commit FIFO records the issue sequence of quads so that
	 * results from both paths return to the SU in strictly in-order fashion. */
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

	/* The fp32 path's output queue (in g_ffilt below). */
assign f_tr_ready_raw = f_fifo_in_ready;
assign f_tr_data = f_fifo_out[511:0];
assign f_tr_tag = f_fifo_out[527:512];
assign f_tr_last = f_fifo_out[528];

	/* Order FIFO: records the path (0: filter, 1: ffilt) of each committed quad */
wire f32 = (ENABLE_FFILT != 0) && tc_ctl[20];
wire order_in_valid = tc_valid && tc_ready && !tc_ctl[4];
wire [4:0] order_count;

	/* Inline 16-entry order storage (8-way banked mem for fanout <= 9) + registered head copies */
	wire rst_sync = !rst_n;

reg [3:0] ord_wp [0:7];

reg [3:0] ord_rp [0:7];
reg [4:0] ord_cnt_r;
reg       ord_valid_r;
wire order_in_ready = !ord_cnt_r[4];
assign order_out_valid = ord_valid_r;
assign order_count = ord_cnt_r;
wire [4:0] ord_cnt_inc = ord_cnt_r ^ {&ord_cnt_r[3:0], &ord_cnt_r[2:0], &ord_cnt_r[1:0], ord_cnt_r[0], 1'b1};
wire [4:0] ord_cnt_dec = ord_cnt_r ^ {!(&ord_cnt_r[3:0]) ? 1'b0 : 1'b1,
	                                      (ord_cnt_r[2:0] == 3'd0), (ord_cnt_r[1:0] == 2'd0), !ord_cnt_r[0], 1'b1};
wire order_push = order_in_valid && order_in_ready;
wire order_pop  = order_out_valid && order_out_ready;
	integer gbi;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			for (gbi = 0; gbi < 8; gbi = gbi + 1) begin
				ord_wp[gbi] <= 4'd0;
				ord_rp[gbi] <= 4'd0;
			end
			ord_cnt_r   <= 5'd0;
			ord_valid_r <= 1'b0;
		end else if (sess_abort) begin
			for (gbi = 0; gbi < 8; gbi = gbi + 1) begin
				ord_wp[gbi] <= 4'd0;
				ord_rp[gbi] <= 4'd0;
					end
			ord_cnt_r   <= 5'd0;
			ord_valid_r <= 1'b0;
		end else begin
			for (gbi = 0; gbi < 8; gbi = gbi + 1) begin
				if (order_push) ord_wp[gbi] <= ord_wp[gbi] ^ {&ord_wp[gbi][2:0], &ord_wp[gbi][1:0], ord_wp[gbi][0], 1'b1};
				if (order_pop)  ord_rp[gbi] <= ord_rp[gbi] ^ {&ord_rp[gbi][2:0], &ord_rp[gbi][1:0], ord_rp[gbi][0], 1'b1};
			end
			if (order_push && !order_pop) begin
				ord_cnt_r   <= ord_cnt_inc;
				ord_valid_r <= 1'b1;
			end else if (!order_push && order_pop) begin
				ord_cnt_r   <= ord_cnt_dec;
				if (ord_cnt_r == 5'd1)
					ord_valid_r <= 1'b0;
			end
		end
	end
wire [67:0] ord_path_rep;

reg [15:0] ord_mem [0:7];
	genvar gb, gof;
	generate
		for (gb = 0; gb < 8; gb = gb + 1) begin : g_ord_bank
		wire [3:0] wp_n = ord_wp[gb];
		wire [3:0] rp_n = ord_rp[gb] ^ {&ord_rp[gb][2:0], &ord_rp[gb][1:0], ord_rp[gb][0], 1'b1};
		wire       mem_rd = ord_mem[gb][rp_n];
		wire       take_n = (!ord_valid_r && order_push) || (order_pop && (ord_cnt_r == 5'd1) && order_push);
			always @(posedge clk) begin
				if (order_push) ord_mem[gb][wp_n] <= f32;
			end
			for (gof = 0; gof < 9; gof = gof + 1) begin : g_ord_rep
			localparam integer BIT_IDX = gb * 9 + gof;
				if (BIT_IDX < 68) begin : g_bit

				reg head_bit;
					always @(posedge clk or posedge rst_sync) begin
						if (rst_sync)
							head_bit <= 1'b0;
						else if (sess_abort)
							head_bit <= 1'b0;
						else if (take_n)
							head_bit <= f32;
						else if (order_pop)
							head_bit <= mem_rd;
					end
				assign ord_path_rep[BIT_IDX] = head_bit;
				end
			end
		end
	endgenerate

wire order_can_take = tc_ctl[4] || order_in_ready;
assign tc_ready = (f32 ? f_ready : u_ready) && order_can_take;


	atg_tu_filter #(
		.ENABLE_BILINEAR(ENABLE_BILINEAR),
		.NEAREST_ONLY(NEAREST_ONLY),
		.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX)
	) filter (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.tc_valid(tc_valid && !f32 && order_can_take), .tc_ready(u_ready), .tc_texels(tc_texels),
		.tc_wts(tc_wts), .tc_tag(tc_tag), .tc_mask(tc_mask), .tc_ctl(tc_ctl),
		.tc_red_mode(tc_red_mode),
		.tc_value(tc_value), .tc_last(tc_last), .idle(u_idle),
		.tr_valid(u_tr_valid), .tr_ready(u_tr_ready), .tr_tag(u_tr_tag), .tr_data(u_tr_data),
		.tr_last(u_tr_last)
	);

	generate
	if (ENABLE_FFILT != 0) begin : g_ffilt

		atg_tu_ffilt #(
		.ENABLE_BC(ENABLE_BC),
		.ENABLE_BC6H(ENABLE_BC6H),
		.ENABLE_BC7(ENABLE_BC7),
		.ENABLE_ETC2(ENABLE_ETC2),
			.ENABLE_ASTC(ENABLE_ASTC),
			.ENABLE_ASTC_HDR(ENABLE_ASTC_HDR),
			.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX),
			.ENABLE_SAMPLER_YCBCR(ENABLE_SAMPLER_YCBCR)
		) ffilt (
			.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
			.tc_valid(tc_valid && f32 && order_can_take), .tc_ready(f_ready), .tc_texels(tc_texels),
			.tc_bord(tc_bord), .tc_lo(tc_lo), .tc_wts(tc_wts), .tc_tag(tc_tag), .tc_mask(tc_mask),
			.tc_ctl(tc_ctl), .i_red_mode(tc_red_mode), .i_ycbcr_en(tc_ycbcr_en), .i_ycbcr_cfg(tc_ycbcr_cfg),
			.i_bcol_custom({bcol_tbl[{tc_ctl_ext[53:50], 2'd3}], bcol_tbl[{tc_ctl_ext[53:50], 2'd2}], bcol_tbl[{tc_ctl_ext[53:50], 2'd1}], bcol_tbl[{tc_ctl_ext[53:50], 2'd0}]}),
			.tc_last(tc_last), .idle(f_idle),
			.tr_valid(f_tr_valid_raw), .tr_ready(f_tr_ready_raw), .tr_tag(f_tr_tag_raw), .tr_data(f_tr_data_raw),
			.tr_last(f_tr_last_raw)
		);

		atg_tu_outq #(.W(529)) u_ffilt_outq (
			.clk(clk), .rst_n(rst_n), .flush(sess_abort),
			.in_valid(f_tr_valid_raw),
			.in_ready(f_fifo_in_ready),
			.in_data({f_tr_last_raw, f_tr_tag_raw, f_tr_data_raw}),
			.out_valid(f_tr_valid),
			.out_ready(f_tr_ready),
			.out_data(f_fifo_out),
			.count(f_fifo_count)
		);
	end else begin : g_no_ffilt
	assign f_ready = 1'b1;
	assign f_idle = 1'b1;
	assign f_tr_valid_raw = 1'b0;
	assign f_tr_tag_raw = 16'd0;
	assign f_tr_data_raw = 512'd0;
	assign f_tr_last_raw = 1'b0;
		/* No fp32 path: no output queue. */
	assign f_fifo_in_ready = 1'b1;
	assign f_tr_valid = 1'b0;
	assign f_fifo_out = 529'd0;
	assign f_fifo_count = 3'd0;
	end
	endgenerate

	/* A reduction with a filter it cannot serve does not elaborate. */
	generate
	if ((NEAREST_ONLY != 0) && ((ENABLE_BILINEAR != 0) || (ENABLE_TRILINEAR != 0) ||
	    (ENABLE_3D_CUBE != 0))) begin : g_bad_nearest
		atg_tu_error_nearest_only_needs_no_bilinear_trilinear_3d u_bad ();
	end
	if ((ONE_TAP != 0) && ((ENABLE_BILINEAR != 0) || (ENABLE_3D_CUBE != 0) ||
	    (ENABLE_BC != 0) || (ENABLE_ETC2 != 0) || (ENABLE_FFILT != 0))) begin : g_bad_one_tap
		atg_tu_error_one_tap_needs_no_bilinear_3d_bc_etc2_ffilt u_bad ();
	end
	endgenerate

	/* In-order return based on order_fifo (using replicated scalar FFs per 8b slice) */
wire dt_null_active = (dt_st == DT_NULL) && !order_out_valid && !addr_busy && !ta_valid && !cache_busy && !tc_valid && u_idle && f_idle;
	wire [511:0] dt_null_data = ((dt_op[1:0] == 2'd3) || (dt_op[1:0] == 2'd1 && dt_op[6])) ?
		512'd0 : {4{32'h3F800000, 32'd0, 32'd0, 32'd0}};
wire cur_is_f32 = ord_path_rep[66];
	genvar gs;
	generate
	for (gs = 0; gs < 64; gs = gs + 1) begin : g_tr_mux
	assign tr_data[gs*8 +: 8] = dt_null_active ? dt_null_data[gs*8 +: 8] :
			(ord_path_rep[gs] ? f_tr_data[gs*8 +: 8] : u_tr_data[gs*8 +: 8]);
	end
	endgenerate
	assign tr_valid = !sess_abort && (dt_null_active || (order_out_valid && (ord_path_rep[66] ? f_tr_valid : u_tr_valid)));
assign tr_tag[7:0]  = dt_null_active ? dt_tag[7:0]  : (ord_path_rep[64] ? f_tr_tag[7:0]  : u_tr_tag[7:0]);
assign tr_tag[15:8] = dt_null_active ? dt_tag[15:8] : (ord_path_rep[67] ? f_tr_tag[15:8] : u_tr_tag[15:8]);
assign tr_last  = dt_null_active ? dt_last : (ord_path_rep[65] ? f_tr_last : u_tr_last);

wire tr_fire = tr_valid && tr_ready;
assign u_tr_ready = !dt_null_active && order_out_valid && !cur_is_f32 && tr_ready;
assign f_tr_ready = !dt_null_active && order_out_valid &&  cur_is_f32 && tr_ready;
assign order_out_ready = !dt_null_active && tr_fire;

	assign busy = addr_busy || ta_valid || tc_valid || tr_valid || desc_busy || cache_busy || (dt_st != DT_IDLE) ||
		!u_idle || !f_idle || order_out_valid || f_tr_valid || req_valid;

	/* Anisotropic filtering engine */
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
		cache_req_write, cache_req_be, cache_req_wdata,
		aniso_req_ready, aniso_samp_valid,
		aniso_samp_u, aniso_samp_v, aniso_samp_weight, aniso_res_valid, aniso_res_texel,
		tc_bord, tc_lo, f_tr_ready_raw, dt_tsz_co_un, dt_ssz_co_un, dt_tba_co_un, dt_sba_co_un, dt_yba_co_un, dt_wrc_co_un};
endmodule

`default_nettype wire
