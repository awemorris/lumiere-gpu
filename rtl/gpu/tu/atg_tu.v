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
	wire dt_tex_hit_in   = dt_tex_valid && (dt_tex_cs == tx_cs) && (dt_tex_vs == tx_vs) && (dt_tex_idx == tx_slot);
	wire dt_samp_hit_in  = !dt_need_samp || (dt_samp_valid && (dt_samp_cs == tx_cs) && (dt_samp_vs == tx_vs) && (dt_samp_idx == tx_samp_slot));

	wire dt_req_active = (dt_st == DT_TEX_REQ) || (dt_st == DT_SAMP_REQ);
	wire [63:0] dt_tex_byte_addr, dt_samp_byte_addr;
	reg [63:0] dt_req_va_r, dt_tex_va_r, dt_samp_va_r;
	reg dt_tex_row_nz_r, dt_tex_sl_nz_r;
	(* keep = "true", dont_touch = "true" *) reg [LINE_SHIFT-5:0] dt_samp_wsel_r [0:7];
	integer isw;
	wire dt_tba_co_un, dt_sba_co_un;
	am_add #(.W(64)) u_dt_tba (.a(dt_tex_va_r),  .b({46'd0, dt_slot[12:0], 5'd0}), .ci(1'b0), .s(dt_tex_byte_addr),  .co(dt_tba_co_un));
	am_add #(.W(64)) u_dt_sba (.a(dt_samp_va_r), .b({47'd0, dt_samp[12:0], 4'd0}), .ci(1'b0), .s(dt_samp_byte_addr), .co(dt_sba_co_un));
	wire [63:0] dt_cur_byte_addr  = (dt_st == DT_TEX_REQ || dt_st == DT_TEX_RSP || dt_st == DT_MIP_SUM) ? dt_tex_byte_addr : dt_samp_byte_addr;
	wire [2:0] dt_wr_cnt_next;
	wire dt_wrc_co_un;
	am_add #(.W(3)) u_dt_wrc (.a(dt_wr_cnt), .b(3'd1), .ci(1'b0), .s(dt_wr_cnt_next), .co(dt_wrc_co_un));

	wire cache_req_valid, cache_req_ready;
	wire cache_req_write;
	wire [ADDR_W-LINE_SHIFT-1:0] cache_req_line;
	wire [LINE_BYTES-1:0] cache_req_be;
	wire [LINE_BYTES*8-1:0] cache_req_wdata;
	wire [7:0] cache_req_tag;

	assign req_valid = dt_req_active ? 1'b1 : cache_req_valid;
	assign req_write = dt_req_active ? 1'b0 : cache_req_write;
	assign req_line  = dt_req_active ? dt_cur_byte_addr[ADDR_W-1:LINE_SHIFT] : cache_req_line;
	assign req_be    = dt_req_active ? {LINE_BYTES{1'b0}} : cache_req_be;
	assign req_wdata = dt_req_active ? {(LINE_BYTES*8){1'b0}} : cache_req_wdata;
	assign req_tag   = dt_req_active ? ((dt_st == DT_TEX_REQ) ? 8'h80 : 8'h81) : cache_req_tag;
	assign cache_req_ready = req_ready && !dt_req_active;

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
	wire [31:0] dt_word_img = {dt_tex_raw[111:96], dt_samples_log2, dt_img_type, dt_tex_raw[208], 4'd0, dt_tex_raw[123:120]};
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
	reg [31:0] dt_mip_acc;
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

	wire [15:0] dt_ra_mask = (dt_samples_log2 != 2'd0) ? 16'd1 :
	                         (dt_tex_raw[212:211] == 2'd1) ? 16'd1 :
	                         (dt_tex_raw[212:211] == 2'd2) ? 16'd3 :
	                         (dt_tex_raw[212:211] == 2'd3) ? 16'd7 : 16'd0;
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
	reg [2:0]  dt_mip_fmt_cls_r;
	reg [15:0] dt_mip_w_eff_r;
	reg [31:0] dt_mip_row_raw_r;
	wire [31:0] dt_mip_row_raw =
		(dt_mip_fmt_cls_r == 3'd0) ? {16'd0, dt_mip_w_eff_r} :
		(dt_mip_fmt_cls_r == 3'd1) ? {15'd0, dt_mip_w_eff_r, 1'b0} :
		(dt_mip_fmt_cls_r == 3'd3) ? {13'd0, dt_mip_w_eff_r, 3'b0} :
		(dt_mip_fmt_cls_r == 3'd4) ? {12'd0, dt_mip_w_eff_r, 4'b0} :
		(dt_mip_fmt_cls_r == 3'd5) ? {15'd0, dt_mip_w_eff_r[15:2], 3'b0} :
		(dt_mip_fmt_cls_r == 3'd6) ? {14'd0, dt_mip_w_eff_r[15:2], 4'b0} :
		                             {14'd0, dt_mip_w_eff_r, 2'd0};
	wire [31:0] dt_mip_row_raw_ms = dt_mip_row_raw << dt_samples_log2;
	wire [31:0] dt_mip_row_eff = (dt_mip_idx == 4'd0 && dt_tex_row_nz_r) ? dt_tex_raw[159:128] :
		dt_mip_row_raw_r;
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
	wire [31:0] dt_mip_plane_eff = !dt_tex_raw[208] ? {dt_mip_plane_64[31:6], 6'd0} : dt_slice_calc[31:0];
	wire [31:0] dt_mip_acc_next;
	am_add #(.W(32)) u_dt_mip_acc (.a(dt_mip_acc), .b(dt_mip_plane_eff_r), .ci(1'b0), .s(dt_mip_acc_next), .co());
	wire [31:0] dt_slice_cmp_d;
	wire        dt_slice_ge_acc;
	reg         dt_chk_sl_nz_r;
	reg         dt_mip_fault_r, dt_row_fault_r;
	am_add #(.W(32)) u_dt_slice_cmp (.a(dt_tex_raw[191:160]), .b(~dt_mip_acc), .ci(1'b1), .s(dt_slice_cmp_d), .co(dt_slice_ge_acc));
	wire        dt_slice_lt_acc = !dt_slice_ge_acc;
	wire [31:0] dt_slice_pitch = dt_tex_sl_nz_r ? dt_tex_raw[191:160] : dt_mip_acc;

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

	reg        dt_st_we_r;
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
			dt_st_idx_r   <= 10'd0;
			dt_st_wdata_r <= 32'd0;
		end else begin
			dt_st_we_r    <= dt_st_we;
			dt_st_idx_r   <= dt_st_idx;
			dt_st_wdata_r <= dt_st_wdata;
		end
	end

`ifdef SYNTH_KINTEX7
	wire [63:0] desc_bind_va_t0, desc_bind_va_t1, desc_bind_va_s0, desc_bind_va_s1;
	wire [15:0] desc_bind_size_t0, desc_bind_size_t1, desc_bind_size_s0, desc_bind_size_s1;
	wire [31:0] st_wdata_bc0, st_wdata_bc1, st_wdata_bc2, st_wdata_bc3;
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
`endif

	integer dt_bp, dt_s;
	reg [31:0] bcol_tbl [0:63];
	reg [5:0]  bcol_widx;
	wire [5:0] bcol_widx_p1;
	wire bcol_co_unused;
	am_add #(.W(6)) u_bcol_widx_add (.a(bcol_widx), .b(6'd1), .ci(1'b0), .s(bcol_widx_p1), .co(bcol_co_unused));

	(* keep = "true" *) wire bcol_we_lo = st_we && (st_idx == {1'b0, GHCI_S_BORDER_DATA});
	(* keep = "true" *) wire bcol_we_hi = st_we && (st_idx == {1'b0, GHCI_S_BORDER_DATA});
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] bcol_widx_hi;
	(* keep = "true" *) wire tva_en0 = desc_bind_valid && !desc_bind_kind;
	(* keep = "true" *) wire tva_en1 = desc_bind_valid && !desc_bind_kind;
	(* keep = "true" *) wire tva_en2 = desc_bind_valid && !desc_bind_kind;
	(* keep = "true" *) wire tva_en3 = desc_bind_valid && !desc_bind_kind;
	(* keep = "true" *) wire sva_en0 = desc_bind_valid && desc_bind_kind;
	(* keep = "true" *) wire sva_en1 = desc_bind_valid && desc_bind_kind;
	(* keep = "true" *) wire sva_en2 = desc_bind_valid && desc_bind_kind;
	(* keep = "true" *) wire sva_en3 = desc_bind_valid && desc_bind_kind;

	always @(posedge clk or posedge rst_inv_tu_bc) begin
		if (rst_inv_tu_bc) begin : g_bcol_rst
			integer bi;
			bcol_widx <= 6'd0;
			bcol_widx_hi <= 6'd0;
			for (bi = 0; bi < 64; bi = bi + 1)
				bcol_tbl[bi] <= 32'd0;
		end else begin
			if (st_we && (st_idx == {1'b0, GHCI_S_BORDER_IDX})) begin
				bcol_widx <= st_wdata[5:0];
				bcol_widx_hi <= st_wdata[5:0];
			end else if (bcol_we_lo) begin
				bcol_widx <= bcol_widx_p1;
				bcol_widx_hi <= bcol_widx_p1;
			end
			if (bcol_we_lo) begin
				case (bcol_widx[1:0])
				2'd0: bcol_tbl[bcol_widx][15:0] <= st_wdata_bc0[15:0];
				2'd1: bcol_tbl[bcol_widx][15:0] <= st_wdata_bc1[15:0];
				2'd2: bcol_tbl[bcol_widx][15:0] <= st_wdata_bc2[15:0];
				2'd3: bcol_tbl[bcol_widx][15:0] <= st_wdata_bc3[15:0];
				endcase
			end
			if (bcol_we_hi) begin
				case (bcol_widx_hi[1:0])
				2'd0: bcol_tbl[bcol_widx_hi][31:16] <= st_wdata_bc0[31:16];
				2'd1: bcol_tbl[bcol_widx_hi][31:16] <= st_wdata_bc1[31:16];
				2'd2: bcol_tbl[bcol_widx_hi][31:16] <= st_wdata_bc2[31:16];
				2'd3: bcol_tbl[bcol_widx_hi][31:16] <= st_wdata_bc3[31:16];
				endcase
			end
		end
	end

	wire [255:0] dt_rsp_raw_w  = rsp_rdata[(LINE_BYTES > 32 ? (dt_tex_byte_addr[5] ? 256 : 0) : 0) +: 256];
	wire [67:0]  dt_fmt_inf_w  = atg_fmt_info(dt_rsp_raw_w[119:112]);
	wire [22:0]  dt_fmt_feat_w = atg_fmt_feat_caps(dt_rsp_raw_w[119:112], ENABLE_ETC2 != 0, ENABLE_BC != 0, 1'b1);

`ifdef SYNTH_KINTEX7
	wire rst_inv_tu;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h1)) u_ritu (.I0(rst_n), .O(rst_inv_tu));
	(* keep = "true" *) wire tu_sess_rst_dt = st_we && (st_idx == 10'h1FC);
	(* keep = "true" *) wire [3:0] tu_sess_rst_tbl = {4{st_we && (st_idx == 10'h1FC)}};
`else
	wire rst_inv_tu = !rst_n;
	wire tu_sess_rst_dt = st_we && (st_idx == 10'h1FC);
	wire [3:0] tu_sess_rst_tbl = {4{st_we && (st_idx == 10'h1FC)}};
`endif
	genvar gtbp, gts, gtw;
	generate
	for (gtbp = 0; gtbp < 2; gtbp = gtbp + 1) begin : g_tbl_bp
		for (gts = 0; gts < 8; gts = gts + 1) begin : g_tbl_s
			wire tva_wr_raw = desc_bind_valid && !desc_bind_kind && (desc_bind_cs == gtbp[0]) && (desc_bind_set == gts[2:0]);
			wire sva_wr_raw = desc_bind_valid &&  desc_bind_kind && (desc_bind_cs == gtbp[0]) && (desc_bind_set == gts[2:0]);
			wire tva_clr_raw = tu_sess_rst_tbl[gtbp];
			wire sva_clr_raw = tu_sess_rst_tbl[2 + gtbp];
			for (gtw = 0; gtw < 4; gtw = gtw + 1) begin : g_tbl_w
				wire tva_wr_b, sva_wr_b, tva_clr_b, sva_clr_b;
`ifdef SYNTH_KINTEX7
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tw (.O(tva_wr_b),  .I0(tva_wr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sw (.O(sva_wr_b),  .I0(sva_wr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_tc (.O(tva_clr_b), .I0(tva_clr_raw));
				(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_sc (.O(sva_clr_b), .I0(sva_clr_raw));
`else
				assign tva_wr_b  = tva_wr_raw;
				assign sva_wr_b  = sva_wr_raw;
				assign tva_clr_b = tva_clr_raw;
				assign sva_clr_b = sva_clr_raw;
`endif
				wire [15:0] tva_din = gtbp ? desc_bind_va_t1[16*gtw +: 16] : desc_bind_va_t0[16*gtw +: 16];
				wire [15:0] sva_din = gtbp ? desc_bind_va_s1[16*gtw +: 16] : desc_bind_va_s0[16*gtw +: 16];
				always @(posedge clk or posedge rst_inv_tu) begin
					if (rst_inv_tu)
						tex_tbl_va_w[gtbp][gts][gtw] <= 16'd0;
					else if (tva_clr_b)
						tex_tbl_va_w[gtbp][gts][gtw] <= 16'd0;
					else if (tva_wr_b)
						tex_tbl_va_w[gtbp][gts][gtw] <= tva_din;
				end
				always @(posedge clk or posedge rst_inv_tu) begin
					if (rst_inv_tu)
						samp_tbl_va_w[gtbp][gts][gtw] <= 16'd0;
					else if (sva_clr_b)
						samp_tbl_va_w[gtbp][gts][gtw] <= 16'd0;
					else if (sva_wr_b)
						samp_tbl_va_w[gtbp][gts][gtw] <= sva_din;
				end
			end
		end
	end
	endgenerate
	always @(posedge clk or posedge rst_inv_tu) begin
		if (rst_inv_tu) begin
			desc_table_mode <= 1'b0;
			legacy_desc_wr  <= 1'b0;
			for (dt_bp = 0; dt_bp < 2; dt_bp = dt_bp + 1)
				for (dt_s = 0; dt_s < 8; dt_s = dt_s + 1) begin
					tex_tbl_va_nz[dt_bp][dt_s] <= 1'b0;
					tex_tbl_sz[dt_bp][dt_s]  <= 16'd0;
					samp_tbl_va_nz[dt_bp][dt_s] <= 1'b0;
					samp_tbl_sz[dt_bp][dt_s] <= 16'd0;
				end
			dt_st         <= DT_IDLE;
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
		end else begin
			dt_fault      <= 1'b0;
			if (tu_sess_rst_dt) begin
				desc_table_mode <= 1'b0;
				legacy_desc_wr  <= 1'b0;
				dt_tex_valid    <= 1'b0;
				dt_samp_valid   <= 1'b0;
			end
			if (tu_sess_rst_tbl[0]) begin : g_tu_sr0
				integer tj;
				for (tj = 0; tj < 8; tj = tj + 1) begin
					tex_tbl_va_nz[0][tj] <= 1'b0;
					tex_tbl_sz[0][tj]    <= 16'd0;
				end
			end
			if (tu_sess_rst_tbl[1]) begin : g_tu_sr1
				integer tj;
				for (tj = 0; tj < 8; tj = tj + 1) begin
					tex_tbl_va_nz[1][tj] <= 1'b0;
					tex_tbl_sz[1][tj]    <= 16'd0;
				end
			end
			if (tu_sess_rst_tbl[2]) begin : g_tu_sr2
				integer tj;
				for (tj = 0; tj < 8; tj = tj + 1) begin
					samp_tbl_va_nz[0][tj] <= 1'b0;
					samp_tbl_sz[0][tj]    <= 16'd0;
				end
			end
			if (tu_sess_rst_tbl[3]) begin : g_tu_sr3
				integer tj;
				for (tj = 0; tj < 8; tj = tj + 1) begin
					samp_tbl_va_nz[1][tj] <= 1'b0;
					samp_tbl_sz[1][tj]    <= 16'd0;
				end
			end
			if (st_we && ((st_idx >= {1'b0, GHCI_S_TU} && st_idx < 10'h190) || (st_idx[9:8] == GHCI_S_TU_VS[9:8])))
				legacy_desc_wr <= 1'b1;
			if (desc_bind_valid) begin
				desc_table_mode <= 1'b1;
				legacy_desc_wr  <= 1'b0;
				dt_tex_valid    <= 1'b0;
				dt_samp_valid   <= 1'b0;
				if (!desc_bind_kind) begin
					if (!desc_bind_cs) begin
						tex_tbl_va_nz[0][desc_bind_set] <= (desc_bind_va_t0 != 64'd0);
						tex_tbl_sz[0][desc_bind_set] <= desc_bind_size_t0;
					end else begin
						tex_tbl_va_nz[1][desc_bind_set] <= (desc_bind_va_t1 != 64'd0);
						tex_tbl_sz[1][desc_bind_set] <= desc_bind_size_t1;
					end
				end else begin
					if (!desc_bind_cs) begin
						samp_tbl_va_nz[0][desc_bind_set] <= (desc_bind_va_s0 != 64'd0);
						samp_tbl_sz[0][desc_bind_set] <= desc_bind_size_s0;
					end else begin
						samp_tbl_va_nz[1][desc_bind_set] <= (desc_bind_va_s1 != 64'd0);
						samp_tbl_sz[1][desc_bind_set] <= desc_bind_size_s1;
					end
				end
			end
			if (desc_inval || inv) begin
				dt_tex_valid  <= 1'b0;
				dt_samp_valid <= 1'b0;
			end

			case (dt_st)
			DT_IDLE: if (tx_valid && use_mem_desc) begin
				dt_op    <= tx_op;
				dt_slot     <= tx_slot;
				dt_samp     <= tx_samp_slot;
				dt_tex_va_r <= {tex_tbl_va_w[tx_cs][tx_slot[15:13]][3], tex_tbl_va_w[tx_cs][tx_slot[15:13]][2], tex_tbl_va_w[tx_cs][tx_slot[15:13]][1], tex_tbl_va_w[tx_cs][tx_slot[15:13]][0]};
				dt_samp_va_r<= {samp_tbl_va_w[tx_cs][tx_samp_slot[15:13]][3], samp_tbl_va_w[tx_cs][tx_samp_slot[15:13]][2], samp_tbl_va_w[tx_cs][tx_samp_slot[15:13]][1], samp_tbl_va_w[tx_cs][tx_samp_slot[15:13]][0]};
				dt_vs       <= tx_vs;
				dt_cs    <= tx_cs;
				dt_mask  <= tx_mask;
				dt_coord <= tx_coord;
				dt_off   <= tx_off;
				dt_tag   <= tx_tag;
				dt_last  <= tx_last;
				dt_wr_cnt <= 3'd0;
				dt_tex_sz_r      <= tex_tbl_sz[tx_cs][tx_slot[15:13]];
				dt_samp_sz_r     <= samp_tbl_sz[tx_cs][tx_samp_slot[15:13]];
				dt_tex_va_nz_r   <= tex_tbl_va_nz[tx_cs][tx_slot[15:13]];
				dt_samp_va_nz_r  <= samp_tbl_va_nz[tx_cs][tx_samp_slot[15:13]];
				dt_tex_sz_need_r <= dt_tex_sz_need;
				dt_samp_sz_need_r<= dt_samp_sz_need;
				dt_tex_hit_r     <= dt_tex_hit_in;
				dt_samp_hit_r    <= dt_samp_hit_in;
				dt_need_samp_r   <= dt_need_samp;
				dt_st <= DT_CHK;
			end
			DT_CHK: begin
				if (dt_tex_null_chk || dt_samp_null_chk)
					dt_st <= DT_NULL;
				else if (!dt_tex_hit_r)
					dt_st <= DT_TEX_REQ;
				else if (!dt_samp_hit_r)
					dt_st <= DT_SAMP_REQ;
				else
					dt_st <= DT_ISSUE;
			end
			DT_NULL: if (!order_out_valid && !ta_valid && !tc_valid && u_idle && f_idle && tr_ready)
				dt_st <= DT_IDLE;
			DT_TEX_REQ: begin
				dt_req_va_r <= dt_cur_byte_addr;
				if (req_ready)
					dt_st <= DT_TEX_RSP;
			end
			DT_TEX_RSP: if (rsp_valid && rsp_tag == 8'h80) begin : g_dt_tex_rsp
				reg [255:0] raw_v;
				reg bad_sc, bad_ext, bad_depth, bad_fmt, is_blk_v;
				if (rsp_error) begin
					/* Primary bus/MMU/PROT fault is already reported by atg_mc/atg_mmu;
					 * drain downstream via DT_NULL without raising a secondary dt_fault. */
					dt_st <= DT_NULL;
				end else begin
				raw_v = dt_rsp_raw_w;
				is_blk_v = (raw_v[119:112] >= 8'h80) && (raw_v[119:112] <= 8'h99);
				bad_fmt = !dt_fmt_inf_w[0] || (raw_v[208] && !dt_fmt_feat_w[0]);
				bad_sc = (raw_v[199:192] != 8'd1) && (raw_v[199:192] != 8'd2) && (raw_v[199:192] != 8'd4);
				bad_ext = (raw_v[79:64] == 16'd0) || (raw_v[79:64] > 16'd16384) ||
				          (raw_v[95:80] == 16'd0) || (raw_v[95:80] > 16'd16384) ||
				          ((raw_v[207:200] == 8'd0) && (raw_v[95:80] != 16'd1));
				bad_depth = 1'b0;
				if (raw_v[207:200] == 8'd2) begin
					if (raw_v[213] || (ENABLE_3D_CUBE == 0) || (raw_v[111:96] == 16'd0) || (raw_v[111:96] > 16'd2048))
						bad_depth = 1'b1;
				end else if (raw_v[207:200] == 8'd3) begin
					if (ENABLE_3D_CUBE == 0)
						bad_depth = 1'b1;
					else if (!raw_v[213])
						bad_depth = (raw_v[111:96] != 16'd6);
					else
						bad_depth = (ENABLE_ARRAY == 0) || (raw_v[111:96] == 16'd0) ||
						            (raw_v[111:96] > 16'd2048) || raw_v[96] || !dt_is_div3(raw_v[111:96]);
				end else begin
					if (!raw_v[213])
						bad_depth = (raw_v[111:96] != 16'd1);
					else
						bad_depth = (ENABLE_ARRAY == 0) || (raw_v[111:96] == 16'd0) || (raw_v[111:96] > 16'd2048);
				end
				if ((raw_v[127:120] == 8'd0) || (raw_v[127:120] > 8'd13) ||
				    (raw_v[207:200] > 8'd3) || (raw_v[223:214] != 10'd0) || raw_v[209] ||
				    bad_fmt || bad_ext || bad_depth || bad_sc ||
				    ((raw_v[199:192] != 8'd1) &&
				     ((ENABLE_MSAA == 0) || (raw_v[127:120] != 8'd1) || (raw_v[207:200] != 8'd1) || raw_v[208] || is_blk_v))) begin
					dt_fault <= 1'b1;
					dt_fault_addr <= dt_req_va_r;
					dt_st <= DT_NULL;
				end else begin
					dt_tex_raw      <= raw_v;
					dt_tex_row_nz_r <= (raw_v[159:128] != 32'd0);
					dt_tex_sl_nz_r  <= (raw_v[191:160] != 32'd0);
					dt_tex_valid    <= 1'b1;
					dt_tex_vs    <= dt_vs;
					dt_tex_cs    <= dt_cs;
					dt_tex_idx   <= dt_slot;
					dt_wr_cnt    <= 3'd0;
					dt_mip_idx   <= 4'd0;
					dt_mip_w     <= raw_v[79:64];
					dt_mip_h     <= raw_v[95:80];
					dt_mip_acc   <= 32'd0;
					dt_st        <= DT_MIP_SUM;
				end
				end
			end
			DT_MIP_SUM: begin
				dt_mip_w_eff_r   <= dt_mip_w_eff;
				dt_mip_fmt_cls_r <= tu_fmt_row_cls(dt_tex_raw[119:112]);
				dt_st            <= DT_MIP_S0B;
			end
			DT_MIP_S0B: begin
				dt_mip_row_raw_r <= dt_mip_row_raw_ms;
				dt_h_eff_r       <= dt_h_eff;
				dt_st            <= DT_MIP_S1;
			end
			DT_MIP_S1: begin
				dt_row_eff_r <= dt_mip_row_eff;
				dt_row_fault_r <= (dt_mip_idx == 4'd0) && dt_tex_row_nz_r &&
				                  (dt_tex_raw[159:128] != dt_mip_row_raw_r);
				dt_st <= DT_MIP_S1B;
			end
			DT_MIP_S1B: begin
				if (dt_row_fault_r) begin
					dt_fault <= 1'b1;
					dt_fault_addr <= dt_req_va_r;
					dt_tex_valid <= 1'b0;
					dt_st <= DT_NULL;
				end else begin
					dt_st <= DT_MIP_S2;
				end
			end
			DT_MIP_S2: begin
				dt_mip_plane_eff_r <= dt_mip_plane_eff;
				dt_st <= DT_MIP_S3;
			end
			DT_MIP_S3: begin
				dt_mip_acc <= dt_mip_acc_next;
				dt_mip_w   <= (dt_mip_w[15:1] != 15'd0) ? {1'b0, dt_mip_w[15:1]} : 16'd1;
				dt_mip_h   <= (dt_mip_h[15:1] != 15'd0) ? {1'b0, dt_mip_h[15:1]} : 16'd1;
				dt_mip_idx <= dt_mip_idx_p1;
				dt_chk_sl_nz_r <= 1'b0;
				if ((dt_img_type == 3'd2) || (dt_mip_idx_p1 >= dt_tex_raw[123:120]) || (dt_tex_raw[123:120] == 4'd0)) begin
					dt_chk_sl_nz_r <= dt_tex_sl_nz_r;
					dt_st <= DT_MIP_CHK;
				end else
					dt_st <= DT_MIP_SUM;
			end
			DT_MIP_CHK: begin
				dt_chk_sl_nz_r <= 1'b0;
				dt_mip_fault_r <= dt_chk_sl_nz_r && dt_slice_lt_acc;
				dt_st <= DT_MIP_CHK2;
			end
			DT_MIP_CHK2: begin
				if (dt_mip_fault_r) begin
					dt_fault <= 1'b1;
					dt_fault_addr <= dt_req_va_r;
					dt_tex_valid <= 1'b0;
					dt_st <= DT_NULL;
				end else begin
					dt_st <= DT_TEX_WR;
				end
			end
			DT_TEX_WR: begin
				if (dt_wr_cnt == 3'd6) begin
					dt_wr_cnt <= 3'd0;
					if ((dt_op[1:0] != 2'd2) && (dt_op[1:0] != 2'd3) && !(dt_samp_valid && (dt_samp_cs == dt_cs) && (dt_samp_vs == dt_vs) && (dt_samp_idx == dt_samp)))
						dt_st <= DT_SAMP_REQ;
					else
						dt_st <= DT_WAIT_DESC;
				end else begin
					dt_wr_cnt <= dt_wr_cnt_next;
				end
			end
			DT_SAMP_REQ: begin
				dt_req_va_r <= dt_cur_byte_addr;
				for (isw = 0; isw < 8; isw = isw + 1)
					dt_samp_wsel_r[isw] <= dt_samp_byte_addr[LINE_SHIFT-1:4];
				if (req_ready)
					dt_st <= DT_SAMP_RSP;
			end
			DT_SAMP_RSP: if (rsp_valid && rsp_tag == 8'h81) begin
				if (rsp_error) begin
					/* Primary bus/MMU/PROT fault is already reported by atg_mc/atg_mmu;
					 * drain downstream via DT_NULL without raising a secondary dt_fault. */
					dt_st <= DT_NULL;
				end else begin
					for (isw = 0; isw < 8; isw = isw + 1)
						dt_samp_raw[16*isw +: 16] <= rsp_rdata[{dt_samp_wsel_r[isw], 7'd0} + 16*isw +: 16];
					dt_samp_valid <= 1'b1;
					dt_samp_vs    <= dt_vs;
					dt_samp_cs    <= dt_cs;
					dt_samp_idx   <= dt_samp;
					dt_wr_cnt     <= 3'd0;
					dt_st         <= DT_SAMP_WR;
				end
			end
			DT_SAMP_WR: begin
				if (dt_wr_cnt == 3'd1)
					dt_st <= DT_WAIT_DESC;
				else
					dt_wr_cnt <= 3'd1;
			end
			DT_WAIT_DESC: if (!desc_busy && !dt_st_we_r)
				dt_st <= DT_ISSUE;
			DT_ISSUE: if (addr_tx_ready)
				dt_st <= DT_IDLE;
			default: dt_st <= DT_IDLE;
			endcase
		end
	end

	wire [31:0] ta_base_hi;
	wire [15:0] ta_addr_cy;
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
		.clk(clk), .rst_n(rst_n), .st_we(dt_st_we_r ? 1'b1 : st_we), .st_idx(dt_st_we_r ? dt_st_idx_r : st_idx), .st_wdata(dt_st_we_r ? dt_st_wdata_r : st_wdata),
		.desc_busy(desc_busy),
		.tx_valid(addr_tx_valid), .tx_ready(addr_tx_ready), .tx_op((dt_st == DT_ISSUE) ? dt_op : tx_op),
		.tx_slot((dt_st == DT_ISSUE) ? 6'd0 : tx_slot[5:0]),
		.tx_samp_slot((dt_st == DT_ISSUE) ? 6'd0 : tx_samp_slot[5:0]),
		.tx_vs((dt_st == DT_ISSUE) ? dt_vs : tx_vs), .tx_mask((dt_st == DT_ISSUE) ? dt_mask : tx_mask),
		.tx_coord((dt_st == DT_ISSUE) ? dt_coord : tx_coord), .tx_off((dt_st == DT_ISSUE) ? dt_off : tx_off),
		.tx_tag((dt_st == DT_ISSUE) ? dt_tag : tx_tag),
		.tx_last((dt_st == DT_ISSUE) ? dt_last : tx_last),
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
		.clk(clk), .rst_n(rst_n), .inv(inv),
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
	wire order_in_valid = tc_valid && tc_ready && !tc_ctl[4];
	wire order_out_valid, order_out_ready;
	wire [4:0] order_count;

	/* Inline 16-entry order storage (8-way banked mem for fanout <= 9) + registered head copies */
	(* keep = "true" *) wire rst_sync = !rst_n;
	(* keep = "true", dont_touch = "true" *) reg [3:0] ord_wp [0:7];
	(* keep = "true", dont_touch = "true" *) reg [3:0] ord_rp [0:7];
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
	(* keep = "true", dont_touch = "true" *) reg [15:0] ord_mem [0:7];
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
					(* keep = "true", dont_touch = "true" *) reg head_bit;
					always @(posedge clk or posedge rst_sync) begin
						if (rst_sync)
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

`ifndef SYNTH_ASIC
	(* keep_hierarchy = "yes" *)
`endif
	atg_tu_filter #(
		.ENABLE_BILINEAR(ENABLE_BILINEAR)
	) filter (
		.clk(clk), .rst_n(rst_n),
		.tc_valid(tc_valid && !f32 && order_can_take), .tc_ready(u_ready), .tc_texels(tc_texels),
		.tc_wts(tc_wts), .tc_tag(tc_tag), .tc_mask(tc_mask), .tc_ctl(tc_ctl),
		.tc_value(tc_value), .tc_last(tc_last), .idle(u_idle),
		.tr_valid(u_tr_valid), .tr_ready(u_tr_ready), .tr_tag(u_tr_tag), .tr_data(u_tr_data),
		.tr_last(u_tr_last)
	);

	generate
	if (ENABLE_FFILT != 0) begin : g_ffilt
`ifndef SYNTH_ASIC
		(* keep_hierarchy = "yes" *)
`endif
		atg_tu_ffilt ffilt (
			.clk(clk), .rst_n(rst_n),
			.tc_valid(tc_valid && f32 && order_can_take), .tc_ready(f_ready), .tc_texels(tc_texels),
			.tc_bord(tc_bord), .tc_lo(tc_lo), .tc_wts(tc_wts), .tc_tag(tc_tag), .tc_mask(tc_mask),
			.tc_ctl(tc_ctl), .i_bcol_custom({bcol_tbl[{tc_ctl_ext[53:50], 2'd3}], bcol_tbl[{tc_ctl_ext[53:50], 2'd2}], bcol_tbl[{tc_ctl_ext[53:50], 2'd1}], bcol_tbl[{tc_ctl_ext[53:50], 2'd0}]}),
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
	wire [511:0] dt_null_data = (dt_op[1:0] == 2'd3) ? 512'd0 : {4{32'h3F800000, 32'd0, 32'd0, 32'd0}};
	wire cur_is_f32 = ord_path_rep[66];
	genvar gs;
	generate
	for (gs = 0; gs < 64; gs = gs + 1) begin : g_tr_mux
		assign tr_data[gs*8 +: 8] = dt_null_active ? dt_null_data[gs*8 +: 8] :
			(ord_path_rep[gs] ? f_tr_data[gs*8 +: 8] : u_tr_data[gs*8 +: 8]);
	end
	endgenerate
	assign tr_valid = dt_null_active || (order_out_valid && (ord_path_rep[66] ? f_tr_valid : u_tr_valid));
	assign tr_tag[7:0]  = dt_null_active ? dt_tag[7:0]  : (ord_path_rep[64] ? f_tr_tag[7:0]  : u_tr_tag[7:0]);
	assign tr_tag[15:8] = dt_null_active ? dt_tag[15:8] : (ord_path_rep[67] ? f_tr_tag[15:8] : u_tr_tag[15:8]);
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
