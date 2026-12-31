/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_stg: Shader/Texture Group (Type B & C, spec/atg4.md §8.1, §8.2, §8.10).
 *
 * Contains 1..4 STCs connected in a 1-hop registered STG Fabric chain with
 * atg_stg_dist at the FPC end and shared virtual-addressed write-through
 * atg_stg_l2 at the memory end.
 *
 * External FPC/CP interface matches one STC (with SHARED_PT=1), plus one
 * joined memory port (m_req and m_rsp) and MC write-invalidate lane (mc_inv).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_stg #(
	parameter NSTC = 2,
	parameter NPHYS = 4,
	parameter BEAT_W = 32,
	parameter NWARPS = 4,
	parameter WARP_W = (NWARPS <= 2) ? 1 : ((NWARPS <= 4) ? 2 : 3),
	parameter GRP_W = 2,
	parameter NREGS = 32,
	parameter SB_ENTRIES = 4,
	parameter SBE_W = 2,
	parameter UOP_W = 113,
	parameter SHORT_LAT = 9,
	parameter FRAG_RESERVE = 1,
	parameter PACKED = 0,
	parameter PK_SHARED = 0,
	parameter SUBGROUP = 0,
	parameter HAS_MESH = 0,
	parameter MS4 = 0,
	parameter LDS_BYTES = 4096,
	parameter PT_ENTRIES = 64,
	parameter VARY_WORDS = 16,
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter MRT_COUNT = 8,
	parameter DUAL_SOURCE = 1,
	parameter HAS_GFX = 1,
	parameter HAS_TU = 1,
	parameter SKIP_EMPTY = 1,
	parameter GHCI_MINOR = 0,
	parameter ENABLE_DISPATCH_BASE = 0,
	parameter ENABLE_MULTIVIEW = 0,
	parameter ENABLE_NON_UNIFORM_TEX_IDX = 0,
	parameter ENABLE_ZERO_INIT_WG_MEM = 0,
	parameter ENABLE_STORAGE_8BIT = 0,
	parameter ENABLE_STORAGE_16BIT = 0,
	parameter ENABLE_SHADER_INT8 = 0,
	parameter ENABLE_INT64_ATOMIC = 0,
	parameter ENABLE_INT_DOT_PRODUCT = 0,
	parameter ENABLE_VULKAN_MEMORY_MODEL = 0,
	parameter TU_BILINEAR = 1,
	parameter HAS_FFILT = 1,
	parameter TU_ENABLE_ETC2 = 1,
	parameter TU_ENABLE_ARRAY = 1,
	parameter TU_ENABLE_3D_CUBE = 1,
	parameter TU_ENABLE_MIPMAP = 1,
	parameter TU_ENABLE_TRILINEAR = 1,
	parameter TU_ENABLE_BC = 1,
	parameter TU_ENABLE_BC6H = 0,
	parameter TU_ENABLE_BC7 = 0,
	parameter TU_ENABLE_ANISO = 0,
	parameter TU_ENABLE_SEAMLESS_CUBE = 0,
	parameter TU_ENABLE_MSAA = 0,
	parameter TU_NEAREST_ONLY = 0,
	parameter TU_ONE_TAP = 0,
	parameter ENABLE_TEXEL_BUFFER = 0,
	parameter TU_ENABLE_ASTC = 0,
	parameter TU_ENABLE_ASTC_HDR = 0,
	parameter ENABLE_SAMPLER_MINMAX = 0,
	parameter ENABLE_MIRROR_CLAMP_TO_EDGE = 1,
	parameter TU_ENABLE_SAMPLER_YCBCR = 0,
	parameter TU_ENABLE_DEPTH32F_S8 = 0,
	parameter TU_ENABLE_STENCIL8 = 0,
	parameter STC_TU_PIPE = 0,
	parameter L2_SETS = 64,
	parameter L2_WAYS = 4
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [9:0] st_idx,
	input wire [31:0] st_wdata,
	/* From CP */
	input wire cs_kick,
	input wire cs_mesh,
	input wire lc_kick,
	input wire [15:0] chunk_gx,
	input wire [15:0] chunk_gy,
	input wire [15:0] chunk_gz,
	input wire [15:0] chunk_cnt,
	output wire dist_cs_act,
	input wire [3:0] inv,
	input wire scrub,
	input wire inval_l2,
	/* Descriptor Table bind & invalidation */
	input wire desc_bind_valid,
	input wire desc_bind_cs,
	input wire desc_bind_kind,
	input wire [2:0] desc_bind_set,
	input wire [63:0] desc_bind_va,
	input wire [15:0] desc_bind_size,
	input wire desc_inval,
	/* Link (1): Vertex warps from VF */
	input wire vl_req,
	output wire vl_gnt,
	output wire [WARP_W-1:0] vl_slot,
	output wire [7:0] vl_ptbase,
	output wire vl_avail,
	input wire vl_we,
	input wire [5:0] vl_reg,
	input wire [4:0] vl_lane,
	input wire [NPHYS-1:0] vl_lmask,
	input wire [BEAT_W-1:0] vl_data,
	input wire vl_go,
	input wire [31:0] vl_mask,
	input wire [7:0] vl_go_ptbase,
	/* Link (2): Fragment warps from RX */
	input wire fl_req,
	output wire fl_gnt,
	output wire [WARP_W-1:0] fl_slot,
	output wire fl_avail,
	input wire fl_we,
	input wire [5:0] fl_reg,
	input wire [4:0] fl_lane,
	input wire [NPHYS-1:0] fl_lmask,
	input wire [BEAT_W-1:0] fl_data,
	input wire fl_pw_we,
	input wire [11:0] fl_pw_addr,
	input wire [3:0] fl_pw_wmask,
	input wire [127:0] fl_pw_data,
	input wire fl_go,
	input wire [31:0] fl_mask,
	input wire [95:0] fl_info,
	/* Link (3): Shared Spine PT export stream */
	output wire pt_exp_valid,
	input wire pt_exp_ready,
	output wire pt_exp_end,
	output wire [2:0] pt_exp_blk,
	output wire [GRP_W-1:0] pt_exp_grp,
	output wire [6:0] pt_exp_word,
	output wire [NPHYS-1:0] pt_exp_mask,
	output wire [NPHYS*32-1:0] pt_exp_data,
	/* Link (4): Export to ROP */
	output wire ex_valid,
	input wire ex_ready,
	output wire [15:0] ex_seq,
	output wire [31:0] ex_xy,
	output wire [3:0] ex_mask,
	output wire [511:0] ex_color,
	output wire [511:0] ex_color1,
	output wire ex_has_src1,
	output wire [127:0] ex_depth,
	output wire ex_last,
	input wire [15:0] ex_next,
	output wire [166:0] ex_aux,
	/* Joined MC AMB port (from shared L2) */
	output wire m_req_valid,
	input wire m_req_ready,
	output wire m_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BYTES*8-1:0] m_req_wdata,
	output wire [7:0] m_req_tag,
	output wire m_req_atom,
	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [7:0] m_rsp_tag,
	input wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input wire m_rsp_error,
	input wire m_rsp_nocache,
	/* MC write-invalidate lane (no ready) */
	input wire mc_inv_valid,
	input wire [ADDR_W-LINE_SHIFT-1:0] mc_inv_line,
	/* Status & Fault */
	output wire stg_busy,
	output wire stg_abort_empty,
	output wire stg_fault,
	output wire [7:0] stg_fault_kind,
	output wire [63:0] stg_fault_addr,
	output wire [3:0] stg_fault_stage,
	output wire stg_fault_wr
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam PT_DATA_W = NPHYS * 32;
	localparam TAG_W = 12;

	/* Chain signals [0..NSTC]: 0 is FPC/dist side, NSTC is L2 side */
	wire [NSTC:0] l1_valid, l1_we, l1_go;
	wire [1:0] l1_stc [0:NSTC];
	wire [WARP_W-1:0] l1_slot [0:NSTC];
	wire [5:0] l1_reg [0:NSTC];
	wire [4:0] l1_lane [0:NSTC];
	wire [NPHYS-1:0] l1_lmask [0:NSTC];
	wire [BEAT_W-1:0] l1_data [0:NSTC];
	wire [31:0] l1_mask [0:NSTC];
	wire [7:0] l1_ptbase [0:NSTC];

	wire [NSTC:0] l2_valid, l2_we, l2_pw_we, l2_go;
	wire [1:0] l2_stc [0:NSTC];
	wire [WARP_W-1:0] l2_slot [0:NSTC];
	wire [5:0] l2_reg [0:NSTC];
	wire [4:0] l2_lane [0:NSTC];
	wire [NPHYS-1:0] l2_lmask [0:NSTC];
	wire [BEAT_W-1:0] l2_data [0:NSTC];
	wire [11:0] l2_pw_addr [0:NSTC];
	wire [3:0]  l2_pw_wmask [0:NSTC];
	wire [127:0] l2_pw_data [0:NSTC];
	wire [31:0] l2_mask [0:NSTC];
	wire [95:0] l2_info [0:NSTC];

	wire [NSTC:0] l3_valid, l3_ready, l3_end;
	wire [2:0] l3_blk [0:NSTC];
	wire [GRP_W-1:0] l3_grp [0:NSTC];
	wire [6:0] l3_word [0:NSTC];
	wire [NPHYS-1:0] l3_mask [0:NSTC];
	wire [PT_DATA_W-1:0] l3_data [0:NSTC];

	wire [NSTC:0] l4_valid, l4_ready, l4_has_src1, l4_last;
	wire [15:0] l4_seq [0:NSTC];
	wire [31:0] l4_xy [0:NSTC];
	wire [3:0] l4_mask [0:NSTC];
	wire [511:0] l4_color [0:NSTC];
	wire [511:0] l4_color1 [0:NSTC];
	wire [127:0] l4_depth [0:NSTC];
	wire [166:0] l4_aux [0:NSTC];

	wire [NSTC:0] l5_valid, l5_ready, l5_write, l5_insn, l5_atom;
	wire [LA_W-1:0] l5_line [0:NSTC];
	wire [LINE_BYTES-1:0] l5_be [0:NSTC];
	wire [LINE_BITS-1:0] l5_wdata [0:NSTC];
	wire [TAG_W-1:0] l5_tag [0:NSTC];

	wire [NSTC:0] l6_valid, l6_write, l6_error;
	wire [TAG_W-1:0] l6_tag [0:NSTC];
	wire [LINE_BITS-1:0] l6_rdata [0:NSTC];

	wire [NSTC:0] l7_st_we, l7_sess_abort, l7_cs_kick, l7_cs_mesh, l7_lc_kick, l7_scrub, l7_inval_l2;
	wire [NSTC:0] l7_wg_valid, l7_wg_mesh;
	wire [1:0]    l7_wg_stc [0:NSTC];
	wire [47:0]   l7_wg_id  [0:NSTC];
	wire [NWARPS-1:0] l7_wg_slot_mask [0:NSTC];
	wire [NSTC:0] l7_desc_bind_valid, l7_desc_bind_cs, l7_desc_bind_kind, l7_desc_inval;
	wire [9:0] l7_st_idx [0:NSTC];
	wire [31:0] l7_st_wdata [0:NSTC];
	wire [3:0] l7_inv [0:NSTC];
	wire [2:0] l7_desc_bind_set [0:NSTC];
	wire [63:0] l7_desc_bind_va [0:NSTC];
	wire [15:0] l7_desc_bind_size [0:NSTC];

	wire [NSTC:0] l8_ret_valid, l8_busy, l8_abort_empty, l8_fault, l8_fault_wr, l8_wg_done_valid;
	wire [1:0] l8_ret_stc [0:NSTC];
	wire [1:0] l8_wg_done_stc [0:NSTC];
	wire [WARP_W-1:0] l8_ret_slot [0:NSTC];
	wire [7:0] l8_fault_kind [0:NSTC];
	wire [63:0] l8_fault_addr [0:NSTC];
	wire [3:0] l8_fault_stage [0:NSTC];

	/* Distributor at index 0 */
	atg_stg_dist #(
		.NSTC(NSTC), .NWARPS(NWARPS), .WARP_W(WARP_W),
		.FRAG_RESERVE(FRAG_RESERVE), .NPHYS(NPHYS), .BEAT_W(BEAT_W)
	) u_dist (
		.clk(clk), .rst_n(rst_n),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_slot(vl_slot), .vl_ptbase(vl_ptbase), .vl_avail(vl_avail),
		.vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane), .vl_lmask(vl_lmask), .vl_data(vl_data),
		.vl_go(vl_go), .vl_mask(vl_mask), .vl_go_ptbase(vl_go_ptbase),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(fl_slot), .fl_avail(fl_avail),
		.fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane), .fl_lmask(fl_lmask), .fl_data(fl_data),
		.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_wmask(fl_pw_wmask), .fl_pw_data(fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.sess_abort(sess_abort), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.cs_kick(cs_kick), .cs_mesh(cs_mesh), .lc_kick(lc_kick),
		.chunk_gx(chunk_gx), .chunk_gy(chunk_gy), .chunk_gz(chunk_gz), .chunk_cnt(chunk_cnt),
		.dist_cs_act(dist_cs_act),
		.l7_wg_valid(l7_wg_valid[0]), .l7_wg_stc(l7_wg_stc[0]),
		.l7_wg_mesh(l7_wg_mesh[0]), .l7_wg_id(l7_wg_id[0]), .l7_wg_slot_mask(l7_wg_slot_mask[0]),
		.l1_valid(l1_valid[0]), .l1_stc(l1_stc[0]), .l1_slot(l1_slot[0]),
		.l1_we(l1_we[0]), .l1_reg(l1_reg[0]), .l1_lane(l1_lane[0]), .l1_lmask(l1_lmask[0]), .l1_data(l1_data[0]),
		.l1_go(l1_go[0]), .l1_mask(l1_mask[0]), .l1_ptbase(l1_ptbase[0]),
		.l2_valid(l2_valid[0]), .l2_stc(l2_stc[0]), .l2_slot(l2_slot[0]),
		.l2_we(l2_we[0]), .l2_reg(l2_reg[0]), .l2_lane(l2_lane[0]), .l2_lmask(l2_lmask[0]), .l2_data(l2_data[0]),
		.l2_pw_we(l2_pw_we[0]), .l2_pw_addr(l2_pw_addr[0]), .l2_pw_wmask(l2_pw_wmask[0]), .l2_pw_data(l2_pw_data[0]),
		.l2_go(l2_go[0]), .l2_mask(l2_mask[0]), .l2_info(l2_info[0]),
		.l8_ret_valid(l8_ret_valid[0]), .l8_ret_stc(l8_ret_stc[0]),
		.l8_ret_slot(l8_ret_slot[0]),
		.l8_wg_done_valid(l8_wg_done_valid[0]), .l8_wg_done_stc(l8_wg_done_stc[0]),
		.l8_busy(l8_busy[0]),
		.stg_busy(stg_busy)
	);

	/* Lane 7 & boundary tie-offs at index 0 and NSTC */
	assign l7_st_we[0]           = st_we;
	assign l7_st_idx[0]          = st_idx;
	assign l7_st_wdata[0]        = st_wdata;
	assign l7_sess_abort[0]      = sess_abort;
	assign l7_cs_kick[0]         = cs_kick;
	assign l7_cs_mesh[0]         = cs_mesh;
	assign l7_lc_kick[0]         = lc_kick;
	assign l7_inv[0]             = inv;
	assign l7_scrub[0]           = scrub;
	assign l7_inval_l2[0]        = inval_l2;
	assign l7_desc_bind_valid[0] = desc_bind_valid;
	assign l7_desc_bind_cs[0]    = desc_bind_cs;
	assign l7_desc_bind_kind[0]  = desc_bind_kind;
	assign l7_desc_bind_set[0]   = desc_bind_set;
	assign l7_desc_bind_va[0]    = desc_bind_va;
	assign l7_desc_bind_size[0]  = desc_bind_size;
	assign l7_desc_inval[0]      = desc_inval;

	assign l5_valid[0] = 1'b0;
	assign l5_write[0] = 1'b0;
	assign l5_insn[0]  = 1'b0;
	assign l5_atom[0]  = 1'b0;
	assign l5_line[0]  = {LA_W{1'b0}};
	assign l5_be[0]    = {LINE_BYTES{1'b0}};
	assign l5_wdata[0] = {LINE_BITS{1'b0}};
	assign l5_tag[0]   = {TAG_W{1'b0}};

	assign pt_exp_valid = l3_valid[0];
	assign l3_ready[0]  = pt_exp_ready;
	assign pt_exp_end   = l3_end[0];
	assign pt_exp_blk   = l3_blk[0];
	assign pt_exp_grp   = l3_grp[0];
	assign pt_exp_word  = l3_word[0];
	assign pt_exp_mask  = l3_mask[0];
	assign pt_exp_data  = l3_data[0];

	assign ex_valid    = l4_valid[0];
	assign l4_ready[0] = ex_ready;
	assign ex_seq      = l4_seq[0];
	assign ex_xy       = l4_xy[0];
	assign ex_mask     = l4_mask[0];
	assign ex_color    = l4_color[0];
	assign ex_color1   = l4_color1[0];
	assign ex_has_src1 = l4_has_src1[0];
	assign ex_depth    = l4_depth[0];
	assign ex_last     = l4_last[0];
	assign ex_aux      = l4_aux[0];

	assign stg_abort_empty = l8_abort_empty[0];
	assign stg_fault       = l8_fault[0];
	assign stg_fault_kind  = l8_fault_kind[0];
	assign stg_fault_addr  = l8_fault_addr[0];
	assign stg_fault_stage = l8_fault_stage[0];
	assign stg_fault_wr    = l8_fault_wr[0];

	/* Far-end tie-offs for Lanes 3, 4, 8 at NSTC */
	assign l3_valid[NSTC] = 1'b0;
	assign l3_end[NSTC]   = 1'b0;
	assign l3_blk[NSTC]   = 3'd0;
	assign l3_grp[NSTC]   = {GRP_W{1'b0}};
	assign l3_word[NSTC]  = 7'd0;
	assign l3_mask[NSTC]  = {NPHYS{1'b0}};
	assign l3_data[NSTC]  = {PT_DATA_W{1'b0}};

	assign l4_valid[NSTC]    = 1'b0;
	assign l4_seq[NSTC]      = 16'd0;
	assign l4_xy[NSTC]       = 32'd0;
	assign l4_mask[NSTC]     = 4'd0;
	assign l4_color[NSTC]    = 512'd0;
	assign l4_color1[NSTC]   = 512'd0;
	assign l4_has_src1[NSTC] = 1'b0;
	assign l4_depth[NSTC]    = 128'd0;
	assign l4_last[NSTC]     = 1'b0;
	assign l4_aux[NSTC]      = 167'd0;

	assign l8_ret_valid[NSTC]     = 1'b0;
	assign l8_ret_stc[NSTC]       = 2'd0;
	assign l8_ret_slot[NSTC]      = {WARP_W{1'b0}};
	assign l8_wg_done_valid[NSTC] = 1'b0;
	assign l8_wg_done_stc[NSTC]   = 2'd0;
	assign l8_fault[NSTC]       = 1'b0;
	assign l8_fault_kind[NSTC]  = 8'd0;
	assign l8_fault_addr[NSTC]  = 64'd0;
	assign l8_fault_stage[NSTC] = 4'd0;
	assign l8_fault_wr[NSTC]    = 1'b0;

	/* NSTC x (STG Fabric Node + STC) */
	genvar gi;
	generate
	for (gi = 0; gi < NSTC; gi = gi + 1) begin : g_stc
		wire        s_st_we, s_sess_abort, s_cs_kick, s_cs_mesh, s_lc_kick, s_scrub;
		wire        s_desc_bind_valid, s_desc_bind_cs, s_desc_bind_kind, s_desc_inval;
		wire [9:0]  s_st_idx;
		wire [31:0] s_st_wdata;
		wire [3:0]  s_inv;
		wire [2:0]  s_desc_bind_set;
		wire [63:0] s_desc_bind_va;
		wire [15:0] s_desc_bind_size;

		wire        s_vl_req, s_vl_we, s_vl_go;
		wire [5:0]  s_vl_reg;
		wire [4:0]  s_vl_lane;
		wire [NPHYS-1:0] s_vl_lmask;
		wire [BEAT_W-1:0] s_vl_data;
		wire [31:0] s_vl_mask;
		wire [7:0]  s_vl_go_ptbase;

		wire        s_fl_req, s_fl_we, s_fl_pw_we, s_fl_go;
		wire [5:0]  s_fl_reg;
		wire [4:0]  s_fl_lane;
		wire [NPHYS-1:0] s_fl_lmask;
		wire [BEAT_W-1:0] s_fl_data;
		wire [11:0] s_fl_pw_addr;
		wire [3:0]  s_fl_pw_wmask;
		wire [127:0] s_fl_pw_data;
		wire [31:0] s_fl_mask;
		wire [95:0] s_fl_info;

		wire        s_pt_exp_valid, s_pt_exp_ready, s_pt_exp_end;
		wire [2:0]  s_pt_exp_blk;
		wire [GRP_W-1:0] s_pt_exp_grp;
		wire [6:0]  s_pt_exp_word;
		wire [NPHYS-1:0] s_pt_exp_mask;
		wire [PT_DATA_W-1:0] s_pt_exp_data;

		wire        s_ex_valid, s_ex_ready, s_ex_has_src1, s_ex_last;
		wire [15:0] s_ex_seq;
		wire [31:0] s_ex_xy;
		wire [3:0]  s_ex_mask;
		wire [511:0] s_ex_color, s_ex_color1;
		wire [127:0] s_ex_depth;
		wire [166:0] s_ex_aux;

		wire        s_d_req_valid, s_d_req_ready, s_d_req_write;
		wire [LA_W-1:0] s_d_req_line;
		wire [LINE_BYTES-1:0] s_d_req_be;
		wire [LINE_BITS-1:0] s_d_req_wdata, s_d_rsp_rdata;
		wire [7:0]  s_d_req_tag, s_d_rsp_tag;
		wire        s_d_rsp_valid, s_d_rsp_write, s_d_rsp_error, s_d_req_atom;

		wire        s_i_req_valid, s_i_req_ready, s_i_req_write;
		wire [LA_W-1:0] s_i_req_line;
		wire [LINE_BYTES-1:0] s_i_req_be;
		wire [LINE_BITS-1:0] s_i_req_wdata, s_i_rsp_rdata;
		wire [7:0]  s_i_req_tag, s_i_rsp_tag;
		wire        s_i_rsp_valid, s_i_rsp_write, s_i_rsp_error;

		wire        s_t_req_valid, s_t_req_ready, s_t_req_write;
		wire [LA_W-1:0] s_t_req_line;
		wire [LINE_BYTES-1:0] s_t_req_be;
		wire [LINE_BITS-1:0] s_t_req_wdata, s_t_rsp_rdata;
		wire [7:0]  s_t_req_tag, s_t_rsp_tag;
		wire        s_t_rsp_valid, s_t_rsp_write, s_t_rsp_error;

		wire        s_su_busy, s_tu_busy, s_su_scrub_busy;
		wire        s_su_fault, s_su_fault_wr, s_tu_dt_fault;
		wire [7:0]  s_su_fault_kind;
		wire [63:0] s_su_fault_addr, s_tu_dt_fault_addr;
		wire [3:0]  s_su_fault_stage;
		wire        s_ret_valid, s_wg_valid, s_wg_mesh, s_wg_done;
		wire [47:0] s_wg_id;
		wire [NWARPS-1:0] s_wg_slot_mask;
		wire [WARP_W-1:0] s_ret_slot;

		atg_stg_node #(
			.STC_ID(gi[1:0]), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W),
			.NPHYS(NPHYS), .BEAT_W(BEAT_W), .ADDR_W(ADDR_W),
			.LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .TAG_W(TAG_W)
		) u_node (
			.clk(clk), .rst_n(rst_n),
			.up_l1_valid(l1_valid[gi]), .up_l1_stc(l1_stc[gi]), .up_l1_slot(l1_slot[gi]),
			.up_l1_we(l1_we[gi]), .up_l1_reg(l1_reg[gi]), .up_l1_lane(l1_lane[gi]), .up_l1_lmask(l1_lmask[gi]), .up_l1_data(l1_data[gi]),
			.up_l1_go(l1_go[gi]), .up_l1_mask(l1_mask[gi]), .up_l1_ptbase(l1_ptbase[gi]),
			.dn_l1_valid(l1_valid[gi+1]), .dn_l1_stc(l1_stc[gi+1]), .dn_l1_slot(l1_slot[gi+1]),
			.dn_l1_we(l1_we[gi+1]), .dn_l1_reg(l1_reg[gi+1]), .dn_l1_lane(l1_lane[gi+1]), .dn_l1_lmask(l1_lmask[gi+1]), .dn_l1_data(l1_data[gi+1]),
			.dn_l1_go(l1_go[gi+1]), .dn_l1_mask(l1_mask[gi+1]), .dn_l1_ptbase(l1_ptbase[gi+1]),
			.up_l2_valid(l2_valid[gi]), .up_l2_stc(l2_stc[gi]), .up_l2_slot(l2_slot[gi]),
			.up_l2_we(l2_we[gi]), .up_l2_reg(l2_reg[gi]), .up_l2_lane(l2_lane[gi]), .up_l2_lmask(l2_lmask[gi]), .up_l2_data(l2_data[gi]),
			.up_l2_pw_we(l2_pw_we[gi]), .up_l2_pw_addr(l2_pw_addr[gi]), .up_l2_pw_wmask(l2_pw_wmask[gi]), .up_l2_pw_data(l2_pw_data[gi]),
			.up_l2_go(l2_go[gi]), .up_l2_mask(l2_mask[gi]), .up_l2_info(l2_info[gi]),
			.dn_l2_valid(l2_valid[gi+1]), .dn_l2_stc(l2_stc[gi+1]), .dn_l2_slot(l2_slot[gi+1]),
			.dn_l2_we(l2_we[gi+1]), .dn_l2_reg(l2_reg[gi+1]), .dn_l2_lane(l2_lane[gi+1]), .dn_l2_lmask(l2_lmask[gi+1]), .dn_l2_data(l2_data[gi+1]),
			.dn_l2_pw_we(l2_pw_we[gi+1]), .dn_l2_pw_addr(l2_pw_addr[gi+1]), .dn_l2_pw_wmask(l2_pw_wmask[gi+1]), .dn_l2_pw_data(l2_pw_data[gi+1]),
			.dn_l2_go(l2_go[gi+1]), .dn_l2_mask(l2_mask[gi+1]), .dn_l2_info(l2_info[gi+1]),
			.dn_l3_valid(l3_valid[gi+1]), .dn_l3_ready(l3_ready[gi+1]), .dn_l3_end(l3_end[gi+1]),
			.dn_l3_blk(l3_blk[gi+1]), .dn_l3_grp(l3_grp[gi+1]), .dn_l3_word(l3_word[gi+1]),
			.dn_l3_mask(l3_mask[gi+1]), .dn_l3_data(l3_data[gi+1]),
			.up_l3_valid(l3_valid[gi]), .up_l3_ready(l3_ready[gi]), .up_l3_end(l3_end[gi]),
			.up_l3_blk(l3_blk[gi]), .up_l3_grp(l3_grp[gi]), .up_l3_word(l3_word[gi]),
			.up_l3_mask(l3_mask[gi]), .up_l3_data(l3_data[gi]),
			.dn_l4_valid(l4_valid[gi+1]), .dn_l4_ready(l4_ready[gi+1]), .dn_l4_seq(l4_seq[gi+1]),
			.dn_l4_xy(l4_xy[gi+1]), .dn_l4_mask(l4_mask[gi+1]), .dn_l4_color(l4_color[gi+1]),
			.dn_l4_color1(l4_color1[gi+1]), .dn_l4_has_src1(l4_has_src1[gi+1]), .dn_l4_depth(l4_depth[gi+1]),
			.dn_l4_last(l4_last[gi+1]), .dn_l4_aux(l4_aux[gi+1]),
			.up_l4_valid(l4_valid[gi]), .up_l4_ready(l4_ready[gi]), .up_l4_seq(l4_seq[gi]),
			.up_l4_xy(l4_xy[gi]), .up_l4_mask(l4_mask[gi]), .up_l4_color(l4_color[gi]),
			.up_l4_color1(l4_color1[gi]), .up_l4_has_src1(l4_has_src1[gi]), .up_l4_depth(l4_depth[gi]),
			.up_l4_last(l4_last[gi]), .up_l4_aux(l4_aux[gi]), .ex_next(ex_next),
			.up_l5_valid(l5_valid[gi]), .up_l5_ready(l5_ready[gi]), .up_l5_write(l5_write[gi]),
			.up_l5_insn(l5_insn[gi]), .up_l5_atom(l5_atom[gi]), .up_l5_line(l5_line[gi]), .up_l5_be(l5_be[gi]),
			.up_l5_wdata(l5_wdata[gi]), .up_l5_tag(l5_tag[gi]),
			.dn_l5_valid(l5_valid[gi+1]), .dn_l5_ready(l5_ready[gi+1]), .dn_l5_write(l5_write[gi+1]),
			.dn_l5_insn(l5_insn[gi+1]), .dn_l5_atom(l5_atom[gi+1]), .dn_l5_line(l5_line[gi+1]), .dn_l5_be(l5_be[gi+1]),
			.dn_l5_wdata(l5_wdata[gi+1]), .dn_l5_tag(l5_tag[gi+1]),
			.dn_l6_valid(l6_valid[gi+1]), .dn_l6_write(l6_write[gi+1]), .dn_l6_tag(l6_tag[gi+1]),
			.dn_l6_rdata(l6_rdata[gi+1]), .dn_l6_error(l6_error[gi+1]),
			.up_l6_valid(l6_valid[gi]), .up_l6_write(l6_write[gi]), .up_l6_tag(l6_tag[gi]),
			.up_l6_rdata(l6_rdata[gi]), .up_l6_error(l6_error[gi]),
			.up_l7_st_we(l7_st_we[gi]), .up_l7_st_idx(l7_st_idx[gi]), .up_l7_st_wdata(l7_st_wdata[gi]),
			.up_l7_sess_abort(l7_sess_abort[gi]), .up_l7_cs_kick(l7_cs_kick[gi]), .up_l7_cs_mesh(l7_cs_mesh[gi]),
			.up_l7_lc_kick(l7_lc_kick[gi]), .up_l7_inv(l7_inv[gi]), .up_l7_scrub(l7_scrub[gi]), .up_l7_inval_l2(l7_inval_l2[gi]),
			.up_l7_desc_bind_valid(l7_desc_bind_valid[gi]), .up_l7_desc_bind_cs(l7_desc_bind_cs[gi]),
			.up_l7_desc_bind_kind(l7_desc_bind_kind[gi]), .up_l7_desc_bind_set(l7_desc_bind_set[gi]),
			.up_l7_desc_bind_va(l7_desc_bind_va[gi]), .up_l7_desc_bind_size(l7_desc_bind_size[gi]), .up_l7_desc_inval(l7_desc_inval[gi]),
			.up_l7_wg_valid(l7_wg_valid[gi]), .up_l7_wg_stc(l7_wg_stc[gi]), .up_l7_wg_mesh(l7_wg_mesh[gi]), .up_l7_wg_id(l7_wg_id[gi]), .up_l7_wg_slot_mask(l7_wg_slot_mask[gi]),
			.dn_l7_st_we(l7_st_we[gi+1]), .dn_l7_st_idx(l7_st_idx[gi+1]), .dn_l7_st_wdata(l7_st_wdata[gi+1]),
			.dn_l7_sess_abort(l7_sess_abort[gi+1]), .dn_l7_cs_kick(l7_cs_kick[gi+1]), .dn_l7_cs_mesh(l7_cs_mesh[gi+1]),
			.dn_l7_lc_kick(l7_lc_kick[gi+1]), .dn_l7_inv(l7_inv[gi+1]), .dn_l7_scrub(l7_scrub[gi+1]), .dn_l7_inval_l2(l7_inval_l2[gi+1]),
			.dn_l7_desc_bind_valid(l7_desc_bind_valid[gi+1]), .dn_l7_desc_bind_cs(l7_desc_bind_cs[gi+1]),
			.dn_l7_desc_bind_kind(l7_desc_bind_kind[gi+1]), .dn_l7_desc_bind_set(l7_desc_bind_set[gi+1]),
			.dn_l7_desc_bind_va(l7_desc_bind_va[gi+1]), .dn_l7_desc_bind_size(l7_desc_bind_size[gi+1]), .dn_l7_desc_inval(l7_desc_inval[gi+1]),
			.dn_l7_wg_valid(l7_wg_valid[gi+1]), .dn_l7_wg_stc(l7_wg_stc[gi+1]), .dn_l7_wg_mesh(l7_wg_mesh[gi+1]), .dn_l7_wg_id(l7_wg_id[gi+1]), .dn_l7_wg_slot_mask(l7_wg_slot_mask[gi+1]),
			.dn_l8_ret_valid(l8_ret_valid[gi+1]), .dn_l8_ret_stc(l8_ret_stc[gi+1]), .dn_l8_ret_slot(l8_ret_slot[gi+1]),
			.dn_l8_busy(l8_busy[gi+1]), .dn_l8_abort_empty(l8_abort_empty[gi+1]),
			.dn_l8_fault(l8_fault[gi+1]), .dn_l8_fault_kind(l8_fault_kind[gi+1]),
			.dn_l8_fault_addr(l8_fault_addr[gi+1]), .dn_l8_fault_stage(l8_fault_stage[gi+1]), .dn_l8_fault_wr(l8_fault_wr[gi+1]),
			.dn_l8_wg_done_valid(l8_wg_done_valid[gi+1]), .dn_l8_wg_done_stc(l8_wg_done_stc[gi+1]),
			.up_l8_ret_valid(l8_ret_valid[gi]), .up_l8_ret_stc(l8_ret_stc[gi]), .up_l8_ret_slot(l8_ret_slot[gi]),
			.up_l8_busy(l8_busy[gi]), .up_l8_abort_empty(l8_abort_empty[gi]),
			.up_l8_fault(l8_fault[gi]), .up_l8_fault_kind(l8_fault_kind[gi]),
			.up_l8_fault_addr(l8_fault_addr[gi]), .up_l8_fault_stage(l8_fault_stage[gi]), .up_l8_fault_wr(l8_fault_wr[gi]),
			.up_l8_wg_done_valid(l8_wg_done_valid[gi]), .up_l8_wg_done_stc(l8_wg_done_stc[gi]),
			.stc_st_we(s_st_we), .stc_st_idx(s_st_idx), .stc_st_wdata(s_st_wdata),
			.stc_sess_abort(s_sess_abort), .stc_cs_kick(s_cs_kick), .stc_cs_mesh(s_cs_mesh),
			.stc_lc_kick(s_lc_kick), .stc_inv(s_inv), .stc_scrub(s_scrub),
			.stc_desc_bind_valid(s_desc_bind_valid), .stc_desc_bind_cs(s_desc_bind_cs),
			.stc_desc_bind_kind(s_desc_bind_kind), .stc_desc_bind_set(s_desc_bind_set),
			.stc_desc_bind_va(s_desc_bind_va), .stc_desc_bind_size(s_desc_bind_size), .stc_desc_inval(s_desc_inval),
			.stc_wg_valid(s_wg_valid), .stc_wg_mesh(s_wg_mesh), .stc_wg_id(s_wg_id), .stc_wg_slot_mask(s_wg_slot_mask), .stc_wg_done(s_wg_done),
			.stc_vl_req(s_vl_req), .stc_vl_we(s_vl_we), .stc_vl_reg(s_vl_reg),
			.stc_vl_lane(s_vl_lane), .stc_vl_lmask(s_vl_lmask), .stc_vl_data(s_vl_data), .stc_vl_go(s_vl_go),
			.stc_vl_mask(s_vl_mask), .stc_vl_go_ptbase(s_vl_go_ptbase),
			.stc_fl_req(s_fl_req), .stc_fl_we(s_fl_we), .stc_fl_reg(s_fl_reg),
			.stc_fl_lane(s_fl_lane), .stc_fl_lmask(s_fl_lmask), .stc_fl_data(s_fl_data),
			.stc_fl_pw_we(s_fl_pw_we), .stc_fl_pw_addr(s_fl_pw_addr), .stc_fl_pw_wmask(s_fl_pw_wmask), .stc_fl_pw_data(s_fl_pw_data),
			.stc_fl_go(s_fl_go), .stc_fl_mask(s_fl_mask), .stc_fl_info(s_fl_info),
			.stc_pt_exp_valid(s_pt_exp_valid), .stc_pt_exp_ready(s_pt_exp_ready), .stc_pt_exp_end(s_pt_exp_end),
			.stc_pt_exp_blk(s_pt_exp_blk), .stc_pt_exp_grp(s_pt_exp_grp), .stc_pt_exp_word(s_pt_exp_word),
			.stc_pt_exp_mask(s_pt_exp_mask), .stc_pt_exp_data(s_pt_exp_data),
			.stc_ex_valid(s_ex_valid), .stc_ex_ready(s_ex_ready), .stc_ex_seq(s_ex_seq),
			.stc_ex_xy(s_ex_xy), .stc_ex_mask(s_ex_mask), .stc_ex_color(s_ex_color),
			.stc_ex_color1(s_ex_color1), .stc_ex_has_src1(s_ex_has_src1), .stc_ex_depth(s_ex_depth),
			.stc_ex_last(s_ex_last), .stc_ex_aux(s_ex_aux),
			.stc_d_req_valid(s_d_req_valid), .stc_d_req_ready(s_d_req_ready), .stc_d_req_write(s_d_req_write), .stc_d_req_atom(s_d_req_atom),
			.stc_d_req_line(s_d_req_line), .stc_d_req_be(s_d_req_be), .stc_d_req_wdata(s_d_req_wdata), .stc_d_req_tag(s_d_req_tag),
			.stc_d_rsp_valid(s_d_rsp_valid), .stc_d_rsp_write(s_d_rsp_write), .stc_d_rsp_tag(s_d_rsp_tag),
			.stc_d_rsp_rdata(s_d_rsp_rdata), .stc_d_rsp_error(s_d_rsp_error),
			.stc_i_req_valid(s_i_req_valid), .stc_i_req_ready(s_i_req_ready), .stc_i_req_write(s_i_req_write),
			.stc_i_req_line(s_i_req_line), .stc_i_req_be(s_i_req_be), .stc_i_req_wdata(s_i_req_wdata), .stc_i_req_tag(s_i_req_tag),
			.stc_i_rsp_valid(s_i_rsp_valid), .stc_i_rsp_write(s_i_rsp_write), .stc_i_rsp_tag(s_i_rsp_tag),
			.stc_i_rsp_rdata(s_i_rsp_rdata), .stc_i_rsp_error(s_i_rsp_error),
			.stc_t_req_valid(s_t_req_valid), .stc_t_req_ready(s_t_req_ready), .stc_t_req_write(s_t_req_write),
			.stc_t_req_line(s_t_req_line), .stc_t_req_be(s_t_req_be), .stc_t_req_wdata(s_t_req_wdata), .stc_t_req_tag(s_t_req_tag),
			.stc_t_rsp_valid(s_t_rsp_valid), .stc_t_rsp_write(s_t_rsp_write), .stc_t_rsp_tag(s_t_rsp_tag),
			.stc_t_rsp_rdata(s_t_rsp_rdata), .stc_t_rsp_error(s_t_rsp_error),
			.stc_busy(s_su_busy || s_tu_busy || s_su_scrub_busy),
			.stc_ret_valid(s_ret_valid), .stc_ret_slot(s_ret_slot),
			.stc_fault(s_su_fault || s_tu_dt_fault),
			.stc_fault_kind(s_tu_dt_fault ? 8'd1 : s_su_fault_kind),
			.stc_fault_addr(s_tu_dt_fault ? s_tu_dt_fault_addr : s_su_fault_addr),
			.stc_fault_stage(s_su_fault_stage), .stc_fault_wr(s_su_fault_wr)
		);

		atg_stc #(
			.NPHYS(NPHYS), .BEAT_W(BEAT_W), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W),
			.NREGS(NREGS), .SB_ENTRIES(SB_ENTRIES), .SBE_W(SBE_W), .UOP_W(UOP_W),
			.SHORT_LAT(SHORT_LAT), .NSU(NSTC), .SU_INDEX(gi),
			.FRAG_RESERVE((gi == 0) ? FRAG_RESERVE : 0),
			.PACKED(PACKED), .PK_SHARED(PK_SHARED), .SUBGROUP(SUBGROUP),
			.HAS_MESH(HAS_MESH), .MS4(MS4), .LDS_BYTES(LDS_BYTES),
			.PT_ENTRIES(PT_ENTRIES), .VARY_WORDS(VARY_WORDS),
			.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.MRT_COUNT(MRT_COUNT), .DUAL_SOURCE(DUAL_SOURCE),
			.SHARED_PT(1), .HAS_GFX(HAS_GFX), .HAS_TU(HAS_TU),
			.SKIP_EMPTY(SKIP_EMPTY), .GHCI_MINOR(GHCI_MINOR),
			.ENABLE_DISPATCH_BASE(ENABLE_DISPATCH_BASE), .ENABLE_MULTIVIEW(ENABLE_MULTIVIEW),
			.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
			.ENABLE_ZERO_INIT_WG_MEM(ENABLE_ZERO_INIT_WG_MEM),
			.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT), .ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
			.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8), .ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
			.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
			.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL),
			.TU_BILINEAR(TU_BILINEAR), .HAS_FFILT(HAS_FFILT),
			.TU_ENABLE_ETC2(TU_ENABLE_ETC2), .TU_ENABLE_ARRAY(TU_ENABLE_ARRAY),
			.TU_ENABLE_3D_CUBE(TU_ENABLE_3D_CUBE), .TU_ENABLE_MIPMAP(TU_ENABLE_MIPMAP),
			.TU_ENABLE_TRILINEAR(TU_ENABLE_TRILINEAR), .TU_ENABLE_BC(TU_ENABLE_BC),
			.TU_ENABLE_BC6H(TU_ENABLE_BC6H), .TU_ENABLE_BC7(TU_ENABLE_BC7),
			.TU_ENABLE_ANISO(TU_ENABLE_ANISO), .TU_ENABLE_SEAMLESS_CUBE(TU_ENABLE_SEAMLESS_CUBE),
			.TU_ENABLE_MSAA(TU_ENABLE_MSAA), .TU_NEAREST_ONLY(TU_NEAREST_ONLY),
			.TU_ONE_TAP(TU_ONE_TAP), .ENABLE_TEXEL_BUFFER(ENABLE_TEXEL_BUFFER),
			.TU_ENABLE_ASTC(TU_ENABLE_ASTC), .TU_ENABLE_ASTC_HDR(TU_ENABLE_ASTC_HDR),
			.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX),
			.ENABLE_MIRROR_CLAMP_TO_EDGE(ENABLE_MIRROR_CLAMP_TO_EDGE),
			.TU_ENABLE_SAMPLER_YCBCR(TU_ENABLE_SAMPLER_YCBCR),
			.TU_ENABLE_DEPTH32F_S8(TU_ENABLE_DEPTH32F_S8), .TU_ENABLE_STENCIL8(TU_ENABLE_STENCIL8),
			.STC_TU_PIPE(STC_TU_PIPE)
		) u_stc (
			.clk(clk), .rst_n(rst_n), .sess_abort(s_sess_abort),
			.st_we(s_st_we), .st_idx(s_st_idx), .st_wdata(s_st_wdata),
			.cs_kick(s_cs_kick), .cs_mesh(s_cs_mesh), .lc_kick(s_lc_kick),
			.inv(s_inv), .scrub(s_scrub),
			.desc_bind_valid(s_desc_bind_valid), .desc_bind_cs(s_desc_bind_cs),
			.desc_bind_kind(s_desc_bind_kind), .desc_bind_set(s_desc_bind_set),
			.desc_bind_va(s_desc_bind_va), .desc_bind_size(s_desc_bind_size), .desc_inval(s_desc_inval),
			.su_kick_ack(), .tu_st_ack(), .desc_bind_ack(),
			.vl_req(s_vl_req), .vl_gnt(), .vl_slot(), .vl_ptbase(), .vl_avail(),
			.vl_we(s_vl_we), .vl_reg(s_vl_reg), .vl_lane(s_vl_lane), .vl_lmask(s_vl_lmask), .vl_data(s_vl_data),
			.vl_go(s_vl_go), .vl_mask(s_vl_mask), .vl_go_ptbase(s_vl_go_ptbase),
			.fl_req(s_fl_req), .fl_gnt(), .fl_slot(), .fl_avail(),
			.fl_we(s_fl_we), .fl_reg(s_fl_reg), .fl_lane(s_fl_lane), .fl_lmask(s_fl_lmask), .fl_data(s_fl_data),
			.fl_pw_we(s_fl_pw_we), .fl_pw_addr(s_fl_pw_addr), .fl_pw_wmask(s_fl_pw_wmask), .fl_pw_data(s_fl_pw_data),
			.fl_go(s_fl_go), .fl_mask(s_fl_mask), .fl_info(s_fl_info),
			.pt_rd(1'b0), .pt_idx(8'd0), .pt_word(7'd0), .pt_rdata(),
			.pt_free(1'b0), .pt_free_idx(8'd0), .pt_done(),
			.pt_exp_valid(s_pt_exp_valid), .pt_exp_ready(s_pt_exp_ready), .pt_exp_end(s_pt_exp_end),
			.pt_exp_blk(s_pt_exp_blk), .pt_exp_grp(s_pt_exp_grp), .pt_exp_word(s_pt_exp_word),
			.pt_exp_mask(s_pt_exp_mask), .pt_exp_data(s_pt_exp_data),
			.ex_valid(s_ex_valid), .ex_ready(s_ex_ready), .ex_seq(s_ex_seq),
			.ex_xy(s_ex_xy), .ex_mask(s_ex_mask), .ex_color(s_ex_color),
			.ex_color1(s_ex_color1), .ex_has_src1(s_ex_has_src1), .ex_depth(s_ex_depth),
			.ex_last(s_ex_last), .ex_next(ex_next), .ex_aux(s_ex_aux),
			.mesh_valid(), .mesh_ready(1'b1), .mesh_tri(), .mesh_last(), .mesh_id(),
			.d_req_valid(s_d_req_valid), .d_req_ready(s_d_req_ready), .d_req_write(s_d_req_write),
			.d_req_line(s_d_req_line), .d_req_be(s_d_req_be), .d_req_wdata(s_d_req_wdata), .d_req_tag(s_d_req_tag), .d_req_atom(s_d_req_atom),
			.d_rsp_valid(s_d_rsp_valid), .d_rsp_write(s_d_rsp_write), .d_rsp_tag(s_d_rsp_tag),
			.d_rsp_rdata(s_d_rsp_rdata), .d_rsp_error(s_d_rsp_error), .d_rsp_nocache(1'b0),
			.i_req_valid(s_i_req_valid), .i_req_ready(s_i_req_ready), .i_req_write(s_i_req_write),
			.i_req_line(s_i_req_line), .i_req_be(s_i_req_be), .i_req_wdata(s_i_req_wdata), .i_req_tag(s_i_req_tag),
			.i_rsp_valid(s_i_rsp_valid), .i_rsp_write(s_i_rsp_write), .i_rsp_tag(s_i_rsp_tag),
			.i_rsp_rdata(s_i_rsp_rdata), .i_rsp_error(s_i_rsp_error),
			.t_req_valid(s_t_req_valid), .t_req_ready(s_t_req_ready), .t_req_write(s_t_req_write),
			.t_req_line(s_t_req_line), .t_req_be(s_t_req_be), .t_req_wdata(s_t_req_wdata), .t_req_tag(s_t_req_tag),
			.t_rsp_valid(s_t_rsp_valid), .t_rsp_write(s_t_rsp_write), .t_rsp_tag(s_t_rsp_tag),
			.t_rsp_rdata(s_t_rsp_rdata), .t_rsp_error(s_t_rsp_error),
			.su_busy(s_su_busy), .su_fsm(), .su_scrub_busy(s_su_scrub_busy),
			.su_fault(s_su_fault), .su_fault_kind(s_su_fault_kind), .su_fault_addr(s_su_fault_addr),
			.su_fault_stage(s_su_fault_stage), .su_fault_wr(s_su_fault_wr),
			.tu_busy(s_tu_busy), .tu_dt_fault(s_tu_dt_fault), .tu_dt_fault_addr(s_tu_dt_fault_addr)
`ifdef CFG_HAS_STG
			, .warp_ret_valid(s_ret_valid), .warp_ret_slot(s_ret_slot)
			, .wg_valid(s_wg_valid), .wg_mesh(s_wg_mesh), .wg_id(s_wg_id), .wg_slot_mask(s_wg_slot_mask), .wg_done(s_wg_done)
`endif
		);
`ifndef CFG_HAS_STG
		assign s_ret_valid = 1'b0;
		assign s_ret_slot  = {WARP_W{1'b0}};
`endif
	end
	endgenerate

	/* L2 Node + Shared L2 at index NSTC */
	wire        l2_s_req_valid, l2_s_req_ready, l2_s_req_write, l2_s_req_insn, l2_s_req_atom;
	wire [LA_W-1:0] l2_s_req_line;
	wire [LINE_BYTES-1:0] l2_s_req_be;
	wire [LINE_BITS-1:0] l2_s_req_wdata;
	wire [TAG_W-1:0] l2_s_req_tag;
	wire        l2_s_rsp_valid, l2_s_rsp_write, l2_s_rsp_error;
	wire [TAG_W-1:0] l2_s_rsp_tag;
	wire [LINE_BITS-1:0] l2_s_rsp_rdata;
	wire        l2_inval_all, l2_idle;

	atg_stg_l2_node #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .TAG_W(TAG_W)
	) u_l2_node (
		.clk(clk), .rst_n(rst_n),
		.l5_valid(l5_valid[NSTC]), .l5_ready(l5_ready[NSTC]), .l5_write(l5_write[NSTC]),
		.l5_insn(l5_insn[NSTC]), .l5_atom(l5_atom[NSTC]), .l5_line(l5_line[NSTC]), .l5_be(l5_be[NSTC]),
		.l5_wdata(l5_wdata[NSTC]), .l5_tag(l5_tag[NSTC]),
		.l6_valid(l6_valid[NSTC]), .l6_write(l6_write[NSTC]), .l6_tag(l6_tag[NSTC]),
		.l6_rdata(l6_rdata[NSTC]), .l6_error(l6_error[NSTC]),
		.l7_sess_abort(l7_sess_abort[NSTC]), .l7_inv(l7_inv[NSTC]),
		.l7_scrub(l7_scrub[NSTC]), .l7_inval_l2(l7_inval_l2[NSTC]),
		.l8_busy(l8_busy[NSTC]), .l8_abort_empty(l8_abort_empty[NSTC]),
		.l2_s_req_valid(l2_s_req_valid), .l2_s_req_ready(l2_s_req_ready),
		.l2_s_req_write(l2_s_req_write), .l2_s_req_insn(l2_s_req_insn), .l2_s_req_atom(l2_s_req_atom),
		.l2_s_req_line(l2_s_req_line), .l2_s_req_be(l2_s_req_be),
		.l2_s_req_wdata(l2_s_req_wdata), .l2_s_req_tag(l2_s_req_tag),
		.l2_s_rsp_valid(l2_s_rsp_valid), .l2_s_rsp_write(l2_s_rsp_write),
		.l2_s_rsp_tag(l2_s_rsp_tag), .l2_s_rsp_rdata(l2_s_rsp_rdata), .l2_s_rsp_error(l2_s_rsp_error),
		.l2_inval_all(l2_inval_all), .l2_idle(l2_idle)
	);

	atg_stg_l2 #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.SETS(L2_SETS), .WAYS(L2_WAYS), .MAX_FILLS(8), .MAX_STORES(8), .TAG_W(TAG_W)
	) u_l2 (
		.clk(clk), .rst_n(rst_n),
		.s_req_valid(l2_s_req_valid), .s_req_ready(l2_s_req_ready),
		.s_req_write(l2_s_req_write), .s_req_insn(l2_s_req_insn), .s_req_atom(l2_s_req_atom),
		.s_req_line(l2_s_req_line), .s_req_be(l2_s_req_be),
		.s_req_wdata(l2_s_req_wdata), .s_req_tag(l2_s_req_tag),
		.s_rsp_valid(l2_s_rsp_valid), .s_rsp_write(l2_s_rsp_write),
		.s_rsp_tag(l2_s_rsp_tag), .s_rsp_rdata(l2_s_rsp_rdata), .s_rsp_error(l2_s_rsp_error),
		.m_req_valid(m_req_valid), .m_req_ready(m_req_ready),
		.m_req_write(m_req_write), .m_req_line(m_req_line),
		.m_req_be(m_req_be), .m_req_wdata(m_req_wdata), .m_req_tag(m_req_tag), .m_req_atom(m_req_atom),
		.m_rsp_valid(m_rsp_valid), .m_rsp_write(m_rsp_write),
		.m_rsp_tag(m_rsp_tag), .m_rsp_rdata(m_rsp_rdata),
		.m_rsp_error(m_rsp_error), .m_rsp_nocache(m_rsp_nocache),
		.mc_inv_valid(mc_inv_valid), .mc_inv_line(mc_inv_line),
		.inval_all(l2_inval_all), .l2_idle(l2_idle)
	);

	wire unused_ok = &{1'b0,
		l1_valid[NSTC], l1_stc[NSTC], l1_slot[NSTC], l1_we[NSTC], l1_reg[NSTC], l1_lane[NSTC],
		l1_data[NSTC], l1_go[NSTC], l1_mask[NSTC], l1_ptbase[NSTC],
		l2_valid[NSTC], l2_stc[NSTC], l2_slot[NSTC], l2_we[NSTC], l2_reg[NSTC], l2_lane[NSTC],
		l2_data[NSTC], l2_pw_we[NSTC], l2_pw_addr[NSTC], l2_pw_wmask[NSTC], l2_pw_data[NSTC], l2_go[NSTC], l2_mask[NSTC], l2_info[NSTC],
		l6_valid[0], l6_write[0], l6_tag[0], l6_rdata[0], l6_error[0],
		l7_st_we[NSTC], l7_st_idx[NSTC], l7_st_wdata[NSTC], l7_cs_kick[NSTC], l7_cs_mesh[NSTC],
		l7_lc_kick[NSTC], l7_desc_bind_valid[NSTC], l7_desc_bind_cs[NSTC], l7_desc_bind_kind[NSTC],
		l7_desc_bind_set[NSTC], l7_desc_bind_va[NSTC], l7_desc_bind_size[NSTC], l7_desc_inval[NSTC]};
endmodule

`default_nettype wire
