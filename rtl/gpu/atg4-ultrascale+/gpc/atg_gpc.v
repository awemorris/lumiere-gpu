/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_gpc: Graphics Processing Cluster (Type C, spec/atg4.md §8.1).
 *
 * Contains atg_r_cpt, atg_fpc (with atg_rx_gpc), and atg_stg (1..4 STCs
 * with shared VA L2). Exposes primitive ring ports, CPT message ports,
 * and AMB memory ports (VF, ROP, STG) + MC write-invalidate lane.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_gpc #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter [GPC_W-1:0] GPC_ID = {GPC_W{1'b0}},
	parameter MSG_W = 2792,
	parameter CTRL_W = 212,
	parameter NSTC = 2,
	parameter NPHYS = 4,
	parameter BEAT_W = NPHYS * 32,
	parameter NWARPS = 4,
	parameter WARP_W = (NWARPS <= 2) ? 1 : ((NWARPS <= 4) ? 2 : 3),
	parameter GRP_W = 2,
	parameter NREGS = 32,
	parameter SB_ENTRIES = 4,
	parameter SBE_W = 2,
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
	parameter HAS_VF = 1,
	parameter HAS_RX = 1,
	parameter HAS_ROP = 1,
	parameter HAS_TU = 1,
	parameter SKIP_EMPTY = 1,
	parameter GHCI_MINOR = 0,
	parameter RX_ENABLE_MSAA = 0,
	parameter RX_MSAA_SAMPLES = 1,
	parameter RX_ENABLE_EARLY_Z = 0,
	parameter RX_COARSE_SCAN = 0,
	parameter RX_ENABLE_CPOLY = 1,
	parameter RX_ENABLE_MULTIVIEWPORT = 0,
	parameter MAX_VIEWPORTS = 1,
	parameter MAX_FB_LAYERS = 1,
	parameter ROP_STENCIL = 1,
	parameter ROP_ENABLE_DEPTH32F = 0,
	parameter ROP_ENABLE_DEPTH24_S8 = 0,
	parameter ROP_ENABLE_DEPTH16 = 0,
	parameter HAS_ROP_FBLEND = 0,
	parameter HAS_ROP_PACK = 0,
	parameter HAS_FMT_RGB565 = 0,
	parameter ENABLE_DEPTH_BOUNDS = 0,
	parameter HAS_DS_CACHE = 0,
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
	parameter TU_ENABLE_STENCIL8 = 0
) (
	input wire clk,
	input wire rst_n,

	/* CPT message interface */
	input wire ctrl_valid,
	input wire [CTRL_W-1:0] ctrl_msg,
	input wire [7:0] ctrl_seq,
	output wire sts_valid,
	output wire [7:0] sts_seq,
	output wire sts_vf_busy,
	output wire sts_rx_busy,
	output wire sts_rop_busy,
	output wire sts_su_busy,
	output wire [7:0] sts_chunk_rx,
	output wire [7:0] sts_chunk_done,
	output wire sts_scrub_busy,
	output wire [39:0] sts_occ,
	output wire flt_valid,
	output wire [2:0] flt_unit,
	output wire [3:0] flt_kind,
	output wire [31:0] flt_addr,
	output wire [2:0] flt_stage,
	output wire flt_wr,

	/* Primitive ring interface */
	output wire pr_tx_valid,
	input wire pr_tx_ready,
	output wire [NGPC-1:0] pr_tx_dst_mask,
	output wire [MSG_W-1:0] pr_tx_msg,
	input wire pr_rx_valid,
	input wire [GPC_W-1:0] pr_rx_src,
	input wire [MSG_W-1:0] pr_rx_msg,
	output wire pr_lret_valid,
	input wire pr_lret_ready,
	output wire [GPC_W-1:0] pr_lret_dst,
	input wire pr_tx_ret_valid,
	input wire [GPC_W-1:0] pr_tx_ret_dst,

	/* VF AMB port */
	output wire v_req_valid,
	input wire v_req_ready,
	output wire v_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] v_req_line,
	output wire [LINE_BYTES-1:0] v_req_be,
	output wire [LINE_BYTES*8-1:0] v_req_wdata,
	output wire [7:0] v_req_tag,
	input wire v_rsp_valid,
	input wire v_rsp_write,
	input wire [7:0] v_rsp_tag,
	input wire [LINE_BYTES*8-1:0] v_rsp_rdata,
	input wire v_rsp_error,

	/* ROP AMB port */
	output wire r_req_valid,
	input wire r_req_ready,
	output wire r_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] r_req_line,
	output wire [LINE_BYTES-1:0] r_req_be,
	output wire [LINE_BYTES*8-1:0] r_req_wdata,
	output wire [7:0] r_req_tag,
	input wire r_rsp_valid,
	input wire r_rsp_write,
	input wire [7:0] r_rsp_tag,
	input wire [LINE_BYTES*8-1:0] r_rsp_rdata,
	input wire r_rsp_error,

	/* STG AMB port */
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

	/* MC write-invalidate lane */
	input wire mc_inv_valid,
	input wire [ADDR_W-LINE_SHIFT-1:0] mc_inv_line
);
	wire st_we;
	wire [9:0] st_idx;
	wire [31:0] st_wdata;
	wire draw_kick, raw_kick, cs_kick, cs_mesh, lc_kick;
	wire dist_cs_act;
	wire [15:0] chunk_gx, chunk_gy, chunk_gz, chunk_cnt;
	wire [3:0] inv;
	wire scrub, inval_l2, occ_clear;
	wire desc_bind_valid, desc_bind_cs;
	wire [2:0] desc_bind_kind;
	wire [3:0] desc_bind_set;
	wire [63:0] desc_bind_va;
	wire [15:0] desc_bind_size;
	wire desc_inval, sess_abort, flush_hint;

	wire vf_busy, rx_busy, rop_busy, su_busy, scrub_busy;
	wire [39:0] occ_count;
	wire stg_fault, stg_fault_wr;
	wire [7:0] stg_fault_kind;
	wire [63:0] stg_fault_addr;
	wire [3:0] stg_fault_stage;

	atg_r_cpt #(.CTRL_W(CTRL_W)) u_rcpt (
		.clk(clk), .rst_n(rst_n),
		.ctrl_valid(ctrl_valid), .ctrl_msg(ctrl_msg), .ctrl_seq(ctrl_seq),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.draw_kick(draw_kick), .raw_kick(raw_kick), .cs_kick(cs_kick),
		.cs_mesh(cs_mesh), .lc_kick(lc_kick), .inv(inv), .scrub(scrub),
		.inval_l2(inval_l2), .occ_clear(occ_clear),
		.desc_bind_valid(desc_bind_valid), .desc_bind_cs(desc_bind_cs),
		.desc_bind_kind(desc_bind_kind), .desc_bind_set(desc_bind_set),
		.desc_bind_va(desc_bind_va), .desc_bind_size(desc_bind_size),
		.desc_inval(desc_inval), .sess_abort(sess_abort), .flush_hint(flush_hint),
		.vf_busy(vf_busy), .rx_busy(rx_busy), .rop_busy(rop_busy),
		.su_busy(su_busy), .scrub_busy(scrub_busy), .occ_count(occ_count),
		.l_fault_valid(stg_fault), .l_fault_unit(3'd4),
		.l_fault_kind(stg_fault_kind[3:0]), .l_fault_addr(stg_fault_addr[31:0]),
		.l_fault_stage(stg_fault_stage[2:0]), .l_fault_wr(stg_fault_wr),
		.sts_valid(sts_valid), .sts_seq(sts_seq),
		.sts_vf_busy(sts_vf_busy), .sts_rx_busy(sts_rx_busy),
		.sts_rop_busy(sts_rop_busy), .sts_su_busy(sts_su_busy),
		.dist_cs_act(dist_cs_act),
		.chunk_gx(chunk_gx), .chunk_gy(chunk_gy), .chunk_gz(chunk_gz), .chunk_cnt(chunk_cnt),
		.sts_chunk_rx(sts_chunk_rx),
		.sts_chunk_done(sts_chunk_done),
		.sts_scrub_busy(sts_scrub_busy), .sts_occ(sts_occ),
		.flt_valid(flt_valid), .flt_unit(flt_unit), .flt_kind(flt_kind),
		.flt_addr(flt_addr), .flt_stage(flt_stage), .flt_wr(flt_wr)
	);

	/* Links (1)-(4) between FPC and STG */
	wire vl_req, vl_gnt, vl_we, vl_go;
	wire [7:0] vl_go_ptbase;
	wire [5:0] vl_reg;
	wire [4:0] vl_lane;
	wire [NPHYS-1:0] vl_lmask;
	wire [BEAT_W-1:0] vl_data;
	wire [31:0] vl_mask;

	wire fl_req, fl_gnt, fl_we, fl_pw_we, fl_go;
	wire [5:0] fl_reg;
	wire [4:0] fl_lane;
	wire [NPHYS-1:0] fl_lmask;
	wire [BEAT_W-1:0] fl_data;
	wire [11:0] fl_pw_addr;
	wire [3:0] fl_pw_wmask;
	wire [127:0] fl_pw_data;
	wire [31:0] fl_mask;
	wire [95:0] fl_info;

	wire pt_exp_valid, pt_exp_ready, pt_exp_end;
	wire [2:0] pt_exp_blk;
	wire [GRP_W-1:0] pt_exp_grp;
	wire [6:0] pt_exp_word;
	wire [NPHYS-1:0] pt_exp_mask;
	wire [NPHYS*32-1:0] pt_exp_data;

	wire ex_valid, ex_ready, ex_has_src1, ex_last;
	wire [15:0] ex_seq, ex_next;
	wire [31:0] ex_xy;
	wire [3:0] ex_mask;
	wire [511:0] ex_color, ex_color1;
	wire [127:0] ex_depth;
	wire [166:0] ex_aux;

	wire pt_scrub_busy;
	assign scrub_busy = pt_scrub_busy;

	wire [3:0] unused_vf_fsm, unused_rx_fsm, unused_rop_fsm;
	wire unused_stg_abort_empty, unused_vl_avail, unused_fl_avail;
	wire [WARP_W-1:0] unused_vl_slot, unused_fl_slot;

	atg_fpc #(
		.HAS_VF(HAS_VF), .HAS_RX(HAS_RX), .HAS_ROP(HAS_ROP), .HAS_SU(1),
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.PATH_REGS(0),
		.RX_ENABLE_MSAA(RX_ENABLE_MSAA),
		.RX_MSAA_SAMPLES(RX_MSAA_SAMPLES),
		.RX_ENABLE_EARLY_Z(RX_ENABLE_EARLY_Z),
		.RX_COARSE_SCAN(RX_COARSE_SCAN),
		.RX_ENABLE_CPOLY(RX_ENABLE_CPOLY),
		.RX_ENABLE_MULTIVIEWPORT(RX_ENABLE_MULTIVIEWPORT),
		.MAX_VIEWPORTS(MAX_VIEWPORTS),
		.MAX_FB_LAYERS(MAX_FB_LAYERS),
		.ROP_STENCIL(ROP_STENCIL),
		.MRT_COUNT((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? MRT_COUNT : 4'd0),
		.ROP_ENABLE_DEPTH32F(ROP_ENABLE_DEPTH32F),
		.ROP_ENABLE_DEPTH24_S8(ROP_ENABLE_DEPTH24_S8),
		.ROP_ENABLE_DEPTH16(ROP_ENABLE_DEPTH16),
		.HAS_ROP_FBLEND(HAS_ROP_FBLEND),
		.HAS_ROP_PACK(HAS_ROP_PACK),
		.HAS_FMT_RGB565(HAS_FMT_RGB565),
		.ENABLE_DEPTH_BOUNDS(ENABLE_DEPTH_BOUNDS),
		.HAS_DS_CACHE(HAS_DS_CACHE),
		.HAS_PT(1), .LINK_FF(1),
		.NPHYS(NPHYS), .BEAT_W(BEAT_W), .GRP_W(GRP_W),
		.PT_ENTRIES(PT_ENTRIES), .VARY_WORDS(VARY_WORDS),
		.NGPC(NGPC), .GPC_W(GPC_W), .GPC_ID(GPC_ID), .MSG_W(MSG_W)
	) u_fpc (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.st_we(st_we), .st_idx(st_idx[8:0]), .st_wdata(st_wdata),
		.draw_kick(draw_kick), .raw_kick(raw_kick), .occ_clear(occ_clear), .occ_count(occ_count),
		.up_busy(vf_busy || rx_busy || su_busy), .flush_hint(flush_hint),
		.vf_busy(vf_busy), .rx_busy(rx_busy), .rop_busy(rop_busy),
		.draw_kick_ack(), .raw_kick_ack(),
		.vf_fsm(unused_vf_fsm), .rx_fsm(unused_rx_fsm), .rop_fsm(unused_rop_fsm),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_ptbase(8'd0),
		.vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane),
		.vl_lmask(vl_lmask), .vl_data(vl_data), .vl_go(vl_go), .vl_mask(vl_mask),
		.fl_req(fl_req), .fl_gnt(fl_gnt),
		.fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane),
		.fl_lmask(fl_lmask), .fl_data(fl_data),
		.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_wmask(fl_pw_wmask), .fl_pw_data(fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.pt_rd(), .pt_idx(), .pt_word(), .pt_rdata(32'd0),
		.pt_free(), .pt_free_idx(), .pt_done(8'd0),
		.ex_valid(ex_valid), .ex_ready(ex_ready), .ex_seq(ex_seq), .ex_xy(ex_xy),
		.ex_mask(ex_mask), .ex_color(ex_color), .ex_color1(ex_color1),
		.ex_has_src1(ex_has_src1), .ex_depth(ex_depth), .ex_last(ex_last),
		.ex_aux(ex_aux), .ex_next(ex_next),
		.mesh_valid(1'b0), .mesh_ready(), .mesh_tri(702'd0), .mesh_last(1'b0), .mesh_id(16'd0),
		.v_req_valid(v_req_valid), .v_req_ready(v_req_ready), .v_req_write(v_req_write),
		.v_req_line(v_req_line), .v_req_be(v_req_be), .v_req_wdata(v_req_wdata), .v_req_tag(v_req_tag),
		.v_rsp_valid(v_rsp_valid), .v_rsp_write(v_rsp_write), .v_rsp_tag(v_rsp_tag),
		.v_rsp_rdata(v_rsp_rdata), .v_rsp_error(v_rsp_error),
		.r_req_valid(r_req_valid), .r_req_ready(r_req_ready), .r_req_write(r_req_write),
		.r_req_line(r_req_line), .r_req_be(r_req_be), .r_req_wdata(r_req_wdata), .r_req_tag(r_req_tag),
		.r_rsp_valid(r_rsp_valid), .r_rsp_write(r_rsp_write), .r_rsp_tag(r_rsp_tag),
		.r_rsp_rdata(r_rsp_rdata), .r_rsp_error(r_rsp_error),
		.vl_go_ptbase(vl_go_ptbase), .scrub(scrub), .pt_scrub_busy(pt_scrub_busy),
		.pt_exp_valid(pt_exp_valid), .pt_exp_ready(pt_exp_ready), .pt_exp_end(pt_exp_end),
		.pt_exp_blk(pt_exp_blk), .pt_exp_grp(pt_exp_grp), .pt_exp_word(pt_exp_word),
		.pt_exp_mask(pt_exp_mask), .pt_exp_data(pt_exp_data),
		.pr_tx_valid(pr_tx_valid), .pr_tx_ready(pr_tx_ready),
		.pr_tx_dst_mask(pr_tx_dst_mask), .pr_tx_msg(pr_tx_msg),
		.pr_rx_valid(pr_rx_valid), .pr_rx_src(pr_rx_src), .pr_rx_msg(pr_rx_msg),
		.pr_lret_valid(pr_lret_valid), .pr_lret_ready(pr_lret_ready), .pr_lret_dst(pr_lret_dst),
		.pr_tx_ret_valid(pr_tx_ret_valid), .pr_tx_ret_dst(pr_tx_ret_dst)
	);

	atg_stg #(
		.NSTC(NSTC),
		.NPHYS(NPHYS), .BEAT_W(BEAT_W), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W),
		.NREGS(NREGS), .SB_ENTRIES(SB_ENTRIES), .SBE_W(SBE_W),
		.SHORT_LAT(SHORT_LAT), .FRAG_RESERVE(FRAG_RESERVE),
		.PACKED(PACKED), .PK_SHARED(PK_SHARED), .SUBGROUP(SUBGROUP),
		.HAS_MESH(HAS_MESH), .MS4(MS4),
		.LDS_BYTES(LDS_BYTES), .PT_ENTRIES(PT_ENTRIES), .VARY_WORDS(VARY_WORDS),
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.MRT_COUNT((HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0) ? MRT_COUNT : 4'd0),
		.DUAL_SOURCE((HAS_ROP != 0) ? DUAL_SOURCE : 0),
		.HAS_GFX(HAS_VF != 0 && HAS_RX != 0 && HAS_ROP != 0),
		.HAS_TU(HAS_TU != 0),
		.SKIP_EMPTY(SKIP_EMPTY), .GHCI_MINOR(GHCI_MINOR),
		.ENABLE_DISPATCH_BASE(ENABLE_DISPATCH_BASE),
		.ENABLE_MULTIVIEW(ENABLE_MULTIVIEW),
		.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
		.ENABLE_ZERO_INIT_WG_MEM(ENABLE_ZERO_INIT_WG_MEM),
		.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
		.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
		.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
		.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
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
		.TU_ENABLE_DEPTH32F_S8(TU_ENABLE_DEPTH32F_S8), .TU_ENABLE_STENCIL8(TU_ENABLE_STENCIL8)
	) u_stg (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.cs_kick(cs_kick), .cs_mesh(cs_mesh), .lc_kick(lc_kick),
		.chunk_gx(chunk_gx), .chunk_gy(chunk_gy), .chunk_gz(chunk_gz), .chunk_cnt(chunk_cnt),
		.dist_cs_act(dist_cs_act),
		.inv(inv), .scrub(scrub),
		.inval_l2(inval_l2),
		.desc_bind_valid(desc_bind_valid), .desc_bind_cs(desc_bind_cs),
		.desc_bind_kind(desc_bind_kind[0]), .desc_bind_set(desc_bind_set[2:0]),
		.desc_bind_va(desc_bind_va), .desc_bind_size(desc_bind_size),
		.desc_inval(desc_inval),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_slot(unused_vl_slot),
		.vl_ptbase(), .vl_avail(unused_vl_avail),
		.vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane), .vl_lmask(vl_lmask), .vl_data(vl_data),
		.vl_go(vl_go), .vl_mask(vl_mask), .vl_go_ptbase(vl_go_ptbase),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(unused_fl_slot),
		.fl_avail(unused_fl_avail),
		.fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane), .fl_lmask(fl_lmask), .fl_data(fl_data),
		.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_wmask(fl_pw_wmask), .fl_pw_data(fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.pt_exp_valid(pt_exp_valid), .pt_exp_ready(pt_exp_ready), .pt_exp_end(pt_exp_end),
		.pt_exp_blk(pt_exp_blk), .pt_exp_grp(pt_exp_grp), .pt_exp_word(pt_exp_word),
		.pt_exp_mask(pt_exp_mask), .pt_exp_data(pt_exp_data),
		.ex_valid(ex_valid), .ex_ready(ex_ready), .ex_seq(ex_seq), .ex_xy(ex_xy),
		.ex_mask(ex_mask), .ex_color(ex_color), .ex_color1(ex_color1),
		.ex_has_src1(ex_has_src1), .ex_depth(ex_depth), .ex_last(ex_last),
		.ex_next(ex_next), .ex_aux(ex_aux),
		.m_req_valid(m_req_valid), .m_req_ready(m_req_ready), .m_req_write(m_req_write),
		.m_req_line(m_req_line), .m_req_be(m_req_be), .m_req_wdata(m_req_wdata), .m_req_tag(m_req_tag), .m_req_atom(m_req_atom),
		.m_rsp_valid(m_rsp_valid), .m_rsp_write(m_rsp_write), .m_rsp_tag(m_rsp_tag),
		.m_rsp_rdata(m_rsp_rdata), .m_rsp_error(m_rsp_error), .m_rsp_nocache(m_rsp_nocache),
		.mc_inv_valid(mc_inv_valid), .mc_inv_line(mc_inv_line),
		.stg_busy(su_busy), .stg_abort_empty(unused_stg_abort_empty),
		.stg_fault(stg_fault), .stg_fault_kind(stg_fault_kind),
		.stg_fault_addr(stg_fault_addr), .stg_fault_stage(stg_fault_stage), .stg_fault_wr(stg_fault_wr)
	);
endmodule

`default_nettype wire
