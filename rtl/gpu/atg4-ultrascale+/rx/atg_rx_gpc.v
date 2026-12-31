/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_gpc: Type C split rasterizer (spec/atg4.md §8.6, §8.7).
 *
 * Wraps atg_rx_front -> atg_prim_send -> (primring) -> atg_prim_slots -> atg_rx_back.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"
`ifdef CFG_ENABLE_MSAA
`define ATG_RX_DEFAULT_ENABLE_MSAA (`CFG_ENABLE_MSAA != 0)
`else
`define ATG_RX_DEFAULT_ENABLE_MSAA 0
`endif

`ifdef CFG_MSAA_SAMPLES
`define ATG_RX_DEFAULT_MSAA_SAMPLES `CFG_MSAA_SAMPLES
`else
`define ATG_RX_DEFAULT_MSAA_SAMPLES 1
`endif

`ifdef CFG_ENABLE_EARLY_Z
`define ATG_RX_DEFAULT_ENABLE_EARLY_Z (`CFG_ENABLE_EARLY_Z != 0)
`else
`define ATG_RX_DEFAULT_ENABLE_EARLY_Z 0
`endif

`ifdef CFG_COARSE_SCAN
`define ATG_RX_DEFAULT_COARSE_SCAN (`CFG_COARSE_SCAN != 0)
`else
`define ATG_RX_DEFAULT_COARSE_SCAN 0
`endif

`ifdef CFG_RX_ENABLE_CPOLY
`define ATG_RX_DEFAULT_ENABLE_CPOLY (`CFG_RX_ENABLE_CPOLY != 0)
`else
`define ATG_RX_DEFAULT_ENABLE_CPOLY 1
`endif

module atg_rx_gpc #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter [GPC_W-1:0] GPC_ID = {GPC_W{1'b0}},
	parameter MSG_W = 2792,
	parameter HAS_SU = 1,
	parameter ENABLE_MSAA = `ATG_RX_DEFAULT_ENABLE_MSAA,
	parameter MSAA_SAMPLES = `ATG_RX_DEFAULT_MSAA_SAMPLES,
	parameter ENABLE_EARLY_Z = `ATG_RX_DEFAULT_ENABLE_EARLY_Z,
	parameter COARSE_SCAN = `ATG_RX_DEFAULT_COARSE_SCAN,
	parameter ENABLE_CPOLY = `ATG_RX_DEFAULT_ENABLE_CPOLY,
	parameter ENABLE_MULTIVIEWPORT = 0,
	parameter MAX_VIEWPORTS = 1,
	parameter MAX_FB_LAYERS = 1,
	parameter NPHYS = 4,
	parameter BEAT_W = NPHYS * 32,
	parameter ENABLE_EARLY_DS = 1
) (
	input wire clk,
	input wire rst_n,
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire raw_kick,
	input wire vf_run_inc,
	input wire sess_abort,
	output wire busy,
	output wire [3:0] fsm,
	/* Primitives to front */
	input wire prim_valid,
	output wire prim_ready,
	input wire [25:0] prim_vtx,
	input wire [2:0] prim_free,
	input wire prim_last,
	input wire prim_is_end,
	input wire [31:0] prim_id,
	/* PT of SU 0 */
	output wire pt_rd,
	output wire [7:0] pt_idx,
	output wire [6:0] pt_word,
	input wire [31:0] pt_rdata,
`ifdef CFG_HAS_STG
	input wire [BEAT_W-1:0] pt_rdata_w,
`endif
	output wire pt_free,
	output wire [7:0] pt_free_idx,
	/* Fragment warps to SU */
	output wire fl_req,
	input wire fl_gnt,
	output wire fl_we,
	output wire [5:0] fl_reg,
	output wire [4:0] fl_lane,
	output wire [NPHYS-1:0] fl_lmask,
	output wire [BEAT_W-1:0] fl_data,
	output wire fl_pw_we,
	output wire [11:0] fl_pw_addr,
`ifdef CFG_HAS_STG
	output wire [3:0] fl_pw_wmask,
	output wire [127:0] fl_pw_data,
`else
	output wire [31:0] fl_pw_data,
`endif
	output wire fl_go,
	output wire [31:0] fl_mask,
	output wire [95:0] fl_info,
	/* Early-DS handshake */
	output wire eds_req_valid,
	input wire eds_req_ready,
	output wire [31:0] eds_req_xy,
	output wire [15:0] eds_req_smask,
	output wire [511:0] eds_req_sdepth,
	output wire eds_req_front,
	output wire [11:0] eds_req_layer,
	input wire eds_rsp_valid,
	input wire [15:0] eds_rsp_smask,
	/* Direct quads to ROP */
	output wire dx_valid,
	input wire dx_ready,
	output wire [15:0] dx_seq,
	output wire [31:0] dx_xy,
	output wire [3:0] dx_mask,
	output wire [127:0] dx_depth,
	output wire dx_last,
	/* Sequence numbers to ROP */
	output wire ord_valid,
	output wire [15:0] ord_seq,
	/* Mesh Stream */
	input wire mesh_valid,
	output wire mesh_ready,
	input wire [701:0] mesh_tri,
	input wire mesh_last,
	input wire [15:0] mesh_id,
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
	input wire [GPC_W-1:0] pr_tx_ret_dst
);
`ifndef CFG_HAS_STG
	wire [BEAT_W-1:0] pt_rdata_w = {BEAT_W{1'b0}};
	wire [3:0] fl_pw_wmask;
`endif
	localparam RX_MVP = (ENABLE_MULTIVIEWPORT != 0) || (MAX_VIEWPORTS > 1);

	wire f_cl_valid, f_cl_ready, f_cl_last, f_cl_end_mark;
	wire [701:0] f_cl_tri;
	wire [31:0] f_cl_prim_id, f_cl_layer, f_cl_vp_idx;
	wire [3:0] f_cl_sel_vp, f_cl_sel_sc;

	wire s_cl_ready, sp_valid, sp_ready, sp_last, setup_busy;
	wire [767:0] sp_tri;
	wire [31:0] sp_prim_id, sp_layer, sp_vp_idx;
	wire [2:0] unused_prim_type;
	wire [15:0] unused_line_width, unused_point_size;
	wire [3:0] unused_viewport_idx;
	wire end_ready;
	wire end_valid = f_cl_valid && f_cl_end_mark && !setup_busy && !sp_valid;
	assign f_cl_ready = f_cl_end_mark ? (!setup_busy && !sp_valid && end_ready) : s_cl_ready;

	wire b_sp_valid, b_sp_ready, b_sp_last;
	wire [767:0] b_sp_tri;
	wire [31:0] b_sp_prim_id, b_sp_layer, b_sp_vp_idx;

	wire c_pt_rd, f_pt_rd, f_pt_busy, c_pt_busy;
	wire [7:0] c_pt_idx, f_pt_idx;
	wire [6:0] c_pt_word, f_pt_word;
	wire front_busy, clip_busy, send_busy, slots_busy;
	wire [2:0] stage_busy;

	wire s_pt_rd, s_pt_free;
	wire [7:0] s_pt_idx, s_pt_free_idx;
	wire [6:0] s_pt_word;
	assign pt_rd = c_pt_rd || s_pt_rd;
	assign pt_idx = s_pt_rd ? s_pt_idx : c_pt_idx;
	assign pt_word = s_pt_rd ? s_pt_word : c_pt_word;
	assign pt_free = s_pt_free;
	assign pt_free_idx = s_pt_free_idx;

	localparam SLOT_DEPTH_W = 3;
	localparam SLOT_W = GPC_W + SLOT_DEPTH_W;
	wire [SLOT_W-1:0] b_sp_slot_id, b_slot_id, b_slot_free_id;
	wire b_slot_rd, b_slot_free;
	wire [1:0] b_slot_vtx;
	wire [6:0] b_slot_word;
	wire [BEAT_W-1:0] b_slot_rdata_w;
	wire unused_f_pt_rd = f_pt_rd;
	wire [7:0] unused_f_pt_idx = f_pt_idx;
	wire [6:0] unused_f_pt_word = f_pt_word;
	wire unused_back_pt_free;
	wire [7:0] unused_back_pt_free_idx;

	atg_rx_front #(
		.ENABLE_CPOLY(ENABLE_CPOLY),
		.ENABLE_MULTIVIEWPORT(RX_MVP),
		.MAX_FB_LAYERS(MAX_FB_LAYERS)
	) front (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.raw_kick(raw_kick), .sess_abort(sess_abort),
		.busy(front_busy), .clip_busy(clip_busy),
		.prim_valid(prim_valid), .prim_ready(prim_ready),
		.prim_vtx(prim_vtx), .prim_id(prim_id), .prim_free(prim_free), .prim_last(prim_last),
		.prim_is_end(prim_is_end),
		.pt_rd(c_pt_rd), .pt_idx(c_pt_idx), .pt_word(c_pt_word), .pt_rdata(pt_rdata),
		.pt_busy(s_pt_rd), .pt_active(c_pt_busy),
		.cl_valid(f_cl_valid), .cl_ready(f_cl_ready), .cl_tri(f_cl_tri), .cl_prim_id(f_cl_prim_id),
		.cl_layer(f_cl_layer), .cl_vp_idx(f_cl_vp_idx), .cl_sel_vp(f_cl_sel_vp), .cl_sel_sc(f_cl_sel_sc),
		.cl_last(f_cl_last), .cl_end_mark(f_cl_end_mark)
	);

	atg_rx_setup #(
		.ENABLE_MULTIVIEWPORT(RX_MVP)
	) setup (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.sess_abort(sess_abort),
		.cl_valid(f_cl_valid && !f_cl_end_mark), .cl_ready(s_cl_ready), .cl_tri(f_cl_tri),
		.cl_prim_id(f_cl_prim_id), .cl_layer(f_cl_layer), .cl_vp_idx(f_cl_vp_idx),
		.cl_sel_vp(f_cl_sel_vp), .cl_sel_sc(f_cl_sel_sc), .cl_last(f_cl_last),
		.mesh_valid(mesh_valid), .mesh_ready(mesh_ready), .mesh_tri(mesh_tri),
		.mesh_last(mesh_last), .mesh_id(mesh_id),
		.sp_valid(sp_valid), .sp_ready(sp_ready), .sp_tri(sp_tri), .sp_prim_id(sp_prim_id),
		.sp_layer(sp_layer), .sp_vp_idx(sp_vp_idx), .sp_last(sp_last),
		.busy(setup_busy),
		.prim_type(unused_prim_type),
		.cur_line_width(unused_line_width),
		.cur_point_size(unused_point_size),
		.cur_viewport_idx(unused_viewport_idx)
	);

	atg_prim_send #(
		.NGPC(NGPC), .GPC_W(GPC_W), .SLOTS_PER_SRC(8), .NPHYS(NPHYS), .BEAT_W(BEAT_W), .MSG_W(MSG_W)
	) u_send (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.sp_valid(sp_valid), .sp_ready(sp_ready), .sp_tri(sp_tri),
		.sp_prim_id(sp_prim_id), .sp_layer(sp_layer), .sp_vp_idx(sp_vp_idx),
		.sp_last(sp_last),
		.end_valid(end_valid), .end_ready(end_ready),
		.pt_rd(s_pt_rd), .pt_idx(s_pt_idx), .pt_word(s_pt_word), .pt_rdata_w(pt_rdata_w),
		.pt_free(s_pt_free), .pt_free_idx(s_pt_free_idx),
		.tx_valid(pr_tx_valid), .tx_ready(pr_tx_ready),
		.tx_dst_mask(pr_tx_dst_mask), .tx_msg(pr_tx_msg),
		.tx_ret_valid(pr_tx_ret_valid), .tx_ret_dst(pr_tx_ret_dst),
		.busy(send_busy)
	);

	atg_prim_slots #(
		.NGPC(NGPC), .GPC_W(GPC_W), .SLOTS_PER_SRC(8), .NPHYS(NPHYS), .BEAT_W(BEAT_W), .MSG_W(MSG_W)
	) u_slots (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.vf_run_inc(vf_run_inc),
		.rx_valid(pr_rx_valid), .rx_src(pr_rx_src), .rx_msg(pr_rx_msg),
		.lret_valid(pr_lret_valid), .lret_ready(pr_lret_ready), .lret_dst(pr_lret_dst),
		.sp_valid(b_sp_valid), .sp_ready(b_sp_ready), .sp_tri(b_sp_tri),
		.sp_prim_id(b_sp_prim_id), .sp_layer(b_sp_layer), .sp_vp_idx(b_sp_vp_idx),
		.sp_last(b_sp_last), .sp_slot_id(b_sp_slot_id),
		.slot_rd(b_slot_rd), .slot_id(b_slot_id), .slot_vtx(b_slot_vtx), .slot_word(b_slot_word),
		.slot_rdata_w(b_slot_rdata_w), .slot_free(b_slot_free), .slot_free_id(b_slot_free_id),
		.busy(slots_busy)
	);

	atg_rx_back #(
		.HAS_SU(HAS_SU),
		.HAS_SETUP(0),
		.SLOT_W(SLOT_W),
		.ENABLE_MSAA(ENABLE_MSAA),
		.MSAA_SAMPLES(MSAA_SAMPLES),
		.ENABLE_EARLY_Z(ENABLE_EARLY_Z),
		.COARSE_SCAN(COARSE_SCAN),
		.ENABLE_MULTIVIEWPORT(RX_MVP),
		.NGPC(NGPC),
		.GPC_W(GPC_W),
		.GPC_ID(GPC_ID),
		.NPHYS(NPHYS),
		.BEAT_W(BEAT_W),
		.ENABLE_EARLY_DS(ENABLE_EARLY_DS)
	) back (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.sess_abort(sess_abort), .stage_busy(stage_busy),
		.cl_valid(1'b0), .cl_ready(), .cl_tri(702'd0), .cl_prim_id(32'd0),
		.cl_layer(32'd0), .cl_vp_idx(32'd0), .cl_sel_vp(4'd0), .cl_sel_sc(4'd0),
		.cl_last(1'b0),
		.in_sp_valid(b_sp_valid), .in_sp_ready(b_sp_ready), .in_sp_tri(b_sp_tri),
		.in_sp_prim_id(b_sp_prim_id), .in_sp_layer(b_sp_layer), .in_sp_vp_idx(b_sp_vp_idx),
		.in_sp_last(b_sp_last), .in_sp_slot_id(b_sp_slot_id),
		.slot_rd(b_slot_rd), .slot_id(b_slot_id), .slot_vtx(b_slot_vtx), .slot_word(b_slot_word),
		.slot_rdata_w(b_slot_rdata_w), .slot_free(b_slot_free), .slot_free_id(b_slot_free_id),
		.mesh_valid(1'b0), .mesh_ready(), .mesh_tri(702'd0),
		.mesh_last(1'b0), .mesh_id(16'd0),
		.pt_rd(f_pt_rd), .pt_idx(f_pt_idx), .pt_word(f_pt_word), .pt_rdata(pt_rdata),
`ifdef CFG_HAS_STG
		.pt_rdata_w(pt_rdata_w),
`endif
		.pt_busy(f_pt_busy), .front_pt_active(1'b0),
		.pt_free(unused_back_pt_free), .pt_free_idx(unused_back_pt_free_idx),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane),
		.fl_lmask(fl_lmask), .fl_data(fl_data), .fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr),
`ifdef CFG_HAS_STG
		.fl_pw_wmask(fl_pw_wmask),
`endif
		.fl_pw_data(fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.eds_req_valid(eds_req_valid), .eds_req_ready(eds_req_ready),
		.eds_req_xy(eds_req_xy), .eds_req_smask(eds_req_smask),
		.eds_req_sdepth(eds_req_sdepth), .eds_req_front(eds_req_front), .eds_req_layer(eds_req_layer),
		.eds_rsp_valid(eds_rsp_valid), .eds_rsp_smask(eds_rsp_smask),
		.dx_valid(dx_valid), .dx_ready(dx_ready), .dx_seq(dx_seq), .dx_xy(dx_xy),
		.dx_mask(dx_mask), .dx_depth(dx_depth), .dx_last(dx_last),
		.ord_valid(ord_valid), .ord_seq(ord_seq)
	);

	assign busy = front_busy || setup_busy || send_busy || slots_busy || (|stage_busy);
	assign fsm  = {clip_busy, stage_busy};
endmodule

`default_nettype wire
