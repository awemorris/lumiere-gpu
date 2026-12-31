/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx: The rasterizer (design §3.8): clip, setup, quad scan into
 * fragment warps (or direct quads), sequence numbers for the ROP order.
 *
 * Wiring of its children; see spec/gpu/rx/atg_rx.md.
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

module atg_rx #(
	parameter HAS_SU = 1,	/* Fragment warps to an SU (0: DEBUG_COLOR quads to the ROP) */
	parameter ENABLE_MSAA = `ATG_RX_DEFAULT_ENABLE_MSAA,
	parameter MSAA_SAMPLES = `ATG_RX_DEFAULT_MSAA_SAMPLES,
	parameter ENABLE_EARLY_Z = `ATG_RX_DEFAULT_ENABLE_EARLY_Z,
	parameter COARSE_SCAN = `ATG_RX_DEFAULT_COARSE_SCAN,
	parameter ENABLE_CPOLY = `ATG_RX_DEFAULT_ENABLE_CPOLY,
	parameter ENABLE_MULTIVIEWPORT = 0,
	parameter MAX_VIEWPORTS = 1,
	parameter MAX_FB_LAYERS = 1,
`ifdef CFG_HAS_STG
	parameter NPHYS = 4,
	parameter BEAT_W = NPHYS * 32,
`endif
	parameter ENABLE_EARLY_DS = 1
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire raw_kick,
	input wire sess_abort,
	output wire busy,
	output wire [3:0] fsm,
	/* Primitives to the RX */
	input wire prim_valid,
	output wire prim_ready,
	input wire [25:0] prim_vtx,
	input wire [2:0] prim_free,
	input wire prim_last,
	input wire [31:0] prim_id,
	/* PT of SU 0 (atg_su pt_*) */
	output wire pt_rd,
	output wire [7:0] pt_idx,
	output wire [6:0] pt_word,
	input wire [31:0] pt_rdata,
`ifdef CFG_HAS_STG
	input wire [BEAT_W-1:0] pt_rdata_w,
`endif
	output wire pt_free,
	output wire [7:0] pt_free_idx,
	/* Fragment warps to the SU (atg_su fl_*) */
	output wire fl_req,
	input wire fl_gnt,
	output wire fl_we,
	output wire [5:0] fl_reg,
	output wire [4:0] fl_lane,
`ifdef CFG_HAS_STG
	output wire [NPHYS-1:0] fl_lmask,
	output wire [BEAT_W-1:0] fl_data,
`else
	output wire [31:0] fl_data,
`endif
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
	/* Early-DS handshake (atg_rx_frag <-> atg_rop_ds) */
	output wire eds_req_valid,
	input wire eds_req_ready,
	output wire [31:0] eds_req_xy,
	output wire [15:0] eds_req_smask,
	output wire [511:0] eds_req_sdepth,
	output wire eds_req_front,
	output wire [11:0] eds_req_layer,
	input wire eds_rsp_valid,
	input wire [15:0] eds_rsp_smask,
	/* Direct fragments to the ROP (no SU: DEBUG_COLOR) */
	output wire dx_valid,
	input wire dx_ready,
	output wire [15:0] dx_seq,
	output wire [31:0] dx_xy,
	output wire [3:0] dx_mask,
	output wire [127:0] dx_depth,
	output wire dx_last,
	/* Sequence numbers to the ROP */
	output wire ord_valid,
	output wire [15:0] ord_seq,
	/* Mesh Stream (from atg_su_exp_mesh) */
	input wire mesh_valid,
	output wire mesh_ready,
	input wire [701:0] mesh_tri,
	input wire mesh_last,
	input wire [15:0] mesh_id
);
	localparam RX_MVP = (ENABLE_MULTIVIEWPORT != 0) || (MAX_VIEWPORTS > 1);

	wire cl_valid, cl_ready, cl_last;
	wire [701:0] cl_tri;
	wire [31:0] cl_prim_id;
	wire [31:0] cl_layer;
	wire [31:0] cl_vp_idx;
	wire [3:0] cl_sel_vp, cl_sel_sc;
	wire c_pt_rd, f_pt_rd, f_pt_busy, c_pt_busy;
	wire [7:0] c_pt_idx, f_pt_idx;
	wire [6:0] c_pt_word, f_pt_word;
	wire front_busy, clip_busy;
	wire [2:0] stage_busy;

	/* One PT read port: atg_rx_frag's copy has priority, the clip waits while pt_busy. */
	assign pt_rd = c_pt_rd || f_pt_rd;
	assign pt_idx = f_pt_rd ? f_pt_idx : c_pt_idx;
	assign pt_word = f_pt_rd ? f_pt_word : c_pt_word;

`ifdef CFG_HAS_GPC
	wire cl_end_mark_unused;
`endif
	atg_rx_front #(
		.ENABLE_CPOLY(ENABLE_CPOLY),
		.ENABLE_MULTIVIEWPORT(RX_MVP),
		.MAX_FB_LAYERS(MAX_FB_LAYERS)
	) front (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.raw_kick(raw_kick), .sess_abort(sess_abort),
		.busy(front_busy), .clip_busy(clip_busy),
		.prim_valid(prim_valid), .prim_ready(prim_ready), .prim_vtx(prim_vtx),
		.prim_free(prim_free), .prim_last(prim_last),
`ifdef CFG_HAS_GPC
		.prim_is_end(1'b0), .cl_end_mark(cl_end_mark_unused),
`endif
		.prim_id(prim_id),
		.pt_rd(c_pt_rd), .pt_idx(c_pt_idx), .pt_word(c_pt_word), .pt_rdata(pt_rdata),
		.pt_busy(f_pt_busy),
		.pt_active(c_pt_busy),
		.cl_valid(cl_valid), .cl_ready(cl_ready), .cl_tri(cl_tri), .cl_prim_id(cl_prim_id),
		.cl_layer(cl_layer), .cl_vp_idx(cl_vp_idx), .cl_sel_vp(cl_sel_vp), .cl_sel_sc(cl_sel_sc),
		.cl_last(cl_last)
	);

	atg_rx_back #(
		.HAS_SU(HAS_SU),
		.ENABLE_MSAA(ENABLE_MSAA),
		.MSAA_SAMPLES(MSAA_SAMPLES),
		.ENABLE_EARLY_Z(ENABLE_EARLY_Z),
		.COARSE_SCAN(COARSE_SCAN),
		.ENABLE_MULTIVIEWPORT(RX_MVP),
`ifdef CFG_HAS_STG
		.NPHYS(NPHYS),
		.BEAT_W(BEAT_W),
`endif
		.ENABLE_EARLY_DS(ENABLE_EARLY_DS)
	) back (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.sess_abort(sess_abort), .stage_busy(stage_busy),
		.cl_valid(cl_valid), .cl_ready(cl_ready), .cl_tri(cl_tri), .cl_prim_id(cl_prim_id),
		.cl_layer(cl_layer), .cl_vp_idx(cl_vp_idx), .cl_sel_vp(cl_sel_vp), .cl_sel_sc(cl_sel_sc),
		.cl_last(cl_last),
		.in_sp_valid(1'b0), .in_sp_ready(), .in_sp_tri(768'd0), .in_sp_prim_id(32'd0),
		.in_sp_layer(32'd0), .in_sp_vp_idx(32'd0), .in_sp_last(1'b0), .in_sp_slot_id(5'd0),
`ifdef CFG_HAS_STG
		.slot_rd(), .slot_id(), .slot_vtx(), .slot_word(), .slot_rdata_w({BEAT_W{1'b0}}),
`else
		.slot_rd(), .slot_id(), .slot_vtx(), .slot_word(), .slot_rdata_w(128'd0),
`endif
		.slot_free(), .slot_free_id(),
		.mesh_valid(mesh_valid), .mesh_ready(mesh_ready), .mesh_tri(mesh_tri),
		.mesh_last(mesh_last), .mesh_id(mesh_id),
		.pt_rd(f_pt_rd), .pt_idx(f_pt_idx), .pt_word(f_pt_word), .pt_rdata(pt_rdata),
`ifdef CFG_HAS_STG
		.pt_rdata_w(pt_rdata_w),
`endif
		.pt_busy(f_pt_busy),
		.front_pt_active(c_pt_busy),
		.pt_free(pt_free), .pt_free_idx(pt_free_idx),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane),
`ifdef CFG_HAS_STG
		.fl_lmask(fl_lmask),
`endif
		.fl_data(fl_data), .fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr),
`ifdef CFG_HAS_STG
		.fl_pw_wmask(fl_pw_wmask),
`endif
		.fl_pw_data(fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.eds_req_valid(eds_req_valid), .eds_req_ready(eds_req_ready),
		.eds_req_xy(eds_req_xy), .eds_req_smask(eds_req_smask), .eds_req_sdepth(eds_req_sdepth),
		.eds_req_front(eds_req_front), .eds_req_layer(eds_req_layer),
		.eds_rsp_valid(eds_rsp_valid), .eds_rsp_smask(eds_rsp_smask),
		.dx_valid(dx_valid), .dx_ready(dx_ready), .dx_seq(dx_seq), .dx_xy(dx_xy),
		.dx_mask(dx_mask), .dx_depth(dx_depth), .dx_last(dx_last),
		.ord_valid(ord_valid), .ord_seq(ord_seq)
	);

	assign busy = front_busy || |stage_busy;
	assign fsm = {stage_busy, clip_busy};
endmodule

`default_nettype wire
