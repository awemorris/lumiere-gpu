/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_back: The second half of the rasterizer: setup, quad scan,
 * fragment warps or direct quads, and the sequence numbers for the ROP.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_back #(
	parameter HAS_SU = 1,	/* Fragment warps to an SU (0: DEBUG_COLOR quads to the ROP) */
	parameter HAS_SETUP = 1,	/* 1: instantiate atg_rx_setup; 0: take setup triangles directly (Type C) */
	parameter SLOT_W = 5,
	parameter ENABLE_MSAA = 0,
	parameter MSAA_SAMPLES = 1,
	parameter ENABLE_EARLY_Z = 0,
	parameter COARSE_SCAN = 0,
	parameter ENABLE_MULTIVIEWPORT = 0,
`ifdef CFG_HAS_STG
	parameter NPHYS = 4,
	parameter BEAT_W = NPHYS * 32,
`endif
`ifdef CFG_HAS_GPC
	parameter NGPC = 1,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter [GPC_W-1:0] GPC_ID = {GPC_W{1'b0}},
`endif
	parameter ENABLE_EARLY_DS = 1
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire sess_abort,
	output wire [2:0] stage_busy,	/* {frag, scan, setup} */
	/* Clipped triangles from the front half (HAS_SETUP != 0) */
	input wire cl_valid,
	output wire cl_ready,
	input wire [701:0] cl_tri,
	input wire [31:0] cl_prim_id,
	input wire [31:0] cl_layer,
	input wire [31:0] cl_vp_idx,
	input wire [3:0] cl_sel_vp,
	input wire [3:0] cl_sel_sc,
	input wire cl_last,
	/* Setup triangles from atg_prim_slots (HAS_SETUP == 0) */
	input wire in_sp_valid,
	output wire in_sp_ready,
	input wire [767:0] in_sp_tri,
	input wire [31:0] in_sp_prim_id,
	input wire [31:0] in_sp_layer,
	input wire [31:0] in_sp_vp_idx,
	input wire in_sp_last,
	input wire [SLOT_W-1:0] in_sp_slot_id,
	/* Slot read / free (HAS_SETUP == 0, Type C) */
	output wire slot_rd,
	output wire [SLOT_W-1:0] slot_id,
	output wire [1:0] slot_vtx,
	output wire [6:0] slot_word,
	input wire [127:0] slot_rdata_w,
	output wire slot_free,
	output wire [SLOT_W-1:0] slot_free_id,
	/* Mesh Stream (from atg_su_exp_mesh) */
	input wire mesh_valid,
	output wire mesh_ready,
	input wire [701:0] mesh_tri,
	input wire mesh_last,
	input wire [15:0] mesh_id,
	/* The PT, shared with the front half; this half goes first */
	output wire pt_rd,
	output wire [7:0] pt_idx,
	output wire [6:0] pt_word,
	input wire [31:0] pt_rdata,
`ifdef CFG_HAS_STG
	input wire [BEAT_W-1:0] pt_rdata_w,
`endif
	output wire pt_busy,	/* this half reads */
	input wire front_pt_active,	/* the front half reads */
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
	output wire [15:0] ord_seq
);
	wire [31:0] sp_prim_id;
	wire [31:0] sp_layer;
	wire [31:0] sp_vp_idx;
	wire sp_valid, sp_ready, sp_last;
	wire sp_valid_scan = sp_valid;
	wire sp_valid_frag = sp_valid;
	wire [767:0] sp_tri;
	wire s_sq_req, f_sq_req, sq_req;
	wire [15:0] sq_seq;
	wire setup_busy, scan_busy, frag_busy;
	wire fq_valid, fq_ready, fq_end;
	wire fq_ready_scan = fq_ready;
	wire [31:0] fq_xy;
	wire [15:0] fq_scov;
	wire [3:0] fq_ccov;

	/* Sequence numbers: the scan's (direct quads) and the warps' never overlap. */
	assign sq_req = s_sq_req || f_sq_req;

	wire rst_sync = !rst_n;

	reg r_fl_pw_we;
	reg [11:0] r_fl_pw_addr;
`ifdef CFG_HAS_STG
	reg [3:0] r_fl_pw_wmask;
	reg [127:0] r_fl_pw_data;
`else
	reg [31:0] r_fl_pw_data;
`endif

	wire w_fl_pw_we;
	wire [11:0] w_fl_pw_addr;
`ifdef CFG_HAS_STG
	wire [3:0] w_fl_pw_wmask;
	wire [127:0] w_fl_pw_data;
`else
	wire [31:0] w_fl_pw_data;
`endif

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_fl_pw_we <= 1'b0;
			r_fl_pw_addr <= 12'd0;
`ifdef CFG_HAS_STG
			r_fl_pw_wmask <= 4'd0;
			r_fl_pw_data <= 128'd0;
`else
			r_fl_pw_data <= 32'd0;
`endif
		end else if (sess_abort) begin
			r_fl_pw_we <= 1'b0;
		end else begin
			r_fl_pw_we <= w_fl_pw_we;
			r_fl_pw_addr <= w_fl_pw_addr;
`ifdef CFG_HAS_STG
			r_fl_pw_wmask <= w_fl_pw_wmask;
`endif
			r_fl_pw_data <= w_fl_pw_data;
		end
	end

	assign fl_pw_we = r_fl_pw_we;
	assign fl_pw_addr = r_fl_pw_addr;
`ifdef CFG_HAS_STG
	assign fl_pw_wmask = r_fl_pw_wmask;
`endif
	assign fl_pw_data = r_fl_pw_data;

`ifdef SYNTH_KINTEX7
	wire setup_st_we, scan_st_we, frag_st_we;
	wire [8:0] setup_st_idx, scan_st_idx, frag_st_idx;
	wire [31:0] setup_st_wdata, scan_st_wdata, frag_st_wdata;
	LUT1 #(.INIT(2'h2)) u_swe_su (.I0(st_we),    .O(setup_st_we));
	LUT1 #(.INIT(2'h2)) u_swe_sc (.I0(st_we),    .O(scan_st_we));
	LUT1 #(.INIT(2'h2)) u_swe_fg (.I0(st_we),    .O(frag_st_we));
	genvar g_stb;
	generate
	for (g_stb = 0; g_stb < 9; g_stb = g_stb + 1) begin : g_stidx_buf
		LUT1 #(.INIT(2'h2)) u_sisu (.I0(st_idx[g_stb]), .O(setup_st_idx[g_stb]));
		LUT1 #(.INIT(2'h2)) u_sisc (.I0(st_idx[g_stb]), .O(scan_st_idx[g_stb]));
		LUT1 #(.INIT(2'h2)) u_sifg (.I0(st_idx[g_stb]), .O(frag_st_idx[g_stb]));
	end
	for (g_stb = 0; g_stb < 32; g_stb = g_stb + 1) begin : g_stwdata_buf
		LUT1 #(.INIT(2'h2)) u_swsu (.I0(st_wdata[g_stb]), .O(setup_st_wdata[g_stb]));
		LUT1 #(.INIT(2'h2)) u_swsc (.I0(st_wdata[g_stb]), .O(scan_st_wdata[g_stb]));
		LUT1 #(.INIT(2'h2)) u_swfg (.I0(st_wdata[g_stb]), .O(frag_st_wdata[g_stb]));
	end
	endgenerate
`else
	wire setup_st_we = st_we, scan_st_we = st_we, frag_st_we = st_we;
	wire [8:0] setup_st_idx = st_idx, scan_st_idx = st_idx, frag_st_idx = st_idx;
	wire [31:0] setup_st_wdata = st_wdata, scan_st_wdata = st_wdata, frag_st_wdata = st_wdata;
`endif
	wire cl_valid_setup = cl_valid;
	wire dx_ready_scan = dx_ready;
	wire rst_n_setup = rst_n, rst_n_scan = rst_n, rst_n_frag = rst_n, rst_n_order = rst_n;

	generate
	if (HAS_SETUP != 0) begin : g_setup
		wire [2:0] rx_prim_type;
		wire [15:0] rx_line_width, rx_point_size;
		wire [3:0] rx_viewport_idx;

		atg_rx_setup #(
			.ENABLE_MULTIVIEWPORT(ENABLE_MULTIVIEWPORT)
		) setup (
			.clk(clk), .rst_n(rst_n_setup), .st_we(setup_st_we), .st_idx(setup_st_idx), .st_wdata(setup_st_wdata),
			.sess_abort(sess_abort),
			.cl_valid(cl_valid_setup), .cl_ready(cl_ready), .cl_tri(cl_tri), .cl_prim_id(cl_prim_id),
			.cl_layer(cl_layer), .cl_vp_idx(cl_vp_idx), .cl_sel_vp(cl_sel_vp), .cl_sel_sc(cl_sel_sc),
			.cl_last(cl_last),
			.mesh_valid(mesh_valid), .mesh_ready(mesh_ready), .mesh_tri(mesh_tri),
			.mesh_last(mesh_last), .mesh_id(mesh_id),
			.sp_valid(sp_valid), .sp_ready(sp_ready), .sp_tri(sp_tri), .sp_prim_id(sp_prim_id),
			.sp_layer(sp_layer), .sp_vp_idx(sp_vp_idx), .sp_last(sp_last),
			.busy(setup_busy),
			.prim_type(rx_prim_type),
			.cur_line_width(rx_line_width),
			.cur_point_size(rx_point_size),
			.cur_viewport_idx(rx_viewport_idx)
		);
		wire unused_setup_ok = &{1'b0, rx_prim_type, rx_line_width, rx_point_size, rx_viewport_idx};
		assign in_sp_ready = 1'b0;
	end else begin : g_no_setup
		assign sp_valid    = in_sp_valid;
		assign in_sp_ready = sp_ready;
		assign sp_tri      = in_sp_tri;
		assign sp_prim_id  = in_sp_prim_id;
		assign sp_layer    = in_sp_layer;
		assign sp_vp_idx   = in_sp_vp_idx;
		assign sp_last     = in_sp_last;
		assign setup_busy  = 1'b0;
		assign cl_ready    = 1'b0;
		assign mesh_ready  = 1'b0;
		wire unused_no_setup = &{1'b0, cl_valid_setup, cl_tri, cl_prim_id, cl_layer, cl_vp_idx, cl_sel_vp, cl_sel_sc, cl_last,
			mesh_valid, mesh_tri, mesh_last, mesh_id, setup_st_we, setup_st_idx, setup_st_wdata, rst_n_setup};
	end
	endgenerate

	reg [SLOT_W-1:0] cur_slot_id;
	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync)
			cur_slot_id <= {SLOT_W{1'b0}};
		else if (in_sp_valid && in_sp_ready)
			cur_slot_id <= in_sp_slot_id;
	end
	wire f_pt_rd_w;
	wire [7:0] f_pt_idx_w;
	wire [1:0] f_pt_vtx_w;
	wire [6:0] f_pt_word_w;
	wire scan_slot_done;
	assign pt_rd   = (HAS_SETUP != 0) ? f_pt_rd_w : 1'b0;
	assign pt_idx  = f_pt_idx_w;
	assign pt_word = f_pt_word_w;
	assign slot_rd   = (HAS_SETUP == 0) ? f_pt_rd_w : 1'b0;
	assign slot_id   = cur_slot_id;
	assign slot_vtx  = f_pt_vtx_w;
	assign slot_word = f_pt_word_w;
	assign slot_free = (HAS_SETUP == 0) ? scan_slot_done : 1'b0;
	assign slot_free_id = cur_slot_id;

	atg_rx_scan #(
		.HAS_SU(HAS_SU),
		.HAS_SETUP(HAS_SETUP),
		.ENABLE_MSAA(ENABLE_MSAA),
		.MSAA_SAMPLES(MSAA_SAMPLES),
		.ENABLE_EARLY_Z(ENABLE_EARLY_Z),
`ifdef CFG_HAS_GPC
		.NGPC(NGPC),
		.GPC_W(GPC_W),
		.GPC_ID(GPC_ID),
`endif
		.COARSE_SCAN(COARSE_SCAN)
	) scan (
		.clk(clk), .rst_n(rst_n_scan), .st_we(scan_st_we), .st_idx(scan_st_idx), .st_wdata(scan_st_wdata),
		.sess_abort(sess_abort),
		.sp_valid(sp_valid_scan), .sp_ready(sp_ready), .sp_tri(sp_tri), .sp_last(sp_last),
		.pt_free(pt_free), .pt_free_idx(pt_free_idx), .slot_done(scan_slot_done),
		.fq_valid(fq_valid), .fq_ready(fq_ready_scan), .fq_xy(fq_xy), .fq_scov(fq_scov), .fq_ccov(fq_ccov),
		.fq_end(fq_end), .f_busy(frag_busy),
		.dx_valid(dx_valid), .dx_ready(dx_ready_scan), .dx_seq(dx_seq), .dx_xy(dx_xy),
		.dx_mask(dx_mask), .dx_depth(dx_depth), .dx_last(dx_last),
		.sq_req(s_sq_req), .sq_seq(sq_seq), .busy(scan_busy)
	);

`ifdef CFG_HAS_STG
	/* verilator lint_off WIDTHEXPAND */
	wire [BEAT_W-1:0] slot_rdata_ext = slot_rdata_w;
	/* verilator lint_on WIDTHEXPAND */
`endif
	atg_rx_frag #(
		.ENABLE_MSAA(ENABLE_MSAA),
`ifdef CFG_HAS_STG
		.NPHYS(NPHYS),
		.BEAT_W(BEAT_W),
`endif
		.ENABLE_EARLY_DS(ENABLE_EARLY_DS)
	) frag (
		.clk(clk), .rst_n(rst_n_frag), .st_we(frag_st_we), .st_idx(frag_st_idx), .st_wdata(frag_st_wdata),
		.sess_abort(sess_abort),
		.t_load(sp_valid_frag && sp_ready), .t_tri(sp_tri), .t_prim_id(sp_prim_id),
		.t_layer(sp_layer), .t_vp_idx(sp_vp_idx),
		.fq_valid(fq_valid), .fq_ready(fq_ready), .fq_xy(fq_xy), .fq_scov(fq_scov), .fq_ccov(fq_ccov),
		.fq_end(fq_end), .busy(frag_busy),
		.pt_rd(f_pt_rd_w), .pt_idx(f_pt_idx_w), .pt_vtx(f_pt_vtx_w), .pt_word(f_pt_word_w), .pt_rdata(pt_rdata),
`ifdef CFG_HAS_STG
		.pt_rdata_w((HAS_SETUP == 0) ? slot_rdata_ext : pt_rdata_w),
`endif
		.pt_busy(pt_busy),
		.c_pt_busy(front_pt_active),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane),
`ifdef CFG_HAS_STG
		.fl_lmask(fl_lmask),
`endif
		.fl_data(fl_data), .fl_pw_we(w_fl_pw_we), .fl_pw_addr(w_fl_pw_addr),
`ifdef CFG_HAS_STG
		.fl_pw_wmask(w_fl_pw_wmask),
`endif
		.fl_pw_data(w_fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.eds_req_valid(eds_req_valid), .eds_req_ready(eds_req_ready),
		.eds_req_xy(eds_req_xy), .eds_req_smask(eds_req_smask), .eds_req_sdepth(eds_req_sdepth),
		.eds_req_front(eds_req_front), .eds_req_layer(eds_req_layer),
		.eds_rsp_valid(eds_rsp_valid), .eds_rsp_smask(eds_rsp_smask),
		.sq_req(f_sq_req), .sq_seq(sq_seq)
	);

	atg_rx_order order (
		.clk(clk), .rst_n(rst_n_order), .sq_req(sq_req), .sq_seq(sq_seq),
		.ord_valid(ord_valid), .ord_seq(ord_seq)
	);

	assign stage_busy = {frag_busy, scan_busy, setup_busy};

	wire unused_ok = &{1'b0, 1'b0};
endmodule

`default_nettype wire
