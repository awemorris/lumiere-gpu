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
	output wire pt_free,
	output wire [7:0] pt_free_idx,
	/* Fragment warps to the SU (atg_su fl_*) */
	output wire fl_req,
	input wire fl_gnt,
	output wire fl_we,
	output wire [5:0] fl_reg,
	output wire [4:0] fl_lane,
	output wire [31:0] fl_data,
	output wire fl_pw_we,
	output wire [11:0] fl_pw_addr,
	output wire [31:0] fl_pw_data,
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
	wire [31:0] cl_prim_id, sp_prim_id;
	wire [31:0] cl_layer, sp_layer;
	wire [31:0] cl_vp_idx, sp_vp_idx;
	wire [3:0] cl_sel_vp, cl_sel_sc;
	wire sp_valid, sp_ready, sp_last;
	wire sp_valid_scan = sp_valid;
	wire sp_valid_frag = sp_valid;
	wire [767:0] sp_tri;
	wire c_pt_rd, f_pt_rd, f_pt_busy, c_pt_busy;
	wire [7:0] c_pt_idx, f_pt_idx;
	wire [6:0] c_pt_word, f_pt_word;
	wire s_sq_req, f_sq_req, sq_req;
	wire [15:0] sq_seq;
	wire front_busy, clip_busy, setup_busy, scan_busy, frag_busy;
	wire fq_valid, fq_ready, fq_end;
	wire fq_ready_scan = fq_ready;
	wire [31:0] fq_xy;
	wire [15:0] fq_scov;
	wire [3:0] fq_ccov;

	/* One PT read port: atg_rx_frag's copy has priority, the clip waits while pt_busy. */
	assign pt_rd = c_pt_rd || f_pt_rd;
	assign pt_idx = f_pt_rd ? f_pt_idx : c_pt_idx;
	assign pt_word = f_pt_rd ? f_pt_word : c_pt_word;
	/* Sequence numbers: the scan's (direct quads) and the warps' never overlap. */
	assign sq_req = s_sq_req || f_sq_req;

	wire rst_sync = !rst_n;

	reg r_fl_pw_we;
	reg [11:0] r_fl_pw_addr;
	reg [31:0] r_fl_pw_data;

	wire w_fl_pw_we;
	wire [11:0] w_fl_pw_addr;
	wire [31:0] w_fl_pw_data;

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_fl_pw_we <= 1'b0;
			r_fl_pw_addr <= 12'd0;
			r_fl_pw_data <= 32'd0;
		end else if (sess_abort) begin
			r_fl_pw_we <= 1'b0;
		end else begin
			r_fl_pw_we <= w_fl_pw_we;
			r_fl_pw_addr <= w_fl_pw_addr;
			r_fl_pw_data <= w_fl_pw_data;
		end
	end

	assign fl_pw_we = r_fl_pw_we;
	assign fl_pw_addr = r_fl_pw_addr;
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

	atg_rx_front #(
		.ENABLE_CPOLY(ENABLE_CPOLY),
		.ENABLE_MULTIVIEWPORT(RX_MVP),
		.MAX_FB_LAYERS(MAX_FB_LAYERS)
	) front (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.raw_kick(raw_kick), .sess_abort(sess_abort),
		.busy(front_busy), .clip_busy(clip_busy),
		.prim_valid(prim_valid), .prim_ready(prim_ready), .prim_vtx(prim_vtx),
		.prim_free(prim_free), .prim_last(prim_last), .prim_id(prim_id),
		.pt_rd(c_pt_rd), .pt_idx(c_pt_idx), .pt_word(c_pt_word), .pt_rdata(pt_rdata),
		.pt_busy(f_pt_busy),
		.pt_active(c_pt_busy),
		.cl_valid(cl_valid), .cl_ready(cl_ready), .cl_tri(cl_tri), .cl_prim_id(cl_prim_id),
		.cl_layer(cl_layer), .cl_vp_idx(cl_vp_idx), .cl_sel_vp(cl_sel_vp), .cl_sel_sc(cl_sel_sc),
		.cl_last(cl_last)
	);

	wire [2:0] rx_prim_type;
	wire [15:0] rx_line_width, rx_point_size;
	wire [3:0] rx_viewport_idx;

	atg_rx_setup #(
		.ENABLE_MULTIVIEWPORT(RX_MVP)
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

	atg_rx_scan #(
		.HAS_SU(HAS_SU),
		.ENABLE_MSAA(ENABLE_MSAA),
		.MSAA_SAMPLES(MSAA_SAMPLES),
		.ENABLE_EARLY_Z(ENABLE_EARLY_Z),
		.COARSE_SCAN(COARSE_SCAN)
	) scan (
		.clk(clk), .rst_n(rst_n_scan), .st_we(scan_st_we), .st_idx(scan_st_idx), .st_wdata(scan_st_wdata),
		.sess_abort(sess_abort),
		.sp_valid(sp_valid_scan), .sp_ready(sp_ready), .sp_tri(sp_tri), .sp_last(sp_last),
		.pt_free(pt_free), .pt_free_idx(pt_free_idx),
		.fq_valid(fq_valid), .fq_ready(fq_ready_scan), .fq_xy(fq_xy), .fq_scov(fq_scov), .fq_ccov(fq_ccov),
		.fq_end(fq_end), .f_busy(frag_busy),
		.dx_valid(dx_valid), .dx_ready(dx_ready_scan), .dx_seq(dx_seq), .dx_xy(dx_xy),
		.dx_mask(dx_mask), .dx_depth(dx_depth), .dx_last(dx_last),
		.sq_req(s_sq_req), .sq_seq(sq_seq), .busy(scan_busy)
	);

	atg_rx_frag #(
		.ENABLE_MSAA(ENABLE_MSAA),
		.ENABLE_EARLY_DS(ENABLE_EARLY_DS)
	) frag (
		.clk(clk), .rst_n(rst_n_frag), .st_we(frag_st_we), .st_idx(frag_st_idx), .st_wdata(frag_st_wdata),
		.sess_abort(sess_abort),
		.t_load(sp_valid_frag && sp_ready), .t_tri(sp_tri), .t_prim_id(sp_prim_id),
		.t_layer(sp_layer), .t_vp_idx(sp_vp_idx),
		.fq_valid(fq_valid), .fq_ready(fq_ready), .fq_xy(fq_xy), .fq_scov(fq_scov), .fq_ccov(fq_ccov),
		.fq_end(fq_end), .busy(frag_busy),
		.pt_rd(f_pt_rd), .pt_idx(f_pt_idx), .pt_word(f_pt_word), .pt_rdata(pt_rdata),
		.pt_busy(f_pt_busy),
		.c_pt_busy(c_pt_busy),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane),
		.fl_data(fl_data), .fl_pw_we(w_fl_pw_we), .fl_pw_addr(w_fl_pw_addr), .fl_pw_data(w_fl_pw_data),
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

	assign busy = front_busy || setup_busy || scan_busy || frag_busy;
	assign fsm = {frag_busy, scan_busy, setup_busy, clip_busy};

	wire unused_ok = &{1'b0, rx_prim_type, rx_line_width, rx_point_size, rx_viewport_idx};
endmodule

`default_nettype wire
