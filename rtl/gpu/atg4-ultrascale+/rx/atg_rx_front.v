/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_front: The first half of the rasterizer: takes primitives, reads
 * their vertices from the PT and clips them.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_front #(
	parameter ENABLE_CPOLY = 1,
	parameter ENABLE_MULTIVIEWPORT = 0,
	parameter MAX_FB_LAYERS = 1
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire raw_kick,
	input wire sess_abort,
	output wire busy,	/* a primitive waits or the clip works */
	output wire clip_busy,	/* the clip alone, for STATUS */
	/* Primitives */
	input wire prim_valid,
	output wire prim_ready,
	input wire [25:0] prim_vtx,
	input wire [2:0] prim_free,
	input wire prim_last,
`ifdef CFG_HAS_GPC
	input wire prim_is_end,
`endif
	input wire [31:0] prim_id,
	/* The PT, shared with the back half, which goes first */
	output wire pt_rd,
	output wire [7:0] pt_idx,
	output wire [6:0] pt_word,
	input wire [31:0] pt_rdata,
	input wire pt_busy,	/* the back half reads */
	output wire pt_active,	/* this half reads */
	/* Clipped triangles to the back half */
	output wire cl_valid,
	input wire cl_ready,
	output wire [701:0] cl_tri,
	output wire [31:0] cl_prim_id,
	output wire [31:0] cl_layer,
	output wire [31:0] cl_vp_idx,
	output wire [3:0] cl_sel_vp,
	output wire [3:0] cl_sel_sc,
`ifdef CFG_HAS_GPC
	output wire cl_end_mark,
`endif
	output wire cl_last
);
`ifdef CFG_HAS_GPC
	wire [30:0] prim_in_data = {prim_is_end, prim_last, prim_free, prim_vtx};
	wire prim_pipe_valid, prim_pipe_ready;
	wire [30:0] prim_pipe_data;

	wire prim_pipe_valid_lo, prim_pipe_valid_hi, prim_pipe_valid_id;
	wire prim_pipe_ready_lo, prim_pipe_ready_hi, prim_pipe_ready_id;
	wire [14:0] prim_pipe_data_lo;
	wire [15:0] prim_pipe_data_hi;
`else
	wire [29:0] prim_in_data = {prim_last, prim_free, prim_vtx};
	wire prim_pipe_valid, prim_pipe_ready;
	wire [29:0] prim_pipe_data;

	wire prim_pipe_valid_lo, prim_pipe_valid_hi, prim_pipe_valid_id;
	wire prim_pipe_ready_lo, prim_pipe_ready_hi, prim_pipe_ready_id;
	wire [14:0] prim_pipe_data_lo, prim_pipe_data_hi;
`endif
	wire [31:0] prim_pipe_id;
	wire prim_skid_in_valid = prim_valid && !sess_abort;
	wire prim_skid_out_ready = sess_abort ? 1'b1 : prim_pipe_ready;

	atg_rx_skid #(.W(15)) u_prim_skid_lo (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(prim_skid_in_valid),
		.in_ready(prim_pipe_ready_lo),
		.in_data(prim_in_data[14:0]),
		.out_valid(prim_pipe_valid_lo),
		.out_ready(prim_skid_out_ready),
		.out_data(prim_pipe_data_lo)
	);

`ifdef CFG_HAS_GPC
	atg_rx_skid #(.W(16)) u_prim_skid_hi (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(prim_skid_in_valid),
		.in_ready(prim_pipe_ready_hi),
		.in_data(prim_in_data[30:15]),
		.out_valid(prim_pipe_valid_hi),
		.out_ready(prim_skid_out_ready),
		.out_data(prim_pipe_data_hi)
	);
`else
	atg_rx_skid #(.W(15)) u_prim_skid_hi (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(prim_skid_in_valid),
		.in_ready(prim_pipe_ready_hi),
		.in_data(prim_in_data[29:15]),
		.out_valid(prim_pipe_valid_hi),
		.out_ready(prim_skid_out_ready),
		.out_data(prim_pipe_data_hi)
	);
`endif

	atg_rx_skid #(.W(32)) u_prim_skid_id (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(prim_skid_in_valid),
		.in_ready(prim_pipe_ready_id),
		.in_data(prim_id),
		.out_valid(prim_pipe_valid_id),
		.out_ready(prim_skid_out_ready),
		.out_data(prim_pipe_id)
	);

	assign prim_ready = prim_pipe_ready_lo && !sess_abort;
	assign prim_pipe_valid = prim_pipe_valid_lo;
	assign prim_pipe_data = {prim_pipe_data_hi, prim_pipe_data_lo};
	wire unused_skid = prim_pipe_ready_hi ^ prim_pipe_valid_hi ^ prim_pipe_ready_id ^ prim_pipe_valid_id;

	wire prim_c_valid = prim_pipe_valid && !sess_abort;
	wire prim_c_ready;
	assign prim_pipe_ready = prim_c_ready;
	wire [25:0] prim_c_vtx = prim_pipe_data[25:0];
	wire [2:0]  prim_c_free = prim_pipe_data[28:26];
	wire        prim_c_last = prim_pipe_data[29];
`ifdef CFG_HAS_GPC
	wire        prim_c_is_end = prim_pipe_data[30];
`endif
	wire [31:0] prim_c_id = prim_pipe_id;

`ifdef SYNTH_KINTEX7
	wire clip_st_we, raw_kick_clip;
	wire [8:0] clip_st_idx;
	wire [31:0] clip_st_wdata;
	LUT1 #(.INIT(2'h2)) u_swe_c  (.I0(st_we),    .O(clip_st_we));
	LUT1 #(.INIT(2'h2)) u_rk_c   (.I0(raw_kick), .O(raw_kick_clip));
	genvar g_stb;
	generate
	for (g_stb = 0; g_stb < 9; g_stb = g_stb + 1) begin : g_stidx_buf
		LUT1 #(.INIT(2'h2)) u_sic  (.I0(st_idx[g_stb]), .O(clip_st_idx[g_stb]));
	end
	for (g_stb = 0; g_stb < 32; g_stb = g_stb + 1) begin : g_stwdata_buf
		LUT1 #(.INIT(2'h2)) u_swc  (.I0(st_wdata[g_stb]), .O(clip_st_wdata[g_stb]));
	end
	endgenerate
`else
	wire clip_st_we = st_we, raw_kick_clip = raw_kick;
	wire [8:0] clip_st_idx = st_idx;
	wire [31:0] clip_st_wdata = st_wdata;
`endif
	wire rst_n_clip = rst_n;

	atg_rx_clip #(
		.ENABLE_CPOLY(ENABLE_CPOLY),
		.ENABLE_MULTIVIEWPORT(ENABLE_MULTIVIEWPORT),
		.MAX_FB_LAYERS(MAX_FB_LAYERS)
	) clip (
		.clk(clk), .rst_n(rst_n_clip), .st_we(clip_st_we), .st_idx(clip_st_idx), .st_wdata(clip_st_wdata),
		.raw_kick(raw_kick_clip), .sess_abort(sess_abort),
		.prim_valid(prim_c_valid), .prim_ready(prim_c_ready), .prim_vtx(prim_c_vtx),
		.prim_free(prim_c_free), .prim_last(prim_c_last),
`ifdef CFG_HAS_GPC
		.prim_is_end(prim_c_is_end), .cl_end_mark(cl_end_mark),
`endif
		.prim_id(prim_c_id),
		.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(pt_rdata),
		.pt_busy(pt_busy),
		.pt_active(pt_active),
		.cl_valid(cl_valid), .cl_ready(cl_ready), .cl_tri(cl_tri), .cl_prim_id(cl_prim_id),
		.cl_layer(cl_layer), .cl_vp_idx(cl_vp_idx), .cl_sel_vp(cl_sel_vp), .cl_sel_sc(cl_sel_sc),
		.cl_last(cl_last),
		.busy(clip_busy)
	);

	assign busy = prim_pipe_valid || clip_busy;
endmodule

`default_nettype wire
