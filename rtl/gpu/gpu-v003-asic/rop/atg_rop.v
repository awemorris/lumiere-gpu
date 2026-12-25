/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop: The ROP / buffer writer (design §2.3, §3.8): primitive-order
 * retirement, depth/stencil, blend, write-back; one MC client (depth and
 * colour behind am_amb_mux).
 *
 * Wiring of its children (atg_rop_order → atg_rop_ms → atg_rop_ds →
 * atg_rop_wb with atg_rop_blend, atg_rop_occ); the SU's quads come as one
 * beat per colour attachment (CAPS[30]), and the occlusion counter takes
 * the samples of each quad's first beat after atg_rop_ds; see
 * spec/gpu/rop/atg_rop.md.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

`ifndef CFG_ROP_MRT_COUNT
`define CFG_ROP_MRT_COUNT 8
`endif

`ifdef CFG_ENABLE_MSAA
`define ATG_DEFAULT_ENABLE_MSAA (`CFG_ENABLE_MSAA != 0)
`else
`define ATG_DEFAULT_ENABLE_MSAA 1
`endif

`ifdef CFG_FMT_ENABLE_DEPTH32F
`define ATG_DEFAULT_ENABLE_DEPTH32F (`CFG_FMT_ENABLE_DEPTH32F != 0)
`else
`define ATG_DEFAULT_ENABLE_DEPTH32F 1
`endif

`ifdef CFG_FMT_ENABLE_DEPTH24_S8
`define ATG_DEFAULT_ENABLE_DEPTH24_S8 (`CFG_FMT_ENABLE_DEPTH24_S8 != 0)
`else
`define ATG_DEFAULT_ENABLE_DEPTH24_S8 1
`endif

`ifdef CFG_FMT_ENABLE_DEPTH16
`define ATG_DEFAULT_ENABLE_DEPTH16 (`CFG_FMT_ENABLE_DEPTH16 != 0)
`else
`define ATG_DEFAULT_ENABLE_DEPTH16 1
`endif

`ifdef CFG_ROP_ENABLE_FBLEND
`define ATG_DEFAULT_ENABLE_FBLEND (`CFG_ROP_ENABLE_FBLEND != 0)
`else
`define ATG_DEFAULT_ENABLE_FBLEND 1
`endif

`ifdef CFG_ROP_ENABLE_PACK
`define ATG_DEFAULT_ENABLE_PACK (`CFG_ROP_ENABLE_PACK != 0)
`else
`define ATG_DEFAULT_ENABLE_PACK 1
`endif

module atg_rop #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter STENCIL = 0,	/* ROP_STENCIL */
	parameter MRT_COUNT = `CFG_ROP_MRT_COUNT,
	parameter MAX_FB_LAYERS = 1,
	parameter ENABLE_DEPTH_BOUNDS = 0,
	parameter ENABLE_EARLY_DS = 1,
	parameter ENABLE_MSAA = `ATG_DEFAULT_ENABLE_MSAA,
	parameter ENABLE_DEPTH32F = `ATG_DEFAULT_ENABLE_DEPTH32F,
	parameter ENABLE_DEPTH24_S8 = `ATG_DEFAULT_ENABLE_DEPTH24_S8,
	parameter ENABLE_DEPTH16 = `ATG_DEFAULT_ENABLE_DEPTH16,
	parameter ENABLE_FBLEND = `ATG_DEFAULT_ENABLE_FBLEND,
	parameter ENABLE_PACK = `ATG_DEFAULT_ENABLE_PACK
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	output wire busy,
	output wire [3:0] fsm,
	/* Fragment output of SU 0 (atg_su ex_*) */
	input wire ex_valid,
	output wire ex_ready,
	input wire [15:0] ex_seq,
	input wire [31:0] ex_xy,
	input wire [3:0] ex_mask,
	input wire [511:0] ex_color,
	input wire [511:0] ex_color1,
	input wire ex_has_src1,
	input wire [127:0] ex_depth,
	input wire ex_last,
	output wire [15:0] ex_next,
	input wire [166:0] ex_aux,	/* {layer[11:0], rt[2:0], qlast, qfirst, nocol, front, d_s, zexp, smask} (atg_su_exp) */
	/* Direct fragments to the ROP (no SU: DEBUG_COLOR) */
	input wire dx_valid,
	output wire dx_ready,
	input wire [15:0] dx_seq,
	input wire [31:0] dx_xy,
	input wire [3:0] dx_mask,
	input wire [127:0] dx_depth,
	input wire dx_last,
	/* Issued sequence numbers (atg_rx ord_*) */
	input wire ord_valid,
	input wire [15:0] ord_seq,
	/* Early-DS request/response (from/to atg_rx_frag) */
	input wire eds_req_valid,
	output wire eds_req_ready,
	input wire [31:0] eds_req_xy,
	input wire [15:0] eds_req_smask,
	input wire [511:0] eds_req_sdepth,
	input wire eds_req_front,
	input wire [11:0] eds_req_layer,
	output wire eds_rsp_valid,
	output wire [15:0] eds_rsp_smask,
	/* The occlusion counter (atg_rop_occ; atg_cp_seq's QUERY) */
	output wire [39:0] occ_count,
	input wire occ_clear,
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
	input wire rsp_error
);
	wire q_valid, q_ready, q_dbg;
	wire [31:0] q_xy;
	wire [3:0] q_mask;
	wire [511:0] q_color, q_color1;
	wire [127:0] q_depth;
	wire [166:0] q_aux;
	wire [4:0] m_beat, d_beat;
	wire [11:0] m_layer, d_layer;
	wire d_occ_skip;
	wire m_valid, m_ready, m_dbg, m_front, ms_busy;
	wire [31:0] m_xy;
	wire [15:0] m_smask;
	wire [511:0] m_color, m_color1, m_sdepth;
	wire d_valid, d_ready, wb_d_skid_ready;
	wire [31:0] d_xy;
	wire [15:0] d_smask;
	wire [511:0] d_color, d_color1, b_src1_skid;
	wire b_valid, b_rvalid;
	wire [511:0] b_src, b_src1;
	wire [127:0] b_dst, b_pix;
	wire [3:0] b_mask;
	wire [2:0] b_rt;
	wire order_busy, ds_busy, wb_busy;
	wire ds_req_valid, ds_req_ready, ds_req_write, ds_rsp_valid, ds_rsp_write, ds_rsp_error;
	wire [ADDR_W-LINE_SHIFT-1:0] ds_req_line;
	wire [LINE_BYTES-1:0] ds_req_be;
	wire [LINE_BYTES*8-1:0] ds_req_wdata, ds_rsp_rdata;
	wire [7:0] ds_req_tag, ds_rsp_tag;
	wire wb_req_valid, wb_req_ready, wb_req_write, wb_rsp_valid, wb_rsp_write, wb_rsp_error;
	wire [ADDR_W-LINE_SHIFT-1:0] wb_req_line;
	wire [LINE_BYTES-1:0] wb_req_be;
	wire [LINE_BYTES*8-1:0] wb_req_wdata, wb_rsp_rdata;
	wire [7:0] wb_req_tag, wb_rsp_tag;
	wire rst_n_net = rst_n;

	localparam ROP_SLA_W = ADDR_W - LINE_SHIFT;
	localparam ROP_SLB = LINE_BYTES * 8;
	wire rmux_req_valid, rmux_req_ready, rmux_req_write;
	wire [ROP_SLA_W-1:0] rmux_req_line;
	wire [LINE_BYTES-1:0] rmux_req_be;
	wire [ROP_SLB-1:0] rmux_req_wdata;
	wire [7:0] rmux_req_tag;
	wire [1:0] rmux_rsp_valid_v;
	am_amb_mux #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .N(2), .ID_W(1)) rmux (
		.clk(clk), .rst_n(rst_n),
		.i_req_valid({wb_req_valid, ds_req_valid}), .i_req_ready({wb_req_ready, ds_req_ready}),
		.i_req_write({wb_req_write, ds_req_write}), .i_req_line({wb_req_line, ds_req_line}),
		.i_req_be({wb_req_be, ds_req_be}), .i_req_wdata({wb_req_wdata, ds_req_wdata}),
		.i_req_tag({wb_req_tag, ds_req_tag}),
		.i_rsp_valid(rmux_rsp_valid_v), .i_rsp_write(ds_rsp_write), .i_rsp_tag(ds_rsp_tag),
		.i_rsp_rdata(ds_rsp_rdata), .i_rsp_error(ds_rsp_error),
		.o_req_valid(rmux_req_valid), .o_req_ready(rmux_req_ready), .o_req_write(rmux_req_write),
		.o_req_line(rmux_req_line), .o_req_be(rmux_req_be), .o_req_wdata(rmux_req_wdata), .o_req_tag(rmux_req_tag),
		.o_rsp_valid(rsp_valid), .o_rsp_write(rsp_write), .o_rsp_tag(rsp_tag),
		.o_rsp_rdata(rsp_rdata), .o_rsp_error(rsp_error)
	);
	atg_rop_skid #(.W(1 + ROP_SLA_W + LINE_BYTES + ROP_SLB + 8)) u_req_skid (
		.clk(clk), .rst_n(rst_n_net),
		.in_valid(rmux_req_valid), .in_ready(rmux_req_ready),
		.in_data({rmux_req_write, rmux_req_line, rmux_req_be, rmux_req_wdata, rmux_req_tag}),
		.out_valid(req_valid), .out_ready(req_ready),
		.out_data({req_write, req_line, req_be, req_wdata, req_tag})
	);
	assign ds_rsp_valid = rmux_rsp_valid_v[0];
	assign wb_rsp_valid = rmux_rsp_valid_v[1];
	assign wb_rsp_write = ds_rsp_write;
	assign wb_rsp_tag = ds_rsp_tag;
	assign wb_rsp_rdata = ds_rsp_rdata;
	assign wb_rsp_error = ds_rsp_error;

	wire ms_st_we = st_we, ds_st_we = st_we, occ_st_we = st_we, blend_st_we = st_we, wb_st_we = st_we;
	wire [8:0] ms_st_idx = st_idx, ds_st_idx = st_idx, occ_st_idx = st_idx, blend_st_idx = st_idx, wb_st_idx = st_idx;
	wire [31:0] ms_st_wdata = st_wdata, ds_st_wdata = st_wdata, occ_st_wdata = st_wdata, blend_st_wdata = st_wdata, wb_st_wdata = st_wdata;

	(* keep = "true", dont_touch = "true" *) reg [3:0] r_sa_rop;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) r_sa_rop <= 4'd0;
		else        r_sa_rop <= {4{sess_abort}};
	end

	atg_rop_order order (
		.clk(clk), .rst_n(rst_n_net), .sess_abort(sess_abort),
		.ex_valid(ex_valid), .ex_ready(ex_ready), .ex_seq(ex_seq), .ex_xy(ex_xy),
		.ex_mask(ex_mask), .ex_color(ex_color), .ex_color1(ex_color1), .ex_depth(ex_depth), .ex_last(ex_last),
		.ex_next(ex_next), .ex_aux(ex_aux),
		.dx_valid(dx_valid), .dx_ready(dx_ready), .dx_seq(dx_seq), .dx_xy(dx_xy),
		.dx_mask(dx_mask), .dx_depth(dx_depth), .dx_last(dx_last),
		.ord_valid(ord_valid), .ord_seq(ord_seq),
		.q_valid(q_valid), .q_ready(q_ready), .q_xy(q_xy), .q_mask(q_mask), .q_color(q_color),
		.q_color1(q_color1),
		.q_depth(q_depth), .q_dbg(q_dbg), .q_aux(q_aux), .busy(order_busy)
	);

	atg_rop_ms #(
		.ENABLE_MSAA(ENABLE_MSAA)
	) ms (
		.clk(clk), .rst_n(rst_n_net), .sess_abort(sess_abort),
		.st_we(ms_st_we), .st_idx(ms_st_idx), .st_wdata(ms_st_wdata),
		.i_valid(q_valid), .i_ready(q_ready), .i_xy(q_xy), .i_mask(q_mask), .i_color(q_color),
		.i_color1(q_color1),
		.i_depth(q_depth), .i_dbg(q_dbg), .i_aux(q_aux),
		.o_valid(m_valid), .o_ready(m_ready), .o_xy(m_xy), .o_smask(m_smask),
		.o_color(m_color), .o_color1(m_color1), .o_sdepth(m_sdepth), .o_dbg(m_dbg), .o_front(m_front),
		.o_beat(m_beat), .o_layer(m_layer),
		.busy(ms_busy)
	);

	atg_rop_ds #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .STENCIL(STENCIL),
		.MAX_FB_LAYERS(MAX_FB_LAYERS),
		.ENABLE_DEPTH_BOUNDS(ENABLE_DEPTH_BOUNDS),
		.ENABLE_EARLY_DS(ENABLE_EARLY_DS),
		.ENABLE_DEPTH32F(ENABLE_DEPTH32F),
		.ENABLE_DEPTH24_S8(ENABLE_DEPTH24_S8),
		.ENABLE_DEPTH16(ENABLE_DEPTH16)
	) ds (
		.clk(clk), .rst_n(rst_n_net), .sess_abort(sess_abort),
		.st_we(ds_st_we), .st_idx(ds_st_idx), .st_wdata(ds_st_wdata),
		.q_valid(m_valid), .q_ready(m_ready), .q_xy(m_xy), .q_smask(m_smask), .q_color(m_color),
		.q_color1(m_color1),
		.q_sdepth(m_sdepth), .q_dbg(m_dbg), .q_front(m_front), .q_beat(m_beat), .q_layer(m_layer),
		.eds_req_valid(eds_req_valid), .eds_req_ready(eds_req_ready),
		.eds_req_xy(eds_req_xy), .eds_req_smask(eds_req_smask),
		.eds_req_sdepth(eds_req_sdepth), .eds_req_front(eds_req_front), .eds_req_layer(eds_req_layer),
		.eds_rsp_valid(eds_rsp_valid), .eds_rsp_smask(eds_rsp_smask),
		.d_valid(d_valid), .d_ready(d_ready), .d_xy(d_xy), .d_smask(d_smask), .d_color(d_color),
		.d_color1(d_color1),
		.d_beat(d_beat), .d_layer(d_layer), .d_occ_skip(d_occ_skip), .busy(ds_busy),
		.req_valid(ds_req_valid), .req_ready(ds_req_ready), .req_write(ds_req_write), .req_line(ds_req_line), .req_be(ds_req_be), .req_wdata(ds_req_wdata), .req_tag(ds_req_tag), .rsp_valid(ds_rsp_valid), .rsp_write(ds_rsp_write), .rsp_tag(ds_rsp_tag), .rsp_rdata(ds_rsp_rdata), .rsp_error(ds_rsp_error)
	);

	/* The occlusion counter: the samples that pass atg_rop_ds, once per quad.
	 * Pure-LUT 16-bit popcount (0 CARRY4s, 3 LUT6 levels):
	 *   Stage 1: 4 x 4-bit popcount -> 3-bit each (1 LUT4 per bit)
	 *   Stage 2: 2 x (3-bit + 3-bit) -> 4-bit each (1 LUT6 per bit)
	 *   Stage 3: 4-bit + 4-bit -> 5-bit (2 LUTs)
	 */
	function [2:0] pop4_lut;
		input [3:0] x;
		begin
			case (x)
			4'b0000: pop4_lut = 3'd0;
			4'b0001, 4'b0010, 4'b0100, 4'b1000: pop4_lut = 3'd1;
			4'b0011, 4'b0101, 4'b0110, 4'b1001, 4'b1010, 4'b1100: pop4_lut = 3'd2;
			4'b0111, 4'b1011, 4'b1101, 4'b1110: pop4_lut = 3'd3;
			default: pop4_lut = 3'd4;
			endcase
		end
	endfunction

	wire occ_fire_eds = (ENABLE_EARLY_DS != 0) && eds_rsp_valid;
`ifdef MUT_OCC_BEAT
	wire occ_fire_late = d_valid && d_ready && !d_occ_skip;
`else
	wire occ_fire_late = d_valid && d_ready && d_beat[0] && !d_occ_skip;
`endif
	wire [15:0] occ_eds_m  = occ_fire_eds  ? eds_rsp_smask : 16'd0;
	wire [15:0] occ_late_m = occ_fire_late ? d_smask       : 16'd0;

	wire [3:0] eds_s01, eds_s23, late_s01, late_s23;
	wire [3:0] d_pop_co_unused;
	am_add #(.W(4)) u_add_epop01 (.a({1'b0, pop4_lut(occ_eds_m[3:0])}),   .b({1'b0, pop4_lut(occ_eds_m[7:4])}),   .ci(1'b0), .s(eds_s01),  .co(d_pop_co_unused[0]));
	am_add #(.W(4)) u_add_epop23 (.a({1'b0, pop4_lut(occ_eds_m[11:8])}),  .b({1'b0, pop4_lut(occ_eds_m[15:12])}), .ci(1'b0), .s(eds_s23),  .co(d_pop_co_unused[1]));
	am_add #(.W(4)) u_add_lpop01 (.a({1'b0, pop4_lut(occ_late_m[3:0])}),  .b({1'b0, pop4_lut(occ_late_m[7:4])}),  .ci(1'b0), .s(late_s01), .co(d_pop_co_unused[2]));
	am_add #(.W(4)) u_add_lpop23 (.a({1'b0, pop4_lut(occ_late_m[11:8])}), .b({1'b0, pop4_lut(occ_late_m[15:12])}),.ci(1'b0), .s(late_s23), .co(d_pop_co_unused[3]));

	reg occ_v0, occ_inc_v;
	reg [3:0] occ_ep01, occ_ep23, occ_lp01, occ_lp23;
	reg [4:0] occ_inc_n, occ_pend;
	wire [4:0] occ_esum, occ_lsum, occ_pend_ovf;
	wire [5:0] occ_both, occ_tot;
	wire [4:0] occ_sum_co_u;
	am_add #(.W(5)) u_add_epop16 (.a({1'b0, occ_ep01}), .b({1'b0, occ_ep23}), .ci(1'b0), .s(occ_esum), .co(occ_sum_co_u[0]));
	am_add #(.W(5)) u_add_lpop16 (.a({1'b0, occ_lp01}), .b({1'b0, occ_lp23}), .ci(1'b0), .s(occ_lsum), .co(occ_sum_co_u[1]));
	am_add #(.W(6)) u_add_both   (.a({1'b0, occ_esum}), .b({1'b0, occ_lsum}), .ci(1'b0), .s(occ_both), .co(occ_sum_co_u[2]));
	am_add #(.W(6)) u_add_tot    (.a(occ_both), .b({1'b0, occ_pend}), .ci(1'b0), .s(occ_tot), .co(occ_sum_co_u[3]));
	am_add #(.W(5)) u_add_ovf    (.a(occ_tot[4:0]), .b(5'd1), .ci(1'b0), .s(occ_pend_ovf), .co(occ_sum_co_u[4]));
	wire rop_pop_unused_ok = &{1'b0, d_pop_co_unused, occ_sum_co_u};
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			occ_v0 <= 1'b0;
			occ_ep01 <= 4'd0;
			occ_ep23 <= 4'd0;
			occ_lp01 <= 4'd0;
			occ_lp23 <= 4'd0;
			occ_inc_v <= 1'b0;
			occ_inc_n <= 5'd0;
			occ_pend <= 5'd0;
		end else if (r_sa_rop[0]) begin
			occ_v0 <= 1'b0;
			occ_ep01 <= 4'd0;
			occ_ep23 <= 4'd0;
			occ_lp01 <= 4'd0;
			occ_lp23 <= 4'd0;
			occ_inc_v <= 1'b0;
			occ_inc_n <= 5'd0;
			occ_pend <= 5'd0;
		end else begin
			occ_v0 <= occ_fire_eds || occ_fire_late;
			occ_ep01 <= eds_s01;
			occ_ep23 <= eds_s23;
			occ_lp01 <= late_s01;
			occ_lp23 <= late_s23;
			occ_inc_v <= occ_v0 || (occ_pend != 5'd0);
			if (occ_tot[5]) begin
				occ_inc_n <= 5'd31;
				occ_pend  <= occ_pend_ovf;
			end else begin
				occ_inc_n <= occ_tot[4:0];
				occ_pend  <= 5'd0;
			end
		end
	end

	atg_rop_occ occ (
		.clk(clk), .rst_n(rst_n_net), .st_we(occ_st_we), .st_idx(occ_st_idx), .st_wdata(occ_st_wdata),
		.inc_valid(occ_inc_v), .inc_n(occ_inc_n),
		.clear(occ_clear), .count(occ_count)
	);

	wire unused_d1_skid_rdy, unused_d1_skid_val;
	wire [41:0] wb_d_skid_rdy_vec;
	atg_rop_skid #(.W(512)) u_d1_skid (
		.clk(clk), .rst_n(rst_n_net),
		.in_valid(d_valid && !r_sa_rop[1]), .in_ready(unused_d1_skid_rdy), .in_data(d_color1),
		.out_valid(unused_d1_skid_val), .out_ready(wb_d_skid_rdy_vec[0]), .out_data(b_src1_skid)
	);

	reg [511:0] b_src1_s1;
	integer ibs1;
	always @(posedge clk) begin
		for (ibs1 = 0; ibs1 < 32; ibs1 = ibs1 + 1) begin
			if (wb_d_skid_rdy_vec[10 + ibs1])
				b_src1_s1[16 * ibs1 +: 16] <= b_src1_skid[16 * ibs1 +: 16];
		end
	end

	atg_rop_blend #(.MRT_COUNT(MRT_COUNT), .DST_LATE(1)) blend (
		.clk(clk), .rst_n(rst_n_net), .st_we(blend_st_we), .st_idx(blend_st_idx), .st_wdata(blend_st_wdata),
		.b_valid(b_valid), .b_src(b_src), .b_src1(b_src1), .b_has_src1(ex_has_src1),
		.b_dst(b_dst), .b_mask(b_mask), .b_rt(b_rt),
		.b_rvalid(b_rvalid), .b_pix(b_pix)
	);

	atg_rop_wb #(
		.ADDR_W(ADDR_W),
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.MRT_COUNT(MRT_COUNT),
		.MAX_FB_LAYERS(MAX_FB_LAYERS),
		.ENABLE_MSAA(ENABLE_MSAA),
		.ENABLE_FBLEND(ENABLE_FBLEND),
		.ENABLE_PACK(ENABLE_PACK)
	) wb (
		.clk(clk), .rst_n(rst_n_net), .sess_abort(sess_abort),
		.st_we(wb_st_we), .st_idx(wb_st_idx), .st_wdata(wb_st_wdata),
		.d_valid(d_valid), .d_ready(d_ready), .d_skid_ready(wb_d_skid_ready), .d_skid_ready_vec(wb_d_skid_rdy_vec), .d_xy(d_xy), .d_smask(d_smask), .d_color(d_color), .d_src1(b_src1_s1),
		.d_rt(d_beat[4:2]), .d_nocol(d_beat[1]), .d_layer(d_layer),
		.b_valid(b_valid), .b_src(b_src), .b_src1(b_src1),
		.b_dst(b_dst), .b_mask(b_mask), .b_rt(b_rt),
		.b_rvalid(b_rvalid), .b_pix(b_pix), .busy(wb_busy),
		.req_valid(wb_req_valid), .req_ready(wb_req_ready), .req_write(wb_req_write), .req_line(wb_req_line), .req_be(wb_req_be), .req_wdata(wb_req_wdata), .req_tag(wb_req_tag), .rsp_valid(wb_rsp_valid), .rsp_write(wb_rsp_write), .rsp_tag(wb_rsp_tag), .rsp_rdata(wb_rsp_rdata), .rsp_error(wb_rsp_error)
	);

	reg busy_r;
	wire busy_fast_a = ms_busy || ds_busy || wb_busy || (ex_valid && !r_sa_rop[2]);
	wire busy_fast_b = (dx_valid && !r_sa_rop[3]) || occ_v0 || occ_inc_v || ((ENABLE_EARLY_DS != 0) && eds_req_valid && !r_sa_rop[3]);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			busy_r <= 1'b0;
		else
			busy_r <= order_busy || busy_fast_a || busy_fast_b;
	end
	assign busy = busy_r;
	assign fsm = {wb_busy, ms_busy, ds_busy, order_busy};
endmodule

`default_nettype wire
