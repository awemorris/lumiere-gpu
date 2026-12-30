/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_stg_fabric_tb;
	reg clk = 1'b0;
	always #5 clk = ~clk;

	localparam NSTC = 2;
	localparam NWARPS = 2;
	localparam WARP_W = 1;
	localparam GRP_W = 1;
	localparam NPHYS = 4;
	localparam BEAT_W = 32;
	localparam ADDR_W = 32;
	localparam LINE_BYTES = 32;
	localparam LINE_SHIFT = 5;
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam TAG_W = 12;

	reg rst_n;
	reg vl_req, vl_we, vl_go;
	wire vl_gnt, vl_avail;
	wire [WARP_W-1:0] vl_slot;
	wire [7:0] vl_ptbase;
	reg [5:0] vl_reg;
	reg [4:0] vl_lane;
	reg [BEAT_W-1:0] vl_data;
	reg [31:0] vl_mask;
	reg [7:0] vl_go_ptbase;

	reg fl_req, fl_we, fl_pw_we, fl_go;
	wire fl_gnt, fl_avail;
	wire [WARP_W-1:0] fl_slot;
	reg [5:0] fl_reg;
	reg [4:0] fl_lane;
	reg [BEAT_W-1:0] fl_data;
	reg [11:0] fl_pw_addr;
	reg [31:0] fl_pw_data, fl_mask;
	reg [95:0] fl_info;

	reg sess_abort, cs_kick, lc_kick, inval_l2;
	wire stg_busy;

	/* Chain wires [0..2] */
	wire [2:0] l1_valid, l1_we, l1_go;
	wire [1:0] l1_stc [0:2];
	wire [WARP_W-1:0] l1_slot [0:2];
	wire [5:0] l1_reg [0:2];
	wire [4:0] l1_lane [0:2];
	wire [BEAT_W-1:0] l1_data [0:2];
	wire [31:0] l1_mask [0:2];
	wire [7:0] l1_ptbase [0:2];

	wire [2:0] l2_valid, l2_we, l2_pw_we, l2_go;
	wire [1:0] l2_stc [0:2];
	wire [WARP_W-1:0] l2_slot [0:2];
	wire [5:0] l2_reg [0:2];
	wire [4:0] l2_lane [0:2];
	wire [BEAT_W-1:0] l2_data [0:2];
	wire [11:0] l2_pw_addr [0:2];
	wire [31:0] l2_pw_data [0:2];
	wire [31:0] l2_mask [0:2];
	wire [95:0] l2_info [0:2];

	wire [2:0] l3_valid, l3_ready, l3_end;
	wire [2:0] l3_blk [0:2];
	wire [GRP_W-1:0] l3_grp [0:2];
	wire [6:0] l3_word [0:2];
	wire [NPHYS-1:0] l3_mask [0:2];
	wire [NPHYS*32-1:0] l3_data [0:2];

	wire [2:0] l4_valid, l4_ready, l4_has_src1, l4_last;
	wire [15:0] l4_seq [0:2];
	wire [31:0] l4_xy [0:2];
	wire [3:0] l4_mask [0:2];
	wire [511:0] l4_color [0:2];
	wire [511:0] l4_color1 [0:2];
	wire [127:0] l4_depth [0:2];
	wire [166:0] l4_aux [0:2];

	wire [2:0] l5_valid, l5_ready, l5_write, l5_insn;
	wire [LA_W-1:0] l5_line [0:2];
	wire [LINE_BYTES-1:0] l5_be [0:2];
	wire [LINE_BITS-1:0] l5_wdata [0:2];
	wire [TAG_W-1:0] l5_tag [0:2];

	wire [2:0] l6_valid, l6_write, l6_error;
	wire [TAG_W-1:0] l6_tag [0:2];
	wire [LINE_BITS-1:0] l6_rdata [0:2];

	wire [2:0] l7_st_we, l7_sess_abort, l7_cs_kick, l7_cs_mesh, l7_lc_kick, l7_scrub, l7_inval_l2;
	wire [2:0] l7_dbv, l7_dbc, l7_dbk, l7_di;
	wire [9:0] l7_st_idx [0:2];
	wire [31:0] l7_st_wdata [0:2];
	wire [3:0] l7_inv [0:2];
	wire [2:0] l7_dbs [0:2];
	wire [63:0] l7_dbva [0:2];
	wire [15:0] l7_dbsz [0:2];

	wire [2:0] l8_ret_valid, l8_busy, l8_abort_empty, l8_fault, l8_fault_wr;
	wire [1:0] l8_ret_stc [0:2];
	wire [WARP_W-1:0] l8_ret_slot [0:2];
	wire [7:0] l8_fault_kind [0:2];
	wire [63:0] l8_fault_addr [0:2];
	wire [3:0] l8_fault_stage [0:2];

	atg_stg_dist #(.NSTC(NSTC), .NWARPS(NWARPS), .WARP_W(WARP_W), .FRAG_RESERVE(1), .BEAT_W(BEAT_W)) u_dist (
		.clk(clk), .rst_n(rst_n),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_slot(vl_slot), .vl_ptbase(vl_ptbase), .vl_avail(vl_avail),
		.vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane), .vl_lmask(4'd0), .vl_data(vl_data),
		.vl_go(vl_go), .vl_mask(vl_mask), .vl_go_ptbase(vl_go_ptbase),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(fl_slot), .fl_avail(fl_avail),
		.fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane), .fl_lmask(4'd0), .fl_data(fl_data),
		.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_data(fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.sess_abort(sess_abort), .cs_kick(cs_kick), .lc_kick(lc_kick),
		.l1_valid(l1_valid[0]), .l1_stc(l1_stc[0]), .l1_slot(l1_slot[0]),
		.l1_we(l1_we[0]), .l1_reg(l1_reg[0]), .l1_lane(l1_lane[0]), .l1_data(l1_data[0]),
		.l1_go(l1_go[0]), .l1_mask(l1_mask[0]), .l1_ptbase(l1_ptbase[0]),
		.l2_valid(l2_valid[0]), .l2_stc(l2_stc[0]), .l2_slot(l2_slot[0]),
		.l2_we(l2_we[0]), .l2_reg(l2_reg[0]), .l2_lane(l2_lane[0]), .l2_data(l2_data[0]),
		.l2_pw_we(l2_pw_we[0]), .l2_pw_addr(l2_pw_addr[0]), .l2_pw_data(l2_pw_data[0]),
		.l2_go(l2_go[0]), .l2_mask(l2_mask[0]), .l2_info(l2_info[0]),
		.l8_ret_valid(l8_ret_valid[0]), .l8_ret_stc(l8_ret_stc[0]),
		.l8_ret_slot(l8_ret_slot[0]), .l8_busy(l8_busy[0]),
		.stg_busy(stg_busy)
	);

	assign l7_st_we[0] = 1'b0; assign l7_st_idx[0] = 10'd0; assign l7_st_wdata[0] = 32'd0;
	assign l7_sess_abort[0] = sess_abort; assign l7_cs_kick[0] = cs_kick; assign l7_cs_mesh[0] = 1'b0;
	assign l7_lc_kick[0] = lc_kick; assign l7_inv[0] = 4'd0; assign l7_scrub[0] = 1'b0; assign l7_inval_l2[0] = inval_l2;
	assign l7_dbv[0] = 1'b0; assign l7_dbc[0] = 1'b0; assign l7_dbk[0] = 1'b0;
	assign l7_dbs[0] = 3'd0; assign l7_dbva[0] = 64'd0; assign l7_dbsz[0] = 16'd0; assign l7_di[0] = 1'b0;
	assign l5_valid[0] = 1'b0; assign l5_write[0] = 1'b0; assign l5_insn[0] = 1'b0;
	assign l5_line[0] = {LA_W{1'b0}}; assign l5_be[0] = {LINE_BYTES{1'b0}};
	assign l5_wdata[0] = {LINE_BITS{1'b0}}; assign l5_tag[0] = {TAG_W{1'b0}};
	assign l3_ready[0] = 1'b1; assign l4_ready[0] = 1'b1;
	assign l3_valid[2] = 1'b0; assign l3_end[2] = 1'b0; assign l3_blk[2] = 3'd0;
	assign l3_grp[2] = 1'b0; assign l3_word[2] = 7'd0; assign l3_mask[2] = 4'd0; assign l3_data[2] = 128'd0;
	assign l4_valid[2] = 1'b0; assign l4_seq[2] = 16'd0; assign l4_xy[2] = 32'd0; assign l4_mask[2] = 4'd0;
	assign l4_color[2] = 512'd0; assign l4_color1[2] = 512'd0; assign l4_has_src1[2] = 1'b0;
	assign l4_depth[2] = 128'd0; assign l4_last[2] = 1'b0; assign l4_aux[2] = 167'd0;
	assign l8_ret_valid[2] = 1'b0; assign l8_ret_stc[2] = 2'd0; assign l8_ret_slot[2] = 1'b0;
	assign l8_fault[2] = 1'b0; assign l8_fault_kind[2] = 8'd0; assign l8_fault_addr[2] = 64'd0;
	assign l8_fault_stage[2] = 4'd0; assign l8_fault_wr[2] = 1'b0;

	/* Mock STC 0 & STC 1 ports */
	reg [1:0] mock_d_req_v, mock_ret_v;
	reg [LA_W-1:0] mock_d_line [0:1];
	reg [7:0] mock_d_tag [0:1];
	wire [1:0] mock_d_req_r, mock_d_rsp_v;
	wire [7:0] mock_d_rsp_t [0:1];
	wire [LINE_BITS-1:0] mock_d_rsp_d [0:1];
	wire [1:0] s_vl_go, s_fl_go;

	genvar gi;
	generate
	for (gi = 0; gi < 2; gi = gi + 1) begin : g_n
		atg_stg_node #(
			.STC_ID(gi[1:0]), .WARP_W(WARP_W), .GRP_W(GRP_W), .NPHYS(NPHYS),
			.BEAT_W(BEAT_W), .ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .TAG_W(TAG_W)
		) u_n (
			.clk(clk), .rst_n(rst_n),
			.up_l1_valid(l1_valid[gi]), .up_l1_stc(l1_stc[gi]), .up_l1_slot(l1_slot[gi]),
			.up_l1_we(l1_we[gi]), .up_l1_reg(l1_reg[gi]), .up_l1_lane(l1_lane[gi]), .up_l1_lmask(4'd0), .up_l1_data(l1_data[gi]),
			.up_l1_go(l1_go[gi]), .up_l1_mask(l1_mask[gi]), .up_l1_ptbase(l1_ptbase[gi]),
			.dn_l1_valid(l1_valid[gi+1]), .dn_l1_stc(l1_stc[gi+1]), .dn_l1_slot(l1_slot[gi+1]),
			.dn_l1_we(l1_we[gi+1]), .dn_l1_reg(l1_reg[gi+1]), .dn_l1_lane(l1_lane[gi+1]), .dn_l1_lmask(), .dn_l1_data(l1_data[gi+1]),
			.dn_l1_go(l1_go[gi+1]), .dn_l1_mask(l1_mask[gi+1]), .dn_l1_ptbase(l1_ptbase[gi+1]),
			.up_l2_valid(l2_valid[gi]), .up_l2_stc(l2_stc[gi]), .up_l2_slot(l2_slot[gi]),
			.up_l2_we(l2_we[gi]), .up_l2_reg(l2_reg[gi]), .up_l2_lane(l2_lane[gi]), .up_l2_lmask(4'd0), .up_l2_data(l2_data[gi]),
			.up_l2_pw_we(l2_pw_we[gi]), .up_l2_pw_addr(l2_pw_addr[gi]), .up_l2_pw_data(l2_pw_data[gi]),
			.up_l2_go(l2_go[gi]), .up_l2_mask(l2_mask[gi]), .up_l2_info(l2_info[gi]),
			.dn_l2_valid(l2_valid[gi+1]), .dn_l2_stc(l2_stc[gi+1]), .dn_l2_slot(l2_slot[gi+1]),
			.dn_l2_we(l2_we[gi+1]), .dn_l2_reg(l2_reg[gi+1]), .dn_l2_lane(l2_lane[gi+1]), .dn_l2_lmask(), .dn_l2_data(l2_data[gi+1]),
			.dn_l2_pw_we(l2_pw_we[gi+1]), .dn_l2_pw_addr(l2_pw_addr[gi+1]), .dn_l2_pw_data(l2_pw_data[gi+1]),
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
			.up_l4_last(l4_last[gi]), .up_l4_aux(l4_aux[gi]), .ex_next(16'd0),
			.up_l5_valid(l5_valid[gi]), .up_l5_ready(l5_ready[gi]), .up_l5_write(l5_write[gi]),
			.up_l5_insn(l5_insn[gi]), .up_l5_line(l5_line[gi]), .up_l5_be(l5_be[gi]),
			.up_l5_wdata(l5_wdata[gi]), .up_l5_tag(l5_tag[gi]),
			.dn_l5_valid(l5_valid[gi+1]), .dn_l5_ready(l5_ready[gi+1]), .dn_l5_write(l5_write[gi+1]),
			.dn_l5_insn(l5_insn[gi+1]), .dn_l5_line(l5_line[gi+1]), .dn_l5_be(l5_be[gi+1]),
			.dn_l5_wdata(l5_wdata[gi+1]), .dn_l5_tag(l5_tag[gi+1]),
			.dn_l6_valid(l6_valid[gi+1]), .dn_l6_write(l6_write[gi+1]), .dn_l6_tag(l6_tag[gi+1]),
			.dn_l6_rdata(l6_rdata[gi+1]), .dn_l6_error(l6_error[gi+1]),
			.up_l6_valid(l6_valid[gi]), .up_l6_write(l6_write[gi]), .up_l6_tag(l6_tag[gi]),
			.up_l6_rdata(l6_rdata[gi]), .up_l6_error(l6_error[gi]),
			.up_l7_st_we(l7_st_we[gi]), .up_l7_st_idx(l7_st_idx[gi]), .up_l7_st_wdata(l7_st_wdata[gi]),
			.up_l7_sess_abort(l7_sess_abort[gi]), .up_l7_cs_kick(l7_cs_kick[gi]), .up_l7_cs_mesh(l7_cs_mesh[gi]),
			.up_l7_lc_kick(l7_lc_kick[gi]), .up_l7_inv(l7_inv[gi]), .up_l7_scrub(l7_scrub[gi]), .up_l7_inval_l2(l7_inval_l2[gi]),
			.up_l7_desc_bind_valid(l7_dbv[gi]), .up_l7_desc_bind_cs(l7_dbc[gi]),
			.up_l7_desc_bind_kind(l7_dbk[gi]), .up_l7_desc_bind_set(l7_dbs[gi]),
			.up_l7_desc_bind_va(l7_dbva[gi]), .up_l7_desc_bind_size(l7_dbsz[gi]), .up_l7_desc_inval(l7_di[gi]),
			.dn_l7_st_we(l7_st_we[gi+1]), .dn_l7_st_idx(l7_st_idx[gi+1]), .dn_l7_st_wdata(l7_st_wdata[gi+1]),
			.dn_l7_sess_abort(l7_sess_abort[gi+1]), .dn_l7_cs_kick(l7_cs_kick[gi+1]), .dn_l7_cs_mesh(l7_cs_mesh[gi+1]),
			.dn_l7_lc_kick(l7_lc_kick[gi+1]), .dn_l7_inv(l7_inv[gi+1]), .dn_l7_scrub(l7_scrub[gi+1]), .dn_l7_inval_l2(l7_inval_l2[gi+1]),
			.dn_l7_desc_bind_valid(l7_dbv[gi+1]), .dn_l7_desc_bind_cs(l7_dbc[gi+1]),
			.dn_l7_desc_bind_kind(l7_dbk[gi+1]), .dn_l7_desc_bind_set(l7_dbs[gi+1]),
			.dn_l7_desc_bind_va(l7_dbva[gi+1]), .dn_l7_desc_bind_size(l7_dbsz[gi+1]), .dn_l7_desc_inval(l7_di[gi+1]),
			.dn_l8_ret_valid(l8_ret_valid[gi+1]), .dn_l8_ret_stc(l8_ret_stc[gi+1]), .dn_l8_ret_slot(l8_ret_slot[gi+1]),
			.dn_l8_busy(l8_busy[gi+1]), .dn_l8_abort_empty(l8_abort_empty[gi+1]),
			.dn_l8_fault(l8_fault[gi+1]), .dn_l8_fault_kind(l8_fault_kind[gi+1]),
			.dn_l8_fault_addr(l8_fault_addr[gi+1]), .dn_l8_fault_stage(l8_fault_stage[gi+1]), .dn_l8_fault_wr(l8_fault_wr[gi+1]),
			.up_l8_ret_valid(l8_ret_valid[gi]), .up_l8_ret_stc(l8_ret_stc[gi]), .up_l8_ret_slot(l8_ret_slot[gi]),
			.up_l8_busy(l8_busy[gi]), .up_l8_abort_empty(l8_abort_empty[gi]),
			.up_l8_fault(l8_fault[gi]), .up_l8_fault_kind(l8_fault_kind[gi]),
			.up_l8_fault_addr(l8_fault_addr[gi]), .up_l8_fault_stage(l8_fault_stage[gi]), .up_l8_fault_wr(l8_fault_wr[gi]),
			.stc_st_we(), .stc_st_idx(), .stc_st_wdata(), .stc_sess_abort(), .stc_cs_kick(), .stc_cs_mesh(),
			.stc_lc_kick(), .stc_inv(), .stc_scrub(), .stc_desc_bind_valid(), .stc_desc_bind_cs(),
			.stc_desc_bind_kind(), .stc_desc_bind_set(), .stc_desc_bind_va(), .stc_desc_bind_size(), .stc_desc_inval(),
			.stc_vl_req(), .stc_vl_we(), .stc_vl_reg(), .stc_vl_lane(), .stc_vl_lmask(), .stc_vl_data(),
			.stc_vl_go(s_vl_go[gi]), .stc_vl_mask(), .stc_vl_go_ptbase(),
			.stc_fl_req(), .stc_fl_we(), .stc_fl_reg(), .stc_fl_lane(), .stc_fl_lmask(), .stc_fl_data(),
			.stc_fl_pw_we(), .stc_fl_pw_addr(), .stc_fl_pw_data(), .stc_fl_go(s_fl_go[gi]), .stc_fl_mask(), .stc_fl_info(),
			.stc_pt_exp_valid(1'b0), .stc_pt_exp_ready(), .stc_pt_exp_end(1'b0),
			.stc_pt_exp_blk(3'd0), .stc_pt_exp_grp(1'b0), .stc_pt_exp_word(7'd0), .stc_pt_exp_mask(4'd0), .stc_pt_exp_data(128'd0),
			.stc_ex_valid(1'b0), .stc_ex_ready(), .stc_ex_seq(16'd0), .stc_ex_xy(32'd0), .stc_ex_mask(4'd0),
			.stc_ex_color(512'd0), .stc_ex_color1(512'd0), .stc_ex_has_src1(1'b0), .stc_ex_depth(128'd0),
			.stc_ex_last(1'b0), .stc_ex_aux(167'd0),
			.stc_d_req_valid(mock_d_req_v[gi]), .stc_d_req_ready(mock_d_req_r[gi]),
			.stc_d_req_write(1'b0), .stc_d_req_line(mock_d_line[gi]), .stc_d_req_be({LINE_BYTES{1'b0}}),
			.stc_d_req_wdata({LINE_BITS{1'b0}}), .stc_d_req_tag(mock_d_tag[gi]),
			.stc_d_rsp_valid(mock_d_rsp_v[gi]), .stc_d_rsp_write(), .stc_d_rsp_tag(mock_d_rsp_t[gi]),
			.stc_d_rsp_rdata(mock_d_rsp_d[gi]), .stc_d_rsp_error(),
			.stc_i_req_valid(1'b0), .stc_i_req_ready(), .stc_i_req_write(1'b0), .stc_i_req_line({LA_W{1'b0}}),
			.stc_i_req_be({LINE_BYTES{1'b0}}), .stc_i_req_wdata({LINE_BITS{1'b0}}), .stc_i_req_tag(8'd0),
			.stc_i_rsp_valid(), .stc_i_rsp_write(), .stc_i_rsp_tag(), .stc_i_rsp_rdata(), .stc_i_rsp_error(),
			.stc_t_req_valid(1'b0), .stc_t_req_ready(), .stc_t_req_write(1'b0), .stc_t_req_line({LA_W{1'b0}}),
			.stc_t_req_be({LINE_BYTES{1'b0}}), .stc_t_req_wdata({LINE_BITS{1'b0}}), .stc_t_req_tag(8'd0),
			.stc_t_rsp_valid(), .stc_t_rsp_write(), .stc_t_rsp_tag(), .stc_t_rsp_rdata(), .stc_t_rsp_error(),
			.stc_busy(1'b0), .stc_ret_valid(mock_ret_v[gi]), .stc_ret_slot(1'b0),
			.stc_fault(1'b0), .stc_fault_kind(8'd0), .stc_fault_addr(64'd0), .stc_fault_stage(4'd0), .stc_fault_wr(1'b0)
		);
	end
	endgenerate

	wire l2_s_req_v, l2_s_req_r, l2_s_req_w, l2_s_req_i;
	wire [LA_W-1:0] l2_s_req_l;
	wire [LINE_BYTES-1:0] l2_s_req_be;
	wire [LINE_BITS-1:0] l2_s_req_wd;
	wire [TAG_W-1:0] l2_s_req_t;
	wire l2_s_rsp_v, l2_s_rsp_w, l2_s_rsp_e;
	wire [TAG_W-1:0] l2_s_rsp_t;
	wire [LINE_BITS-1:0] l2_s_rsp_rd;
	wire l2_inval_all, l2_idle;

	atg_stg_l2_node #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .TAG_W(TAG_W)) u_l2n (
		.clk(clk), .rst_n(rst_n),
		.l5_valid(l5_valid[2]), .l5_ready(l5_ready[2]), .l5_write(l5_write[2]),
		.l5_insn(l5_insn[2]), .l5_line(l5_line[2]), .l5_be(l5_be[2]), .l5_wdata(l5_wdata[2]), .l5_tag(l5_tag[2]),
		.l6_valid(l6_valid[2]), .l6_write(l6_write[2]), .l6_tag(l6_tag[2]), .l6_rdata(l6_rdata[2]), .l6_error(l6_error[2]),
		.l7_sess_abort(l7_sess_abort[2]), .l7_inv(l7_inv[2]), .l7_scrub(l7_scrub[2]), .l7_inval_l2(l7_inval_l2[2]),
		.l8_busy(l8_busy[2]), .l8_abort_empty(l8_abort_empty[2]),
		.l2_s_req_valid(l2_s_req_v), .l2_s_req_ready(l2_s_req_r), .l2_s_req_write(l2_s_req_w), .l2_s_req_insn(l2_s_req_i),
		.l2_s_req_line(l2_s_req_l), .l2_s_req_be(l2_s_req_be), .l2_s_req_wdata(l2_s_req_wd), .l2_s_req_tag(l2_s_req_t),
		.l2_s_rsp_valid(l2_s_rsp_v), .l2_s_rsp_write(l2_s_rsp_w), .l2_s_rsp_tag(l2_s_rsp_t),
		.l2_s_rsp_rdata(l2_s_rsp_rd), .l2_s_rsp_error(l2_s_rsp_e),
		.l2_inval_all(l2_inval_all), .l2_idle(l2_idle)
	);

	wire m_req_v, m_req_w;
	wire [LA_W-1:0] m_req_l;
	wire [LINE_BYTES-1:0] m_req_be;
	wire [LINE_BITS-1:0] m_req_wd;
	wire [7:0] m_req_t;
	reg m_rsp_v;
	reg [7:0] m_rsp_t;
	reg [LINE_BITS-1:0] m_rsp_rd;

	atg_stg_l2 #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .SETS(16), .WAYS(4), .TAG_W(TAG_W)) u_l2 (
		.clk(clk), .rst_n(rst_n),
		.s_req_valid(l2_s_req_v), .s_req_ready(l2_s_req_r), .s_req_write(l2_s_req_w), .s_req_insn(l2_s_req_i),
		.s_req_line(l2_s_req_l), .s_req_be(l2_s_req_be), .s_req_wdata(l2_s_req_wd), .s_req_tag(l2_s_req_t),
		.s_rsp_valid(l2_s_rsp_v), .s_rsp_write(l2_s_rsp_w), .s_rsp_tag(l2_s_rsp_t),
		.s_rsp_rdata(l2_s_rsp_rd), .s_rsp_error(l2_s_rsp_e),
		.m_req_valid(m_req_v), .m_req_ready(1'b1), .m_req_write(m_req_w), .m_req_line(m_req_l),
		.m_req_be(m_req_be), .m_req_wdata(m_req_wd), .m_req_tag(m_req_t),
		.m_rsp_valid(m_rsp_v), .m_rsp_write(1'b0), .m_rsp_tag(m_rsp_t), .m_rsp_rdata(m_rsp_rd),
		.m_rsp_error(1'b0), .m_rsp_nocache(1'b0),
		.mc_inv_valid(1'b0), .mc_inv_line({LA_W{1'b0}}), .inval_all(l2_inval_all), .l2_idle(l2_idle)
	);

	integer errors = 0;
	task check;
		input cond;
		input [8*64-1:0] msg;
		begin
			if (!cond) begin
				$display("FAIL: %0s (time=%0t)", msg, $time);
				errors = errors + 1;
			end
		end
	endtask
	task tick; begin @(posedge clk); #1; end endtask

	reg seen_stc0_go, seen_stc1_go, seen_stc1_rsp;
	initial begin
		rst_n = 1'b0;
		vl_req = 0; vl_we = 0; vl_go = 0; vl_reg = 0; vl_lane = 0; vl_data = 0; vl_mask = 0; vl_go_ptbase = 0;
		fl_req = 0; fl_we = 0; fl_pw_we = 0; fl_go = 0; fl_reg = 0; fl_lane = 0; fl_data = 0;
		fl_pw_addr = 0; fl_pw_data = 0; fl_mask = 0; fl_info = 0;
		sess_abort = 0; cs_kick = 0; lc_kick = 0; inval_l2 = 0;
		mock_d_req_v = 2'b00; mock_ret_v = 2'b00;
		mock_d_line[0] = 0; mock_d_line[1] = 0; mock_d_tag[0] = 0; mock_d_tag[1] = 0;
		m_rsp_v = 0; m_rsp_t = 0; m_rsp_rd = 0;
		tick; tick; rst_n = 1'b1; tick;

		/* 1. FRAG_RESERVE=1 on STC 0 (NWARPS=2): 1st vertex warp goes to STC 0, 2nd goes to STC 1 */
		vl_req = 1; #1;
		check(vl_gnt === 1'b1, "1st vertex granted");
		tick;
		vl_req = 0; vl_go = 1; tick;
		vl_go = 0;
		vl_req = 1; #1;
		check(vl_gnt === 1'b1, "2nd vertex granted");
		tick;
		vl_req = 0; vl_go = 1; tick;
		vl_go = 0;

		/* Now STC 0 has 1 slot left (FRAG_RESERVE=1), STC 1 has 1 slot left:
		 * 3rd vertex must go to STC 1, and then vl_avail must become 0 while fl_avail stays 1! */
		vl_req = 1; #1;
		check(vl_gnt === 1'b1, "3rd vertex granted");
		tick;
		vl_req = 0; vl_go = 1; tick;
		vl_go = 0;
		check(vl_avail === 1'b0 && fl_avail === 1'b1, "FRAG_RESERVE blocks 4th vertex, allows fragment");

		fl_req = 1; #1;
		check(fl_gnt === 1'b1, "fragment granted into reserved STC 0 slot");
		tick;
		fl_req = 0; fl_go = 1; tick;
		fl_go = 0;
		check(fl_avail === 1'b0, "all slots full");

		/* Return 1 slot on STC 1 -> vl_avail returns */
		mock_ret_v = 2'b10; tick;
		mock_ret_v = 2'b00;
		repeat (4) tick;
		check(vl_avail === 1'b1, "vl_avail restored after slot return");

		/* 2. STC 1 L2 request -> L2 miss -> MC -> L2 response back to STC 1 */
		mock_d_req_v = 2'b10;
		mock_d_line[1] = 27'h000222;
		mock_d_tag[1] = 8'h7A;
		tick;
		mock_d_req_v = 2'b00;
		while (!m_req_v) tick;
		m_rsp_v = 1'b1;
		m_rsp_t = m_req_t;
		m_rsp_rd = {8{32'hBEEF5555}};
		tick;
		m_rsp_v = 1'b0;
		seen_stc1_rsp = 1'b0;
		repeat (6) begin
			if (mock_d_rsp_v[1] && mock_d_rsp_t[1] == 8'h7A && mock_d_rsp_d[1][31:0] == 32'hBEEF5555)
				seen_stc1_rsp = 1'b1;
			tick;
		end
		check(seen_stc1_rsp === 1'b1, "STC 1 received L2 response");

		if (errors == 0)
			$display("PASS atg_stg_fabric");
		else
			$display("FAIL atg_stg_fabric (%0d errors)", errors);
		$finish;
	end
endmodule

`default_nettype wire
