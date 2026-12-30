/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_dt_tb: verifies atg_tu memory-descriptor table fetch, format row
 * calculation, and dt_fault_addr retention across texel buffer, 1-level and
 * multi-level mipmaps, 3D, 2D array, compressed formats (BC1/BC6H/ETC2/ASTC),
 * and descriptor faults followed by valid and faulting descriptors, among
 * them a BC7 descriptor on a unit built without BC7.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_tu_dt_tb;
	localparam LINE_BYTES = 32;
	localparam LINE_SHIFT = 5;
	localparam LB = LINE_BYTES * 8;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg desc_bind_valid = 1'b0;
	reg desc_bind_kind = 1'b0;
	reg [2:0] desc_bind_set = 3'd0;
	reg [63:0] desc_bind_va = 64'd0;
	reg [15:0] desc_bind_size = 16'd0;

	reg tx_valid = 1'b0;
	reg tx_last = 1'b1;
	wire tx_ready;
	reg [7:0] tx_op = 8'd0;
	reg [15:0] tx_slot = 16'd0;
	reg [15:0] tx_samp_slot = 16'd0;
	reg [3:0] tx_mask = 4'h1;
	reg [15:0] tx_tag = 16'd0;
	reg [11:0] tx_off = 12'd0;

	wire tr_valid, tr_last, req_valid, req_write, busy, dt_fault;
	wire [15:0] tr_tag;
	wire [7:0] req_tag;
	wire [511:0] tr_data;
	wire [31-LINE_SHIFT:0] req_line;
	wire [LINE_BYTES-1:0] req_be;
	wire [LB-1:0] req_wdata;
	wire [63:0] dt_fault_addr;

	reg rsp_valid = 1'b0;
	reg [7:0] rsp_tag = 8'd0;
	reg [LB-1:0] rsp_rdata = {LB{1'b0}};

	/* Board-configuration instance (XCKU5P: 40b addr, 64B line, ONE_TAP=1, NEAREST_ONLY=1) */
	localparam KU_LINE_BYTES = 64;
	localparam KU_LINE_SHIFT = 6;
	localparam KU_LB = KU_LINE_BYTES * 8;
	reg ku_desc_bind_valid = 1'b0;
	reg ku_desc_bind_kind = 1'b0;
	reg [2:0] ku_desc_bind_set = 3'd0;
	reg [63:0] ku_desc_bind_va = 64'd0;
	reg [15:0] ku_desc_bind_size = 16'd0;
	reg ku_tx_valid = 1'b0;
	reg ku_tx_last = 1'b1;
	wire ku_tx_ready;
	reg [7:0] ku_tx_op = 8'd0;
	reg [15:0] ku_tx_slot = 16'd0;
	reg [15:0] ku_tx_samp_slot = 16'd0;
	reg        ku_tx_vs = 1'b0;
	reg [3:0] ku_tx_mask = 4'hF;
	reg [15:0] ku_tx_tag = 16'd0;
	wire ku_tr_valid, ku_tr_last, ku_req_valid, ku_req_write, ku_busy, ku_dt_fault;
	wire [15:0] ku_tr_tag;
	wire [7:0] ku_req_tag;
	wire [511:0] ku_tr_data;
	wire [40-KU_LINE_SHIFT-1:0] ku_req_line;
	wire [KU_LINE_BYTES-1:0] ku_req_be;
	wire [KU_LB-1:0] ku_req_wdata;
	wire [63:0] ku_dt_fault_addr;
	reg ku_rsp_valid = 1'b0;
	reg [7:0] ku_rsp_tag = 8'd0;
	reg [KU_LB-1:0] ku_rsp_rdata = {KU_LB{1'b0}};

	atg_tu #(
		.ADDR_W(32), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.ENABLE_BILINEAR(1), .ENABLE_MIPMAP(1), .ENABLE_TRILINEAR(1),
		.ENABLE_3D_CUBE(1), .ENABLE_BC(1), .ENABLE_ETC2(1), .ENABLE_ASTC(1),
		.ENABLE_ANISO(0), .ENABLE_SEAMLESS_CUBE(0), .ENABLE_ARRAY(1),
		.ENABLE_MSAA(0), .ENABLE_FFILT(1), .ENABLE_TEXEL_BUFFER(1),
		.ENABLE_BC6H(1), .ENABLE_BC7(0)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(1'b0), .st_idx(10'd0), .st_wdata(32'd0),
		.inv(1'b0), .busy(busy),
		.desc_bind_valid(desc_bind_valid), .desc_bind_cs(1'b0),
		.desc_bind_kind(desc_bind_kind), .desc_bind_set(desc_bind_set),
		.desc_bind_va(desc_bind_va), .desc_bind_size(desc_bind_size), .desc_inval(1'b0),
		.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op),
		.tx_slot(tx_slot), .tx_samp_slot(tx_samp_slot), .tx_slot_oob(2'd0), .tx_cs(1'b0), .tx_vs(1'b0),
		.tx_mask(tx_mask), .tx_coord(640'd0), .tx_off(tx_off), .tx_tag(tx_tag), .tx_last(tx_last),
		.tr_valid(tr_valid), .tr_ready(1'b1), .tr_tag(tr_tag), .tr_data(tr_data), .tr_last(tr_last),
		.req_valid(req_valid), .req_ready(1'b1), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(1'b0), .rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata),
		.rsp_error(1'b0), .dt_fault(dt_fault), .dt_fault_addr(dt_fault_addr)
	);

	atg_tu #(
		.ADDR_W(40), .LINE_BYTES(KU_LINE_BYTES), .LINE_SHIFT(KU_LINE_SHIFT),
		.L1_CACHE_KB(2), .L1_BANKS(4),
		.ENABLE_BILINEAR(0), .ENABLE_MIPMAP(0), .ENABLE_TRILINEAR(0),
		.ENABLE_3D_CUBE(0), .ENABLE_BC(0), .ENABLE_ETC2(0), .ENABLE_ASTC(0),
		.ENABLE_ANISO(0), .ENABLE_SEAMLESS_CUBE(0), .ENABLE_ARRAY(0),
		.ENABLE_MSAA(0), .ENABLE_FFILT(0), .NEAREST_ONLY(1), .ONE_TAP(1),
		.GHCI_MINOR(1), .ENABLE_TEXEL_BUFFER(1),
		.ENABLE_SAMPLER_MINMAX(0), .ENABLE_MIRROR_CLAMP_TO_EDGE(1),
		.ENABLE_SAMPLER_YCBCR(0)
	) dut_ku (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(1'b0), .st_idx(10'd0), .st_wdata(32'd0),
		.inv(1'b0), .busy(ku_busy),
		.desc_bind_valid(ku_desc_bind_valid), .desc_bind_cs(1'b0),
		.desc_bind_kind(ku_desc_bind_kind), .desc_bind_set(ku_desc_bind_set),
		.desc_bind_va(ku_desc_bind_va), .desc_bind_size(ku_desc_bind_size), .desc_inval(1'b0),
		.tx_valid(ku_tx_valid), .tx_ready(ku_tx_ready), .tx_op(ku_tx_op),
		.tx_slot(ku_tx_slot), .tx_samp_slot(ku_tx_samp_slot), .tx_slot_oob(2'd0), .tx_cs(1'b0), .tx_vs(ku_tx_vs),
		.tx_mask(ku_tx_mask), .tx_coord(640'd0), .tx_off(12'd0), .tx_tag(ku_tx_tag), .tx_last(ku_tx_last),
		.tr_valid(ku_tr_valid), .tr_ready(1'b1), .tr_tag(ku_tr_tag), .tr_data(ku_tr_data), .tr_last(ku_tr_last),
		.req_valid(ku_req_valid), .req_ready(1'b1), .req_write(ku_req_write),
		.req_line(ku_req_line), .req_be(ku_req_be), .req_wdata(ku_req_wdata), .req_tag(ku_req_tag),
		.rsp_valid(ku_rsp_valid), .rsp_write(1'b0), .rsp_tag(ku_rsp_tag), .rsp_rdata(ku_rsp_rdata),
		.rsp_error(1'b0), .dt_fault(ku_dt_fault), .dt_fault_addr(ku_dt_fault_addr)
	);

	reg [255:0] tex_desc [0:15];
	reg [255:0] samp_desc;
	reg [255:0] ku_tex_desc [0:15];
	reg [127:0] ku_samp_desc [0:3];
	integer faults_seen = 0;
	integer tr_seen = 0;
	integer ku_faults_seen = 0;
	integer ku_tr_seen = 0;

	always @(posedge clk) begin
		rsp_valid <= 1'b0;
		if (rst_n && req_valid) begin
			rsp_valid <= 1'b1;
			rsp_tag   <= req_tag;
			if (req_tag == 8'h80)
				rsp_rdata <= tex_desc[req_line[3:0]];
			else if (req_tag == 8'h81)
				rsp_rdata <= samp_desc;
			else
				rsp_rdata <= {8{32'h3F80_0000}};
		end
		if (rst_n && dt_fault)
			faults_seen <= faults_seen + 1;
		if (rst_n && tr_valid)
			tr_seen <= tr_seen + 1;

		ku_rsp_valid <= 1'b0;
		if (rst_n && ku_req_valid) begin
			ku_rsp_valid <= 1'b1;
			ku_rsp_tag   <= ku_req_tag;
			if (ku_req_tag == 8'h80)
				ku_rsp_rdata <= {ku_tex_desc[{ku_req_line[2:0], 1'b1}], ku_tex_desc[{ku_req_line[2:0], 1'b0}]};
			else if (ku_req_tag == 8'h81)
				ku_rsp_rdata <= {ku_samp_desc[3], ku_samp_desc[2], ku_samp_desc[1], ku_samp_desc[0]};
			else
				ku_rsp_rdata <= {16{32'hFF80_4020}};
		end
		if (rst_n && ku_dt_fault)
			ku_faults_seen <= ku_faults_seen + 1;
		if (rst_n && ku_tr_valid)
			ku_tr_seen <= ku_tr_seen + 1;
	end

	function [255:0] mk_tex(
		input [7:0] fmt, input [15:0] w, input [15:0] h, input [15:0] d,
		input [3:0] levels, input [1:0] dim, input arr, input tbuf, input tiled
	);
		reg [255:0] v;
		begin
			v = 256'd0;
			v[31:0]    = 32'h0030_0000;
			v[63:32]   = 32'd0;
			v[79:64]   = w;
			v[95:80]   = h;
			v[111:96]  = d;
			v[119:112] = fmt;
			v[123:120] = levels;
			v[199:192] = 8'd1;
			v[201:200] = dim;
			v[208]     = tiled;
			v[213]     = arr;
			v[214]     = tbuf;
			mk_tex = v;
		end
	endfunction

	task bind_tbl(input kind, input [63:0] va, input [15:0] sz);
		begin
			@(negedge clk);
			desc_bind_valid = 1'b1; desc_bind_kind = kind; desc_bind_set = 3'd0;
			desc_bind_va = va; desc_bind_size = sz;
			@(posedge clk);
			@(negedge clk); desc_bind_valid = 1'b0;
		end
	endtask

	task issue_tex(input [7:0] op, input [15:0] slot, input [15:0] tag);
		integer to;
		begin
			@(negedge clk);
			tx_valid = 1'b1; tx_op = op; tx_slot = slot; tx_samp_slot = 16'd0; tx_tag = tag;
			to = 0;
			@(posedge clk);
			while (!tx_ready && to < 300) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!tx_ready) begin
				$display("FAIL atg_tu_dt: timeout waiting for tx_ready (slot=%0d)", slot);
				$fatal(1);
			end
			@(negedge clk); tx_valid = 1'b0;
			to = 0;
			@(posedge clk);
			while (busy && to < 300) begin
				@(posedge clk);
				to = to + 1;
			end
			if (busy) begin
				$display("FAIL atg_tu_dt: timeout waiting for !busy (slot=%0d)", slot);
				$fatal(1);
			end
			repeat (5) @(posedge clk);
		end
	endtask

	task ku_bind_tbl(input kind, input [63:0] va, input [15:0] sz);
		begin
			@(negedge clk);
			ku_desc_bind_valid = 1'b1; ku_desc_bind_kind = kind; ku_desc_bind_set = 3'd0;
			ku_desc_bind_va = va; ku_desc_bind_size = sz;
			@(posedge clk);
			@(negedge clk); ku_desc_bind_valid = 1'b0;
		end
	endtask

	task ku_issue_tex(input [7:0] op, input [15:0] slot, input [15:0] samp, input [15:0] tag);
		integer to;
		begin
			@(negedge clk);
			ku_tx_valid = 1'b1; ku_tx_op = op; ku_tx_slot = slot; ku_tx_samp_slot = samp; ku_tx_tag = tag;
			to = 0;
			@(posedge clk);
			while (!ku_tx_ready && to < 300) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!ku_tx_ready) begin
				$display("FAIL atg_tu_dt(board): timeout waiting for tx_ready (slot=%0d)", slot);
				$fatal(1);
			end
			@(negedge clk); ku_tx_valid = 1'b0;
			to = 0;
			@(posedge clk);
			while (ku_busy && to < 300) begin
				@(posedge clk);
				to = to + 1;
			end
			if (ku_busy) begin
				$display("FAIL atg_tu_dt(board): timeout waiting for !busy (slot=%0d)", slot);
				$fatal(1);
			end
			repeat (5) @(posedge clk);
		end
	endtask

	initial begin
		samp_desc = 256'd0;

		tex_desc[0]  = mk_tex(8'h20, 16'd256, 16'd0, 16'd1, 4'd1, 2'd0, 1'b0, 1'b1, 1'b0);
		tex_desc[1]  = mk_tex(8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[2]  = mk_tex(8'h20, 16'd64, 16'd64, 16'd1, 4'd4, 2'd1, 1'b0, 1'b0, 1'b1);
		tex_desc[3]  = mk_tex(8'h20, 16'd16, 16'd16, 16'd4, 4'd2, 2'd2, 1'b0, 1'b0, 1'b1);
		tex_desc[4]  = mk_tex(8'h18, 16'd16, 16'd16, 16'd4, 4'd1, 2'd1, 1'b1, 1'b0, 1'b0);
		tex_desc[5]  = mk_tex(8'h80, 16'd32, 16'd32, 16'd1, 4'd2, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[6]  = mk_tex(8'h8C, 16'd32, 16'd32, 16'd1, 4'd2, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[7]  = mk_tex(8'h90, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[8]  = mk_tex(8'hA0, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[9]  = mk_tex(8'h10, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[10] = mk_tex(8'h5A, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[11] = mk_tex(8'h6A, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[12] = mk_tex(8'h20, 16'd0,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[13] = mk_tex(8'h20, 16'd16, 16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[14] = mk_tex(8'h20, 16'd0,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		tex_desc[15] = mk_tex(8'h8E, 16'd32, 16'd32, 16'd1, 4'd2, 2'd1, 1'b0, 1'b0, 1'b0);	/* fault: BC7 */

		#35 rst_n = 1'b1;
		repeat (3) @(posedge clk);

		bind_tbl(1'b0, 64'h0000_0000_0010_0000, 16'd512);
		bind_tbl(1'b1, 64'h0000_0000_0020_0000, 16'd64);

		issue_tex(8'd2, 16'd0,  16'd1);
		issue_tex(8'd0, 16'd1,  16'd2);
		issue_tex(8'd0, 16'd2,  16'd3);
		issue_tex(8'd0, 16'd3,  16'd4);
		issue_tex(8'd0, 16'd4,  16'd5);
		issue_tex(8'd0, 16'd5,  16'd6);
		issue_tex(8'd0, 16'd6,  16'd7);
		issue_tex(8'd0, 16'd7,  16'd8);
		issue_tex(8'd0, 16'd8,  16'd9);
		issue_tex(8'd0, 16'd9,  16'd10);
		issue_tex(8'd0, 16'd10, 16'd11);
		issue_tex(8'd0, 16'd11, 16'd12);

		if (faults_seen != 0) begin
			$display("FAIL atg_tu_dt: valid descriptors raised faults=%0d", faults_seen);
			$fatal(1);
		end

		issue_tex(8'd0, 16'd12, 16'd13);
		if (faults_seen != 1 || dt_fault_addr !== 64'h0000_0000_0010_0180) begin
			$display("FAIL atg_tu_dt: fault1 faults=%0d addr=%h exp=0000000000100180", faults_seen, dt_fault_addr);
			$fatal(1);
		end

		issue_tex(8'd0, 16'd13, 16'd14);
		if (faults_seen != 1 || dt_fault_addr !== 64'h0000_0000_0010_0180) begin
			$display("FAIL atg_tu_dt: valid desc overwrote dt_fault_addr=%h exp=0000000000100180", dt_fault_addr);
			$fatal(1);
		end

		issue_tex(8'd0, 16'd14, 16'd15);
		if (faults_seen != 2 || dt_fault_addr !== 64'h0000_0000_0010_01C0) begin
			$display("FAIL atg_tu_dt: fault2 faults=%0d addr=%h exp=00000000001001c0", faults_seen, dt_fault_addr);
			$fatal(1);
		end

		issue_tex(8'd0, 16'd15, 16'd16);
		if (faults_seen != 3 || dt_fault_addr !== 64'h0000_0000_0010_01E0) begin
			$display("FAIL atg_tu_dt: BC7 without its decoder faults=%0d addr=%h exp=00000000001001e0", faults_seen, dt_fault_addr);
			$fatal(1);
		end

		if (tr_seen < 15) begin
			$display("FAIL atg_tu_dt: tr_seen=%0d < 15", tr_seen);
			$fatal(1);
		end

		/* XCKU5P board configuration (ONE_TAP=1, NEAREST_ONLY=1, MIPMAP=3D=ARRAY=YCBCR=MM=0) */
		ku_samp_desc[0] = 128'd0;
		ku_samp_desc[1] = 128'd0; ku_samp_desc[1][122:121] = 2'd1;	/* minmax (disabled -> fault) */
		ku_samp_desc[2] = 128'd0; ku_samp_desc[2][123]     = 1'b1;	/* ycbcr (disabled -> fault) */
		ku_samp_desc[3] = 128'd0;
		ku_samp_desc[3][31:24]   = 8'd2;	/* wrap_u = clamp */
		ku_samp_desc[3][39:32]   = 8'd4;	/* wrap_v = mirror_clamp_to_edge */
		ku_samp_desc[3][47:40]   = 8'd1;	/* wrap_w = mirrored_repeat */
		ku_samp_desc[3][79:64]   = 16'h0080;	/* lod_bias */
		ku_samp_desc[3][87:80]   = 8'h10;	/* min_lod */
		ku_samp_desc[3][95:88]   = 8'h40;	/* max_lod */
		ku_samp_desc[3][115:112] = 4'h3;	/* bcol_idx */

		ku_tex_desc[0]  = mk_tex(8'h20, 16'd256, 16'd0, 16'd1, 4'd1, 2'd0, 1'b0, 1'b1, 1'b0);	/* tbuf */
		ku_tex_desc[1]  = mk_tex(8'h20, 16'd16,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);	/* 2D RGBA8 */
		ku_tex_desc[2]  = mk_tex(8'h20, 16'd16,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b1);	/* 2D tiled */
		ku_tex_desc[3]  = mk_tex(8'h10, 16'd16,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);	/* R8 */
		ku_tex_desc[4]  = mk_tex(8'h18, 16'd16,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);	/* RG8 */
		ku_tex_desc[5]  = mk_tex(8'h28, 16'd16,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);	/* BGRA8 */
		ku_tex_desc[6]  = mk_tex(8'h20, 16'd12,  16'd8,  16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		ku_tex_desc[6][215] = 1'b1;								/* row64=1 */
		ku_tex_desc[7]  = mk_tex(8'h20, 16'd16,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		ku_tex_desc[7][159:128] = 32'd64; ku_tex_desc[7][191:160] = 32'd1024;			/* explicit pitches */
		ku_tex_desc[8]  = 256'd0;								/* null descriptor */
		ku_tex_desc[9]  = mk_tex(8'h20, 16'd16,  16'd16, 16'd1, 4'd2, 2'd1, 1'b0, 1'b0, 1'b0);	/* fault: mip>1 */
		ku_tex_desc[10] = mk_tex(8'h20, 16'd16,  16'd16, 16'd4, 4'd1, 2'd2, 1'b0, 1'b0, 1'b0);	/* fault: 3D */
		ku_tex_desc[11] = mk_tex(8'h20, 16'd16,  16'd16, 16'd4, 4'd1, 2'd1, 1'b1, 1'b0, 1'b0);	/* fault: array */
		ku_tex_desc[12] = mk_tex(8'hD0, 16'd16,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);	/* fault: ycbcr */
		ku_tex_desc[13] = mk_tex(8'h20, 16'd16,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		ku_tex_desc[13][191:160] = 32'd64;							/* fault: slice_pitch < 1024 */
		ku_tex_desc[14] = mk_tex(8'h20, 16'd16,  16'd16, 16'd1, 4'd1, 2'd1, 1'b0, 1'b0, 1'b0);
		ku_tex_desc[15] = 256'd0;

		ku_bind_tbl(1'b0, 64'h0000_0001_0010_0000, 16'd512);
		ku_bind_tbl(1'b1, 64'h0000_0001_0020_0000, 16'd64);

		/* Valid board ops: tbuf texf, 2D texl/texb/texf/texsz/texqlod, tiled, R8/RG8/BGRA8, row64, explicit pitch, null */
		ku_issue_tex(8'h02, 16'd0, 16'd0, 16'd101);
		ku_issue_tex(8'h00, 16'd1, 16'd0, 16'd102);
		ku_issue_tex(8'h01, 16'd1, 16'd0, 16'd103);
		ku_issue_tex(8'h02, 16'd1, 16'd0, 16'd104);
		ku_issue_tex(8'h03, 16'd1, 16'd0, 16'd105);
		ku_issue_tex(8'h41, 16'd1, 16'd0, 16'd106);
		ku_issue_tex(8'h00, 16'd2, 16'd0, 16'd107);
		ku_issue_tex(8'h00, 16'd3, 16'd0, 16'd108);
		ku_issue_tex(8'h00, 16'd4, 16'd0, 16'd109);
		ku_issue_tex(8'h00, 16'd5, 16'd0, 16'd110);
		ku_issue_tex(8'h00, 16'd6, 16'd0, 16'd111);
		ku_issue_tex(8'h00, 16'd7, 16'd0, 16'd112);
		ku_issue_tex(8'h00, 16'd8, 16'd0, 16'd113);
		if (ku_faults_seen != 0) begin
			$display("FAIL atg_tu_dt(board): valid descriptors raised faults=%0d", ku_faults_seen);
			$fatal(1);
		end

		/* Faulting descriptors on board config: mip>1, 3D, array, ycbcr, bad slice_pitch, minmax samp, ycbcr samp, gather */
		ku_issue_tex(8'h00, 16'd9,  16'd0, 16'd114);
		if (ku_faults_seen != 1 || ku_dt_fault_addr !== 64'h0000_0001_0010_0120) begin
			$display("FAIL atg_tu_dt(board): mip>1 faults=%0d addr=%h", ku_faults_seen, ku_dt_fault_addr);
			$fatal(1);
		end
		ku_issue_tex(8'h00, 16'd10, 16'd0, 16'd115);
		if (ku_faults_seen != 2 || ku_dt_fault_addr !== 64'h0000_0001_0010_0140) begin
			$display("FAIL atg_tu_dt(board): 3D faults=%0d addr=%h", ku_faults_seen, ku_dt_fault_addr);
			$fatal(1);
		end
		ku_issue_tex(8'h00, 16'd11, 16'd0, 16'd116);
		if (ku_faults_seen != 3 || ku_dt_fault_addr !== 64'h0000_0001_0010_0160) begin
			$display("FAIL atg_tu_dt(board): array faults=%0d addr=%h", ku_faults_seen, ku_dt_fault_addr);
			$fatal(1);
		end
		ku_issue_tex(8'h00, 16'd12, 16'd0, 16'd117);
		if (ku_faults_seen != 4 || ku_dt_fault_addr !== 64'h0000_0001_0010_0180) begin
			$display("FAIL atg_tu_dt(board): ycbcr tex faults=%0d addr=%h", ku_faults_seen, ku_dt_fault_addr);
			$fatal(1);
		end
		ku_issue_tex(8'h00, 16'd13, 16'd0, 16'd118);
		if (ku_faults_seen != 5 || ku_dt_fault_addr !== 64'h0000_0001_0010_01A0) begin
			$display("FAIL atg_tu_dt(board): slice_pitch faults=%0d addr=%h", ku_faults_seen, ku_dt_fault_addr);
			$fatal(1);
		end
		ku_issue_tex(8'h00, 16'd14, 16'd1, 16'd119);
		if (ku_faults_seen != 6 || ku_dt_fault_addr !== 64'h0000_0001_0020_0010) begin
			$display("FAIL atg_tu_dt(board): minmax samp faults=%0d addr=%h", ku_faults_seen, ku_dt_fault_addr);
			$fatal(1);
		end
		ku_issue_tex(8'h00, 16'd14, 16'd2, 16'd120);
		if (ku_faults_seen != 7 || ku_dt_fault_addr !== 64'h0000_0001_0020_0020) begin
			$display("FAIL atg_tu_dt(board): ycbcr samp faults=%0d addr=%h", ku_faults_seen, ku_dt_fault_addr);
			$fatal(1);
		end
		ku_issue_tex(8'h08, 16'd14, 16'd0, 16'd121);
		if (ku_faults_seen != 8) begin
			$display("FAIL atg_tu_dt(board): one_tap gather faults=%0d", ku_faults_seen);
			$fatal(1);
		end
		/* Valid op after faults must retain dt_fault_addr */
		ku_issue_tex(8'h00, 16'd1, 16'd0, 16'd122);
		/* Non-zero sampler sub-line offset (slot 3 -> addr[5:4]=2'b11) on FS and VS */
		ku_issue_tex(8'h00, 16'd1, 16'd3, 16'd123);
		ku_tx_vs = 1'b1;
		ku_issue_tex(8'h00, 16'd3, 16'd3, 16'd124);
		ku_tx_vs = 1'b0;
		if (ku_faults_seen != 8 || ku_tr_seen < 24) begin
			$display("FAIL atg_tu_dt(board): post-fault faults=%0d tr_seen=%0d", ku_faults_seen, ku_tr_seen);
			$fatal(1);
		end

		$display("PASS atg_tu_dt");
		$finish;
	end
endmodule

`default_nettype wire
