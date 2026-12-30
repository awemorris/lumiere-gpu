/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_spec_tb: small directed cases of the whole TU against the texture
 * rules of spec/ghci-1.1.md (sections 8.3, 8.5 and 12.9).  The descriptor
 * tables and the images are in one memory model: the texture table at
 * 0x1000, the sampler table at 0x2000, images from 0x3000.  Every case
 * starts from reset.  All four lanes of a quad carry the same coordinates.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_tu_spec_tb;
	`include "atg1_regs.vh"

	localparam LINE_BYTES = 32;
	localparam LINE_SHIFT = 5;
	localparam LB = LINE_BYTES * 8;

	localparam [31:0] F_0    = 32'h00000000;
	localparam [31:0] F_1    = 32'h3F800000;

	localparam [31:0] SWZ_ID = 32'h00000B1A;	/* R, G, B, A */

	localparam [7:0] WRAP_CLAMP = 8'd2, WRAP_BORDER = 8'd3;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg st_we = 1'b0;
	reg [9:0] st_idx = 10'd0;
	reg [31:0] st_wdata = 32'd0;
	reg desc_bind_valid = 1'b0;
	reg desc_bind_kind = 1'b0;
	reg [63:0] desc_bind_va = 64'd0;
	reg [15:0] desc_bind_size = 16'd0;
	reg desc_inval = 1'b0;

	reg tx_valid = 1'b0;
	reg [7:0] tx_op = 8'd0;
	reg [15:0] tx_slot = 16'd0;
	reg [15:0] tx_samp_slot = 16'd0;
	reg [639:0] tx_coord = 640'd0;
	reg [15:0] tx_tag = 16'd0;
	wire tx_ready, tr_valid, tr_last, req_valid, req_write, busy, dt_fault;
	wire [15:0] tr_tag;
	wire [511:0] tr_data;
	wire [31-LINE_SHIFT:0] req_line;
	wire [LINE_BYTES-1:0] req_be;
	wire [LB-1:0] req_wdata;
	wire [7:0] req_tag;
	wire [63:0] dt_fault_addr;
	reg rsp_valid = 1'b0;
	reg [7:0] rsp_tag = 8'd0;
	reg [LB-1:0] rsp_rdata = {LB{1'b0}};

	atg_tu #(
		.ADDR_W(32), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.ENABLE_BILINEAR(1), .ENABLE_MIPMAP(1), .ENABLE_TRILINEAR(1),
		.ENABLE_3D_CUBE(1), .ENABLE_BC(1), .ENABLE_ETC2(1), .ENABLE_ASTC(0),
		.ENABLE_ANISO(0), .ENABLE_SEAMLESS_CUBE(1), .ENABLE_ARRAY(1),
		.ENABLE_MSAA(1), .ENABLE_FFILT(1), .ENABLE_TEXEL_BUFFER(1),
		.GHCI_MINOR(1)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.inv(1'b0), .busy(busy),
		.desc_bind_valid(desc_bind_valid), .desc_bind_cs(1'b0),
		.desc_bind_kind(desc_bind_kind), .desc_bind_set(3'd0),
		.desc_bind_va(desc_bind_va), .desc_bind_size(desc_bind_size),
		.desc_inval(desc_inval),
		.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op),
		.tx_slot(tx_slot), .tx_samp_slot(tx_samp_slot), .tx_slot_oob(2'd0), .tx_cs(1'b0), .tx_vs(1'b0),
		.tx_mask(4'hF), .tx_coord(tx_coord), .tx_off(12'd0), .tx_tag(tx_tag), .tx_last(1'b1),
		.tr_valid(tr_valid), .tr_ready(1'b1), .tr_tag(tr_tag), .tr_data(tr_data), .tr_last(tr_last),
		.req_valid(req_valid), .req_ready(1'b1), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(1'b0), .rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata),
		.rsp_error(1'b0), .dt_fault(dt_fault), .dt_fault_addr(dt_fault_addr)
	);

	reg [LB-1:0] mem [0:4095];
	reg [511:0] res [0:15];
	integer got [0:15];
	integer faults = 0;
	integer errs = 0;
	reg [63:0] fault_addr = 64'd0;

	always @(posedge clk) begin
		rsp_valid <= 1'b0;
		if (rst_n && req_valid) begin
			rsp_valid <= 1'b1;
			rsp_tag   <= req_tag;
			rsp_rdata <= mem[req_line[11:0]];
		end
		if (rst_n && dt_fault) begin
			faults = faults + 1;
			fault_addr = dt_fault_addr;
		end
		if (rst_n && tr_valid) begin
			res[tr_tag[3:0]] = tr_data;
			got[tr_tag[3:0]] = got[tr_tag[3:0]] + 1;
		end
	end

	function [255:0] mk_tex(
		input [7:0] fmt, input [15:0] w, input [15:0] h, input [15:0] d,
		input [7:0] dim, input [15:0] flags, input [31:0] swz
	);
		reg [255:0] v;
		begin
			v = 256'd0;
			v[31:0]    = 32'h0000_3000;
			v[79:64]   = w;
			v[95:80]   = h;
			v[111:96]  = d;
			v[119:112] = fmt;
			v[127:120] = 8'd1;
			v[199:192] = 8'd1;
			v[207:200] = dim;
			v[223:208] = flags;
			v[255:224] = swz;
			mk_tex = v;
		end
	endfunction

	function [127:0] mk_samp(
		input lin, input [7:0] wu, input [7:0] wv, input cmp, input [7:0] cmp_op,
		input [7:0] btype, input [7:0] bidx
	);
		reg [127:0] v;
		begin
			v = 128'd0;
			v[7:0]     = {7'd0, lin};
			v[15:8]    = {7'd0, lin};
			v[31:24]   = wu;
			v[39:32]   = wv;
			v[47:40]   = WRAP_CLAMP;
			v[55:48]   = {7'd0, cmp};
			v[63:56]   = cmp_op;
			v[111:104] = btype;
			v[119:112] = bidx;
			mk_samp = v;
		end
	endfunction

	/* The five coordinate words of a lane: u, v, the level or bias, the
	 * reference, the third coordinate. */
	function [639:0] quad(input [31:0] u, input [31:0] v, input [31:0] l,
		input [31:0] dref, input [31:0] w);
		quad = {4{w, dref, l, v, u}};
	endfunction

	task set_tex(input integer slot, input [255:0] d);
		mem[(32'h1000 >> LINE_SHIFT) + slot] = d;
	endtask

	task set_samp(input integer slot, input [127:0] d);
		mem[(32'h2000 >> LINE_SHIFT) + slot / 2][(slot % 2) * 128 +: 128] = d;
	endtask

	task set_word(input [31:0] addr, input [31:0] d);
		mem[addr >> LINE_SHIFT][addr[4:2] * 32 +: 32] = d;
	endtask

	task bind_tbl(input kind, input [63:0] va, input [15:0] sz);
		begin
			@(negedge clk);
			desc_bind_valid = 1'b1; desc_bind_kind = kind;
			desc_bind_va = va; desc_bind_size = sz;
			@(negedge clk);
			desc_bind_valid = 1'b0;
		end
	endtask

	task start_case(input integer samplers);
		integer i;
		begin
			rst_n = 1'b0;
			tx_valid = 1'b0;
			for (i = 0; i < 4096; i = i + 1)
				mem[i] = {LB{1'b0}};
			for (i = 0; i < 16; i = i + 1) begin
				res[i] = {512{1'bx}};
				got[i] = 0;
			end
			faults = 0;
			fault_addr = 64'd0;
			repeat (4) @(negedge clk);
			rst_n = 1'b1;
			repeat (4) @(negedge clk);
			bind_tbl(1'b0, 64'h1000, 16'd32);
			bind_tbl(1'b1, 64'h2000, samplers[15:0]);
		end
	endtask

	task st_write(input [9:0] idx, input [31:0] d);
		begin
			@(negedge clk);
			st_we = 1'b1; st_idx = idx; st_wdata = d;
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	task border(input integer entry, input [31:0] r, input [31:0] g,
		input [31:0] b, input [31:0] a);
		begin
			st_write({1'b0, GHCI_S_BORDER_IDX}, entry * 4);
			st_write({1'b0, GHCI_S_BORDER_DATA}, r);
			st_write({1'b0, GHCI_S_BORDER_DATA}, g);
			st_write({1'b0, GHCI_S_BORDER_DATA}, b);
			st_write({1'b0, GHCI_S_BORDER_DATA}, a);
		end
	endtask

	task send(input [7:0] op, input [15:0] slot, input [15:0] samp,
		input [639:0] crd, input [15:0] tag);
		integer to;
		begin
			@(negedge clk);
			tx_valid = 1'b1; tx_op = op; tx_slot = slot; tx_samp_slot = samp;
			tx_coord = crd; tx_tag = tag;
			to = 0;
			@(posedge clk);
			while (!tx_ready && to < 2000) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!tx_ready) begin
				$display("FAIL atg_tu_spec: timeout waiting for tx_ready");
				$fatal(1);
			end
			@(negedge clk);
			tx_valid = 1'b0;
		end
	endtask

	task drain;
		integer to, quiet;
		begin
			to = 0;
			quiet = 0;
			while (quiet < 40 && to < 4000) begin
				@(posedge clk);
				quiet = busy ? 0 : quiet + 1;
				to = to + 1;
			end
			if (quiet < 40) begin
				$display("FAIL atg_tu_spec: timeout waiting for !busy");
				$fatal(1);
			end
		end
	endtask

	/* The result with tag, the same four components in every lane. */
	task expect_rgba(input [255:0] what, input [3:0] tag, input [31:0] r,
		input [31:0] g, input [31:0] b, input [31:0] a);
		reg [511:0] e;
		begin
			e = {4{a, b, g, r}};
			if (got[tag] != 1 || res[tag] !== e) begin
				errs = errs + 1;
				$display("FAIL atg_tu_spec %0s: got %0d results, data %h", what, got[tag], res[tag]);
				$display("FAIL atg_tu_spec %0s: expected lanes of %h %h %h %h", what, r, g, b, a);
			end
		end
	endtask

	task expect_fault(input [255:0] what, input integer n, input [63:0] addr);
		begin
			if (faults != n || (n != 0 && fault_addr !== addr)) begin
				errs = errs + 1;
				$display("FAIL atg_tu_spec %0s: faults %0d at %h, expected %0d at %h",
					what, faults, fault_addr, n, addr);
			end
		end
	endtask

	/* A custom border color is the entry border_color_idx of the table; two
	 * quads back to back each take their own entry. */
	task case_border_index;
		begin
			start_case(16);
			set_tex(0, mk_tex(8'h20, 16'd2, 16'd2, 16'd1, 8'd1, 16'd0, SWZ_ID));
			set_samp(0, mk_samp(1'b0, WRAP_BORDER, WRAP_BORDER, 1'b0, 8'd0, 8'd3, 8'd1));
			set_samp(1, mk_samp(1'b0, WRAP_BORDER, WRAP_BORDER, 1'b0, 8'd0, 8'd3, 8'd2));
			border(0, 32'h40000000, 32'hBF800000, 32'h3F000000, 32'h3E800000);
			border(1, 32'h3E000000, 32'h3F600000, 32'hBF000000, 32'h40800000);
			border(2, 32'h41000000, 32'h41100000, 32'h41200000, 32'h41300000);
			/* texl (-0.5, 0.5) */
			send(8'h00, 16'd0, 16'd0, quad(32'hBF000000, 32'h3F000000, F_0, F_0, F_0), 16'd1);
			drain;
			expect_rgba("border_index 1", 4'd1, 32'h3E000000, 32'h3F600000, 32'hBF000000, 32'h40800000);
			send(8'h00, 16'd0, 16'd1, quad(32'hBF000000, 32'h3F000000, F_0, F_0, F_0), 16'd2);
			send(8'h00, 16'd0, 16'd0, quad(32'hBF000000, 32'h3F000000, F_0, F_0, F_0), 16'd3);
			send(8'h00, 16'd0, 16'd1, quad(32'hBF000000, 32'h3F000000, F_0, F_0, F_0), 16'd4);
			drain;
			expect_rgba("border_index 2", 4'd2, 32'h41000000, 32'h41100000, 32'h41200000, 32'h41300000);
			expect_rgba("border_index 1 again", 4'd3, 32'h3E000000, 32'h3F600000, 32'hBF000000, 32'h40800000);
			expect_rgba("border_index 2 again", 4'd4, 32'h41000000, 32'h41100000, 32'h41200000, 32'h41300000);
			expect_fault("border_index", 0, 64'd0);
		end
	endtask

	/* A 1D texture has no second coordinate: v chooses no texel, mixes in
	 * no border, and its derivatives take no part in the level. */
	task case_1d_ignores_v;
		reg [127:0] s;
		reg [639:0] crd;
		integer i;
		begin
			start_case(16);
			/* 4 x 1, levels 4 (white), 2 and 1 (black), 64 bytes apart */
			set_tex(0, mk_tex(8'h20, 16'd4, 16'd1, 16'd1, 8'd0, 16'd0, SWZ_ID));
			mem[32'h3000 >> LINE_SHIFT] = {{128{1'b0}}, {4{32'hFFFFFFFF}}};
			/* texl (0.5, 0), bilinear, v beside a transparent border */
			set_samp(0, mk_samp(1'b1, WRAP_CLAMP, WRAP_BORDER, 1'b0, 8'd0, 8'd0, 8'd0));
			send(8'h00, 16'd0, 16'd0, quad(32'h3F000000, F_0, F_0, F_0, F_0), 16'd1);
			drain;
			expect_rgba("1d bilinear", 4'd1, F_1, F_1, F_1, F_1);
			/* texl (0.5, 5.0), nearest */
			set_samp(1, mk_samp(1'b0, WRAP_CLAMP, WRAP_BORDER, 1'b0, 8'd0, 8'd0, 8'd0));
			send(8'h00, 16'd0, 16'd1, quad(32'h3F000000, 32'h40A00000, F_0, F_0, F_0), 16'd2);
			drain;
			expect_rgba("1d nearest", 4'd2, F_1, F_1, F_1, F_1);
			/* texb: u the same in every lane, v 8 apart between the rows */
			s = mk_samp(1'b0, WRAP_CLAMP, WRAP_CLAMP, 1'b0, 8'd0, 8'd0, 8'd0);
			s[95:88] = 8'hF0;	/* max_lod */
			set_samp(2, s);
			set_tex(1, mk_tex(8'h20, 16'd4, 16'd1, 16'd1, 8'd0, 16'd0, SWZ_ID) | ({248'd0, 8'd2} << 120));
			for (i = 0; i < 4; i = i + 1)
				crd[i * 160 +: 160] = {F_0, F_0, F_0, (i < 2) ? 32'h3F000000 : 32'h41080000, 32'h3F000000};
			send(8'h01, 16'd1, 16'd2, crd, 16'd3);
			drain;
			expect_rgba("1d implicit lod", 4'd3, F_1, F_1, F_1, F_1);
			expect_fault("1d", 0, 64'd0);
		end
	endtask

	/* The result of a depth compare is (r, 0, 0, 1) whatever the view's
	 * component swizzle; a depth texel without compare is swizzled. */
	task case_compare_swizzle;
		localparam [31:0] SWZ_0R1A = 32'h00000A50;	/* ZERO, R, ONE, A */
		reg [255:0] d;
		begin
			start_case(16);
			/* 2 x 2 D16: texture 0 all 0.0, texture 1 all 1.0 */
			set_tex(0, mk_tex(8'h70, 16'd2, 16'd2, 16'd1, 8'd1, 16'd0, SWZ_0R1A));
			d = mk_tex(8'h70, 16'd2, 16'd2, 16'd1, 8'd1, 16'd0, SWZ_0R1A);
			d[31:0] = 32'h3040;
			set_tex(1, d);
			mem[32'h3040 >> LINE_SHIFT] = {LB{1'b1}};
			set_samp(0, mk_samp(1'b0, WRAP_CLAMP, WRAP_CLAMP, 1'b1, 8'd4, 8'd0, 8'd0));	/* GREATER */
			set_samp(1, mk_samp(1'b0, WRAP_CLAMP, WRAP_CLAMP, 1'b0, 8'd0, 8'd0, 8'd0));
			/* texl.c, texb.c (0.25, 0.25), Dref 0.5 */
			send(8'h04, 16'd0, 16'd0, quad(32'h3E800000, 32'h3E800000, F_0, 32'h3F000000, F_0), 16'd1);
			drain;
			expect_rgba("texl.c swizzle", 4'd1, F_1, F_0, F_0, F_1);
			send(8'h05, 16'd0, 16'd0, quad(32'h3E800000, 32'h3E800000, F_0, 32'h3F000000, F_0), 16'd2);
			drain;
			expect_rgba("texb.c swizzle", 4'd2, F_1, F_0, F_0, F_1);
			send(8'h00, 16'd1, 16'd1, quad(32'h3E800000, 32'h3E800000, F_0, F_0, F_0), 16'd3);
			drain;
			expect_rgba("depth swizzle", 4'd3, F_0, F_1, F_1, F_1);
			expect_fault("compare swizzle", 0, 64'd0);
		end
	endtask

	/* A sampler index past the table reads a null descriptor before the
	 * instruction is checked against a texel buffer, whether the texture
	 * descriptor is in the cache or not; with a sampler the texl faults. */
	task case_tbuf_null_sampler;
		begin
			start_case(1);	/* one sampler */
			set_tex(0, mk_tex(8'h52, 16'd4, 16'd0, 16'd1, 8'd0, 16'h0040, SWZ_ID));
			set_samp(0, mk_samp(1'b0, WRAP_CLAMP, WRAP_CLAMP, 1'b0, 8'd0, 8'd0, 8'd0));
			/* texl, sampler 1: not cached, then cached after a texf */
			send(8'h00, 16'd0, 16'd1, quad(F_0, F_0, F_0, F_0, F_0), 16'd1);
			drain;
			expect_rgba("tbuf null sampler, miss", 4'd1, F_0, F_0, F_0, F_1);
			send(8'h02, 16'd0, 16'd0, quad(F_0, F_0, F_0, F_0, F_0), 16'd2);
			drain;
			send(8'h00, 16'd0, 16'd1, quad(F_0, F_0, F_0, F_0, F_0), 16'd3);
			drain;
			expect_rgba("tbuf null sampler, hit", 4'd3, F_0, F_0, F_0, F_1);
			expect_fault("tbuf null sampler", 0, 64'd0);
			send(8'h00, 16'd0, 16'd0, quad(F_0, F_0, F_0, F_0, F_0), 16'd4);
			drain;
			if (faults != 1) begin
				errs = errs + 1;
				$display("FAIL atg_tu_spec tbuf texl: faults %0d, expected 1", faults);
			end
		end
	endtask

	/* border_color_idx is checked only with the custom border color. */
	task case_border_idx_unused;
		begin
			start_case(16);
			set_tex(0, mk_tex(8'h20, 16'd2, 16'd2, 16'd1, 8'd1, 16'd0, SWZ_ID));
			/* transparent black, index 16 */
			set_samp(0, mk_samp(1'b0, WRAP_BORDER, WRAP_BORDER, 1'b0, 8'd0, 8'd0, 8'd16));
			/* custom, index 16 */
			set_samp(1, mk_samp(1'b0, WRAP_BORDER, WRAP_BORDER, 1'b0, 8'd0, 8'd3, 8'd16));
			send(8'h00, 16'd0, 16'd0, quad(32'hBF000000, 32'h3F000000, F_0, F_0, F_0), 16'd1);
			drain;
			expect_rgba("unused border index", 4'd1, F_0, F_0, F_0, F_0);
			expect_fault("unused border index", 0, 64'd0);
			send(8'h00, 16'd0, 16'd1, quad(32'hBF000000, 32'h3F000000, F_0, F_0, F_0), 16'd2);
			drain;
			expect_fault("custom border index 16", 1, 64'h2010);
		end
	endtask

	/* BC1_RGB has no alpha: the texel of index 3 of a punch-through block
	 * gathers A = 1; BC1_RGBA gathers 0. */
	task case_bc1_rgb_alpha;
		begin
			start_case(1);
			set_tex(0, mk_tex(8'h80, 16'd4, 16'd4, 16'd1, 8'd1, 16'd0, SWZ_ID));
			set_tex(1, mk_tex(8'h82, 16'd4, 16'd4, 16'd1, 8'd1, 16'd0, SWZ_ID));
			set_samp(0, mk_samp(1'b0, WRAP_CLAMP, WRAP_CLAMP, 1'b0, 8'd0, 8'd0, 8'd0));
			set_word(32'h3000, {16'hFFE0, 16'h001F});	/* c0, c1 */
			set_word(32'h3004, 32'hFFFFFFFF);	/* index 3 everywhere */
			/* texg.a (0.5, 0.5) */
			send(8'h38, 16'd0, 16'd0, quad(32'h3F000000, 32'h3F000000, F_0, F_0, F_0), 16'd1);
			drain;
			expect_rgba("bc1 rgb texg.a", 4'd1, F_1, F_1, F_1, F_1);
			send(8'h38, 16'd1, 16'd0, quad(32'h3F000000, 32'h3F000000, F_0, F_0, F_0), 16'd2);
			drain;
			expect_rgba("bc1 rgba texg.a", 4'd2, F_0, F_0, F_0, F_0);
		end
	endtask

	/* A component the format does not have is 0 (alpha 1) in a gathered
	 * border texel too, with a custom border color. */
	task case_gather_border_missing;
		begin
			start_case(1);
			set_tex(0, mk_tex(8'h10, 16'd2, 16'd2, 16'd1, 8'd1, 16'd0, SWZ_ID));
			set_samp(0, mk_samp(1'b0, WRAP_BORDER, WRAP_BORDER, 1'b0, 8'd0, 8'd3, 8'd0));
			border(0, 32'h3E800000, 32'h3F000000, 32'h3F400000, 32'h3E000000);
			/* texg.r, .g, .a (-0.5, 0.5) */
			send(8'h08, 16'd0, 16'd0, quad(32'hBF000000, 32'h3F000000, F_0, F_0, F_0), 16'd1);
			drain;
			expect_rgba("gather border r", 4'd1, 32'h3E800000, 32'h3E800000, 32'h3E800000, 32'h3E800000);
			send(8'h18, 16'd0, 16'd0, quad(32'hBF000000, 32'h3F000000, F_0, F_0, F_0), 16'd2);
			drain;
			expect_rgba("gather border g", 4'd2, F_0, F_0, F_0, F_0);
			send(8'h38, 16'd0, 16'd0, quad(32'hBF000000, 32'h3F000000, F_0, F_0, F_0), 16'd3);
			drain;
			expect_rgba("gather border a", 4'd3, F_1, F_1, F_1, F_1);
		end
	endtask

	/* An arrayed cube map is not allowed. */
	task case_cube_array;
		begin
			start_case(1);
			set_tex(0, mk_tex(8'h20, 16'd2, 16'd2, 16'd12, 8'd3, 16'h0020, SWZ_ID));
			set_samp(0, mk_samp(1'b0, WRAP_CLAMP, WRAP_CLAMP, 1'b0, 8'd0, 8'd0, 8'd0));
			send(8'h00, 16'd0, 16'd0, quad(F_1, F_0, F_0, F_0, F_0), 16'd1);
			drain;
			expect_fault("cube array", 1, 64'h1000);
		end
	endtask

	/* The slice pitch of a 3D image is 0 or the computed bytes of a level 0
	 * slice (64 here). */
	task case_3d_slice_pitch;
		reg [255:0] d;
		begin
			start_case(1);
			d = mk_tex(8'h20, 16'd2, 16'd2, 16'd2, 8'd2, 16'd0, SWZ_ID);
			d[191:160] = 32'd64;
			set_tex(0, d);
			d[191:160] = 32'd128;
			set_tex(1, d);
			set_samp(0, mk_samp(1'b0, WRAP_CLAMP, WRAP_CLAMP, 1'b0, 8'd0, 8'd0, 8'd0));
			send(8'h00, 16'd0, 16'd0, quad(32'h3E800000, 32'h3E800000, F_0, F_0, 32'h3F400000), 16'd1);
			drain;
			expect_fault("3d slice pitch equal", 0, 64'd0);
			send(8'h00, 16'd1, 16'd0, quad(32'h3E800000, 32'h3E800000, F_0, F_0, 32'h3F400000), 16'd2);
			drain;
			expect_fault("3d slice pitch larger", 1, 64'h1020);
		end
	endtask

	/* A texel buffer of more than 2^32 bytes faults; exactly 2^32 does not.
	 * {height, width} is the count: 1, 2, 4, 8 and 16-byte elements. */
	task tbuf_size(input [7:0] fmt, input [31:0] count, input bad);
		integer before;
		begin
			start_case(1);
			set_tex(0, mk_tex(fmt, count[15:0], count[31:16], 16'd1, 8'd0, 16'h0040, SWZ_ID));
			before = faults;
			send(8'h03, 16'd0, 16'd0, quad(F_0, F_0, F_0, F_0, F_0), 16'd1);
			drain;
			if (faults - before != bad) begin
				errs = errs + 1;
				$display("FAIL atg_tu_spec tbuf size fmt %h count %h: faults %0d, expected %0d",
				         fmt, count, faults - before, bad);
			end
		end
	endtask

	task case_tbuf_size;
		begin
			tbuf_size(8'h10, 32'hFFFFFFFF, 1'b0);
			tbuf_size(8'h18, 32'h80000000, 1'b0);
			tbuf_size(8'h18, 32'h80000001, 1'b1);
			tbuf_size(8'h52, 32'h40000000, 1'b0);
			tbuf_size(8'h52, 32'h40000001, 1'b1);
			tbuf_size(8'h5A, 32'h20000000, 1'b0);
			tbuf_size(8'h5A, 32'h20000001, 1'b1);
			tbuf_size(8'h6A, 32'h10000000, 1'b0);
			tbuf_size(8'h6A, 32'h10000001, 1'b1);
		end
	endtask

	/* A 3D image is at most 2048 texels on each axis. */
	task size_3d(input [15:0] w, input [15:0] h, input bad);
		integer before;
		begin
			start_case(1);
			set_tex(0, mk_tex(8'h10, w, h, 16'd1, 8'd2, 16'd0, SWZ_ID));
			before = faults;
			send(8'h03, 16'd0, 16'd0, quad(F_0, F_0, F_0, F_0, F_0), 16'd1);
			drain;
			if (faults - before != bad) begin
				errs = errs + 1;
				$display("FAIL atg_tu_spec 3d size %0d x %0d: faults %0d, expected %0d",
				         w, h, faults - before, bad);
			end
		end
	endtask

	task case_3d_size;
		begin
			size_3d(16'd2048, 16'd1, 1'b0);
			size_3d(16'd1, 16'd2048, 1'b0);
			size_3d(16'd4096, 16'd1, 1'b1);
			size_3d(16'd2049, 16'd1, 1'b1);
			size_3d(16'd1, 16'd4096, 1'b1);
		end
	endtask

	initial begin
		case_border_index;
		case_1d_ignores_v;
		case_compare_swizzle;
		case_tbuf_null_sampler;
		case_border_idx_unused;
		case_bc1_rgb_alpha;
		case_gather_border_missing;
		case_cube_array;
		case_3d_slice_pitch;
		case_tbuf_size;
		case_3d_size;
		if (errs == 0)
			$display("PASS atg_tu_spec");
		$finish;
	end

	initial begin
		#2000000;
		$display("FAIL atg_tu_spec: watchdog");
		$fatal(1);
	end
endmodule

`default_nettype wire
