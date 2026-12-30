/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_dt_cache_tb: verifies the 32-entry direct-mapped texture and sampler
 * descriptor cache, conflict misses, cs/vs isolation, mismatched texture and
 * sampler slots, all invalidation sources, fault/error non-caching, and
 * per-entry attribute checks with exact dt_fault_addr on hit and miss paths.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_dt_cache_tb;
	localparam ADDR_W = 40;
	localparam LINE_BYTES = 64;
	localparam LINE_SHIFT = 6;
	localparam LB = LINE_BYTES * 8;

	localparam [63:0] FS_TEX_VA   = 64'h0000_0001_0010_0000;
	localparam [63:0] FS_SAMP_VA  = 64'h0000_0001_0020_0000;
	localparam [63:0] CS_TEX_VA   = 64'h0000_0001_0030_0000;
	localparam [63:0] CS_SAMP_VA  = 64'h0000_0001_0040_0000;
	localparam [63:0] YCBCR_VA    = 64'h0000_0001_0050_0000;
	localparam [63:0] SET1_TEX_VA = 64'h0000_0001_0060_0000;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	/* Main DUT: full descriptor attributes (FFILT, MIPMAP, TBUF, MINMAX, YCBCR, MCE) */
	reg         st_we = 1'b0;
	reg  [9:0]  st_idx = 10'd0;
	reg  [31:0] st_wdata = 32'd0;
	reg         inv = 1'b0;
	reg         desc_bind_valid = 1'b0;
	reg         desc_bind_cs = 1'b0;
	reg         desc_bind_kind = 1'b0;
	reg  [2:0]  desc_bind_set = 3'd0;
	reg  [63:0] desc_bind_va = 64'd0;
	reg  [15:0] desc_bind_size = 16'd0;
	reg         desc_inval = 1'b0;

	reg         tx_valid = 1'b0;
	wire        tx_ready;
	reg  [7:0]  tx_op = 8'd0;
	reg  [15:0] tx_slot = 16'd0;
	reg  [15:0] tx_samp_slot = 16'd0;
	reg         tx_cs = 1'b0;
	reg         tx_vs = 1'b0;
	reg  [3:0]  tx_mask = 4'h1;
	reg  [639:0] tx_coord = 640'd0;
	reg  [11:0] tx_off = 12'd0;
	reg  [15:0] tx_tag = 16'd0;
	reg         tx_last = 1'b1;

	wire        tr_valid, tr_last, req_valid, req_write, busy, dt_fault;
	wire [15:0] tr_tag;
	wire [511:0] tr_data;
	wire [ADDR_W-LINE_SHIFT-1:0] req_line;
	wire [LINE_BYTES-1:0] req_be;
	wire [LB-1:0] req_wdata;
	wire [7:0]  req_tag;
	wire [63:0] dt_fault_addr;

	reg         rsp_valid = 1'b0;
	reg  [7:0]  rsp_tag = 8'd0;
	reg  [LB-1:0] rsp_rdata = {LB{1'b0}};
	reg         rsp_error = 1'b0;
	reg         inject_tex_err = 1'b0;
	reg         inject_samp_err = 1'b0;

	atg_tu #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.L1_CACHE_KB(2), .L1_BANKS(4),
		.ENABLE_BILINEAR(0), .ENABLE_MIPMAP(1), .ENABLE_TRILINEAR(0),
		.ENABLE_3D_CUBE(0), .ENABLE_BC(0), .ENABLE_ETC2(0), .ENABLE_ASTC(0),
		.ENABLE_ANISO(0), .ENABLE_SEAMLESS_CUBE(0), .ENABLE_ARRAY(0),
		.ENABLE_MSAA(0), .ENABLE_FFILT(1), .NEAREST_ONLY(0), .ONE_TAP(0),
		.GHCI_MINOR(1), .ENABLE_TEXEL_BUFFER(1),
		.ENABLE_SAMPLER_MINMAX(1), .ENABLE_MIRROR_CLAMP_TO_EDGE(1),
		.ENABLE_SAMPLER_YCBCR(1)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.inv(inv), .busy(busy),
		.desc_bind_valid(desc_bind_valid), .desc_bind_cs(desc_bind_cs),
		.desc_bind_kind(desc_bind_kind), .desc_bind_set(desc_bind_set),
		.desc_bind_va(desc_bind_va), .desc_bind_size(desc_bind_size),
		.desc_inval(desc_inval),
		.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op),
		.tx_slot(tx_slot), .tx_samp_slot(tx_samp_slot), .tx_slot_oob(2'd0), .tx_cs(tx_cs), .tx_vs(tx_vs),
		.tx_mask(tx_mask), .tx_coord(tx_coord), .tx_off(tx_off),
		.tx_tag(tx_tag), .tx_last(tx_last),
		.tr_valid(tr_valid), .tr_ready(1'b1), .tr_tag(tr_tag), .tr_data(tr_data), .tr_last(tr_last),
		.req_valid(req_valid), .req_ready(1'b1), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(1'b0), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error),
		.dt_fault(dt_fault), .dt_fault_addr(dt_fault_addr)
	);

	/* Board-configuration DUT (ONE_TAP=1, NEAREST_ONLY=1, MIPMAP=0, FFILT=0) */
	reg         ku_desc_bind_valid = 1'b0;
	reg         ku_desc_bind_kind = 1'b0;
	reg  [63:0] ku_desc_bind_va = 64'd0;
	reg  [15:0] ku_desc_bind_size = 16'd0;
	reg         ku_desc_inval = 1'b0;
	reg         ku_tx_valid = 1'b0;
	wire        ku_tx_ready;
	reg  [7:0]  ku_tx_op = 8'd0;
	reg  [15:0] ku_tx_slot = 16'd0;
	reg  [15:0] ku_tx_samp_slot = 16'd0;
	reg  [15:0] ku_tx_tag = 16'd0;
	wire        ku_tr_valid, ku_tr_last, ku_req_valid, ku_req_write, ku_busy, ku_dt_fault;
	wire [15:0] ku_tr_tag;
	wire [511:0] ku_tr_data;
	wire [ADDR_W-LINE_SHIFT-1:0] ku_req_line;
	wire [LINE_BYTES-1:0] ku_req_be;
	wire [LB-1:0] ku_req_wdata;
	wire [7:0]  ku_req_tag;
	wire [63:0] ku_dt_fault_addr;
	reg         ku_rsp_valid = 1'b0;
	reg  [7:0]  ku_rsp_tag = 8'd0;
	reg  [LB-1:0] ku_rsp_rdata = {LB{1'b0}};

	atg_tu #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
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
		.desc_bind_kind(ku_desc_bind_kind), .desc_bind_set(3'd0),
		.desc_bind_va(ku_desc_bind_va), .desc_bind_size(ku_desc_bind_size),
		.desc_inval(ku_desc_inval),
		.tx_valid(ku_tx_valid), .tx_ready(ku_tx_ready), .tx_op(ku_tx_op),
		.tx_slot(ku_tx_slot), .tx_samp_slot(ku_tx_samp_slot), .tx_slot_oob(2'd0), .tx_cs(1'b0), .tx_vs(1'b0),
		.tx_mask(4'h1), .tx_coord(640'd0), .tx_off(12'd0),
		.tx_tag(ku_tx_tag), .tx_last(1'b1),
		.tr_valid(ku_tr_valid), .tr_ready(1'b1), .tr_tag(ku_tr_tag), .tr_data(ku_tr_data), .tr_last(ku_tr_last),
		.req_valid(ku_req_valid), .req_ready(1'b1), .req_write(ku_req_write),
		.req_line(ku_req_line), .req_be(ku_req_be), .req_wdata(ku_req_wdata), .req_tag(ku_req_tag),
		.rsp_valid(ku_rsp_valid), .rsp_write(1'b0), .rsp_tag(ku_rsp_tag),
		.rsp_rdata(ku_rsp_rdata), .rsp_error(1'b0),
		.dt_fault(ku_dt_fault), .dt_fault_addr(ku_dt_fault_addr)
	);

	/* Descriptor tables in simulated memory */
	reg [255:0] fs_tex   [0:63];
	reg [127:0] fs_samp  [0:63];
	reg [255:0] cs_tex   [0:31];
	reg [127:0] cs_samp  [0:31];
	reg [255:0] set1_tex [0:15];
	reg [255:0] ku_tex   [0:31];
	reg [127:0] ku_samp  [0:15];

	integer tex_reqs = 0;
	integer samp_reqs = 0;
	integer ycbcr_reqs = 0;
	integer faults_seen = 0;
	reg [63:0] last_fault_addr = 64'd0;
	reg [127:0] last_tr_px = 128'd0;

	integer ku_tex_reqs = 0;
	integer ku_samp_reqs = 0;
	integer ku_faults_seen = 0;
	reg [63:0] ku_last_fault_addr = 64'd0;
	reg [127:0] ku_last_tr_px = 128'd0;

	/* Synthetic texel memory:
	 * Base address 0x0040_0000 + id * 0x0001_0000:
	 *   offset < 0x4000 (mip 0): RGBA8 = {8'hFF, id*7+1, id*5+2, id*3+3}
	 *   0x4000..0x4FFF (mip 1):  RGBA8 = {8'hFF, 8'hAA,  id*5+2, 8'h11}
	 *   >= 0x5000 (mip 2):       RGBA8 = {8'hFF, 8'h55,  8'h66,  id*3+3}
	 * Address bit 4..0 = pixel x inside 16x16 mip2: if x == 3 (0x500C) return special MCE tag.
	 */
	function [31:0] texel_for_id(input [7:0] id, input [15:0] off16);
		begin
			if (off16 >= 16'h5000)
				texel_for_id = {8'hFF, 8'h55, 8'h66, id};
			else if (off16 >= 16'h4000)
				texel_for_id = {8'hFF, 8'hAA, id, 8'h11};
			else
				texel_for_id = {8'hFF, (id + 8'd10), (id + 8'd20), (id + 8'd30)};
		end
	endfunction

	function [31:0] u8_to_fp32(input [7:0] v);
		reg [63:0] db;
		integer exp;
		reg [22:0] frac;
		reg guard, sticky;
		begin
			if (v == 8'd0)
				u8_to_fp32 = 32'd0;
			else if (v == 8'd255)
				u8_to_fp32 = 32'h3F80_0000;
			else begin
				db     = $realtobits(v / 255.0);
				exp    = db[62:52] - 11'd1023 + 11'd127;
				frac   = db[51:29];
				guard  = db[28];
				sticky = |db[27:0];
				if (guard && (sticky || frac[0])) begin
					if (frac == 23'h7FFFFF) begin
						frac = 23'd0;
						exp  = exp + 1;
					end else
						frac = frac + 23'd1;
				end
				u8_to_fp32 = {1'b0, exp[7:0], frac};
			end
		end
	endfunction

	function [127:0] rgba8_to_fp32(input [31:0] p);
		begin
			rgba8_to_fp32 = {u8_to_fp32(p[31:24]), u8_to_fp32(p[23:16]),
			                 u8_to_fp32(p[15:8]),  u8_to_fp32(p[7:0])};
		end
	endfunction

	function [LB-1:0] read_mem_main(input [ADDR_W-LINE_SHIFT-1:0] line);
		reg [63:0] byte_a;
		reg [5:0]  idx6;
		reg [7:0]  tid;
		reg [15:0] off16;
		reg [31:0] px;
		begin
			byte_a = {24'd0, line, {LINE_SHIFT{1'b0}}};
			if (byte_a[63:16] == FS_TEX_VA[63:16]) begin
				idx6 = byte_a[10:5];
				read_mem_main = {fs_tex[{idx6[5:1], 1'b1}], fs_tex[{idx6[5:1], 1'b0}]};
			end else if (byte_a[63:16] == FS_SAMP_VA[63:16]) begin
				idx6 = byte_a[9:4];
				read_mem_main = {fs_samp[{idx6[5:2], 2'd3}], fs_samp[{idx6[5:2], 2'd2}],
				                 fs_samp[{idx6[5:2], 2'd1}], fs_samp[{idx6[5:2], 2'd0}]};
			end else if (byte_a[63:16] == CS_TEX_VA[63:16]) begin
				idx6 = byte_a[10:5];
				read_mem_main = {cs_tex[{idx6[4:1], 1'b1}], cs_tex[{idx6[4:1], 1'b0}]};
			end else if (byte_a[63:16] == CS_SAMP_VA[63:16]) begin
				idx6 = byte_a[9:4];
				read_mem_main = {cs_samp[{idx6[4:2], 2'd3}], cs_samp[{idx6[4:2], 2'd2}],
				                 cs_samp[{idx6[4:2], 2'd1}], cs_samp[{idx6[4:2], 2'd0}]};
			end else if (byte_a[63:16] == SET1_TEX_VA[63:16]) begin
				idx6 = byte_a[10:5];
				read_mem_main = {set1_tex[{idx6[3:1], 1'b1}], set1_tex[{idx6[3:1], 1'b0}]};
			end else if (byte_a[63:16] == YCBCR_VA[63:16]) begin
				read_mem_main = {LB{1'b0}};
			end else begin
				tid   = byte_a[23:16] - 8'h40;
				off16 = byte_a[15:0];
				px    = texel_for_id(tid, off16);
				/* At mip2 MCE pixel x=3 (off16=0x5000, word 3), place distinct marker */
				if (off16 == 16'h5000)
					read_mem_main = {{12{px}}, 32'hFFCC_BBAA, {3{px}}};
				else
					read_mem_main = {16{px}};
			end
		end
	endfunction

	function [LB-1:0] read_mem_ku(input [ADDR_W-LINE_SHIFT-1:0] line);
		reg [63:0] byte_a;
		reg [4:0]  idx5;
		reg [7:0]  tid;
		reg [31:0] px;
		begin
			byte_a = {24'd0, line, {LINE_SHIFT{1'b0}}};
			if (byte_a[63:16] == FS_TEX_VA[63:16]) begin
				idx5 = byte_a[9:5];
				read_mem_ku = {ku_tex[{idx5[4:1], 1'b1}], ku_tex[{idx5[4:1], 1'b0}]};
			end else if (byte_a[63:16] == FS_SAMP_VA[63:16]) begin
				idx5 = byte_a[8:4];
				read_mem_ku = {ku_samp[{idx5[3:2], 2'd3}], ku_samp[{idx5[3:2], 2'd2}],
				               ku_samp[{idx5[3:2], 2'd1}], ku_samp[{idx5[3:2], 2'd0}]};
			end else begin
				tid = byte_a[23:16] - 8'h40;
				px  = texel_for_id(tid, 16'd0);
				read_mem_ku = {16{px}};
			end
		end
	endfunction

	always @(posedge clk) begin
		rsp_valid <= 1'b0;
		rsp_error <= 1'b0;
		if (rst_n && req_valid) begin
			rsp_valid <= 1'b1;
			rsp_tag   <= req_tag;
			rsp_rdata <= read_mem_main(req_line);
			if (req_tag == 8'h80) begin
				tex_reqs <= tex_reqs + 1;
				rsp_error <= inject_tex_err;
			end else if (req_tag == 8'h81) begin
				samp_reqs <= samp_reqs + 1;
				rsp_error <= inject_samp_err;
			end else if (req_tag == 8'h82) begin
				ycbcr_reqs <= ycbcr_reqs + 1;
			end
		end
		if (rst_n && dt_fault) begin
			faults_seen     <= faults_seen + 1;
			last_fault_addr <= dt_fault_addr;
		end
		if (rst_n && tr_valid)
			last_tr_px <= tr_data[127:0];

		ku_rsp_valid <= 1'b0;
		if (rst_n && ku_req_valid) begin
			ku_rsp_valid <= 1'b1;
			ku_rsp_tag   <= ku_req_tag;
			ku_rsp_rdata <= read_mem_ku(ku_req_line);
			if (ku_req_tag == 8'h80)
				ku_tex_reqs <= ku_tex_reqs + 1;
			else if (ku_req_tag == 8'h81)
				ku_samp_reqs <= ku_samp_reqs + 1;
		end
		if (rst_n && ku_dt_fault) begin
			ku_faults_seen     <= ku_faults_seen + 1;
			ku_last_fault_addr <= ku_dt_fault_addr;
		end
		if (rst_n && ku_tr_valid)
			ku_last_tr_px <= ku_tr_data[127:0];
	end

	function [255:0] mk_tex(
		input [31:0] base_lo, input [7:0] fmt,
		input [15:0] w, input [15:0] h, input [3:0] levels,
		input [1:0] dim, input tbuf
	);
		reg [255:0] v;
		begin
			v = 256'd0;
			v[31:0]    = base_lo;
			v[63:32]   = 32'd0;
			v[79:64]   = w;
			v[95:80]   = h;
			v[111:96]  = 16'd1;
			v[119:112] = fmt;
			v[123:120] = levels;
			v[199:192] = 8'd1;
			v[201:200] = dim;
			v[214]     = tbuf;
			v[235:224] = {3'd5, 3'd4, 3'd3, 3'd2};
			mk_tex = v;
		end
	endfunction

	function [127:0] mk_samp(
		input [7:0] wrap_u, input [7:0] min_l, input [7:0] max_l,
		input [1:0] mm_mode, input ycc_en, input [3:0] ycc_idx
	);
		reg [127:0] s;
		begin
			s = 128'd0;
			s[31:24]   = wrap_u;
			s[39:32]   = 8'd2;
			s[47:40]   = 8'd2;
			s[87:80]   = min_l;
			s[95:88]   = max_l;
			s[103:96]  = 8'd1;
			s[122:121] = mm_mode;
			s[123]     = ycc_en;
			s[127:124] = ycc_idx;
			mk_samp = s;
		end
	endfunction

	function [639:0] mk_coord(input [31:0] u, input [31:0] v, input [31:0] lod);
		reg [159:0] l0;
		begin
			l0 = {32'd0, 32'd0, lod, v, u};
			mk_coord = {4{l0}};
		end
	endfunction

	task wr_st(input [9:0] idx, input [31:0] data);
		begin
			@(negedge clk);
			st_we = 1'b1; st_idx = idx; st_wdata = data;
			@(posedge clk);
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	task bind_tbl(input cs, input kind, input [2:0] bset, input [63:0] va, input [15:0] sz);
		begin
			@(negedge clk);
			desc_bind_valid = 1'b1; desc_bind_cs = cs; desc_bind_kind = kind;
			desc_bind_set = bset; desc_bind_va = va; desc_bind_size = sz;
			@(posedge clk);
			@(negedge clk);
			desc_bind_valid = 1'b0;
		end
	endtask

	task pulse_inval;
		begin
			@(negedge clk); desc_inval = 1'b1;
			@(posedge clk);
			@(negedge clk); desc_inval = 1'b0;
		end
	endtask

	task pulse_inv;
		begin
			@(negedge clk); inv = 1'b1;
			@(posedge clk);
			@(negedge clk); inv = 1'b0;
		end
	endtask

	task issue_q(
		input [7:0] op, input cs, input vs,
		input [15:0] tsl, input [15:0] ssl,
		input [639:0] crd, input [11:0] off, input [15:0] tag
	);
		integer to;
		begin
			@(negedge clk);
			tx_valid = 1'b1; tx_op = op; tx_cs = cs; tx_vs = vs;
			tx_slot = tsl; tx_samp_slot = ssl;
			tx_coord = crd; tx_off = off; tx_tag = tag;
			to = 0;
			@(posedge clk);
			while (!tx_ready && to < 500) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!tx_ready) begin
				$display("FAIL atg_tu_dt_cache: timeout waiting for tx_ready tag=%h", tag);
				$fatal(1);
			end
			@(negedge clk);
			tx_valid = 1'b0;
			to = 0;
			@(posedge clk);
			while (busy && to < 500) begin
				@(posedge clk);
				to = to + 1;
			end
			if (busy) begin
				$display("FAIL atg_tu_dt_cache: timeout waiting for !busy tag=%h", tag);
				$fatal(1);
			end
			repeat (2) @(posedge clk);
		end
	endtask

	task ku_bind_tbl(input kind, input [63:0] va, input [15:0] sz);
		begin
			@(negedge clk);
			ku_desc_bind_valid = 1'b1; ku_desc_bind_kind = kind;
			ku_desc_bind_va = va; ku_desc_bind_size = sz;
			@(posedge clk);
			@(negedge clk);
			ku_desc_bind_valid = 1'b0;
		end
	endtask

	task ku_issue_q(input [7:0] op, input [15:0] tsl, input [15:0] ssl, input [15:0] tag);
		integer to;
		begin
			@(negedge clk);
			ku_tx_valid = 1'b1; ku_tx_op = op; ku_tx_slot = tsl; ku_tx_samp_slot = ssl; ku_tx_tag = tag;
			to = 0;
			@(posedge clk);
			while (!ku_tx_ready && to < 500) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!ku_tx_ready) begin
				$display("FAIL atg_tu_dt_cache(ku): timeout tx_ready tag=%h", tag);
				$fatal(1);
			end
			@(negedge clk);
			ku_tx_valid = 1'b0;
			to = 0;
			@(posedge clk);
			while (ku_busy && to < 500) begin
				@(posedge clk);
				to = to + 1;
			end
			if (ku_busy) begin
				$display("FAIL atg_tu_dt_cache(ku): timeout !busy tag=%h", tag);
				$fatal(1);
			end
			repeat (2) @(posedge clk);
		end
	endtask

	integer errs = 0;
	integer i, n, r, t0, s0, f0;
	reg [127:0] exp_px;

	task check_px(input [8*24-1:0] lbl, input [127:0] got, input [127:0] exp);
		begin
			if (got !== exp) begin
				$display("FAIL atg_tu_dt_cache(%0s): got=%h exp=%h", lbl, got, exp);
				errs = errs + 1;
			end
		end
	endtask

	task check_reqs(input [8*24-1:0] lbl, input integer gt, input integer et, input integer gs, input integer es);
		begin
			if (gt !== et || gs !== es) begin
				$display("FAIL atg_tu_dt_cache(%0s): tex_reqs=%0d(exp %0d) samp_reqs=%0d(exp %0d)",
					lbl, gt, et, gs, es);
				errs = errs + 1;
			end
		end
	endtask

	task check_fault(
		input [8*24-1:0] lbl, input integer df, input integer ef,
		input [63:0] addr, input [63:0] eaddr
	);
		begin
			if (df !== ef || (ef != 0 && addr !== eaddr)) begin
				$display("FAIL atg_tu_dt_cache(%0s): faults=%0d(exp %0d) addr=%h(exp %h)",
					lbl, df, ef, addr, eaddr);
				errs = errs + 1;
			end
		end
	endtask

	initial begin
		for (i = 0; i < 64; i = i + 1) begin
			fs_tex[i]  = mk_tex(32'h0040_0000 + (i << 16), 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
			fs_samp[i] = mk_samp(8'd2, 8'h00, 8'hFF, 2'd0, 1'b0, 4'd0);
		end
		for (i = 0; i < 32; i = i + 1) begin
			cs_tex[i]  = mk_tex(32'h0040_0000 + ((i + 8'd80) << 16), 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
			cs_samp[i] = mk_samp(8'd2, 8'h00, 8'hFF, 2'd0, 1'b0, 4'd0);
			ku_tex[i]  = mk_tex(32'h0040_0000 + (i << 16), 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
		end
		for (i = 0; i < 16; i = i + 1) begin
			set1_tex[i] = mk_tex(32'h0040_0000 + ((i + 8'd120) << 16), 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
			ku_samp[i]  = mk_samp(8'd2, 8'h00, 8'hFF, 2'd0, 1'b0, 4'd0);
		end

		#35 rst_n = 1'b1;
		repeat (3) @(posedge clk);

		bind_tbl(1'b0, 1'b0, 3'd0, FS_TEX_VA,  16'd256);
		bind_tbl(1'b0, 1'b1, 3'd0, FS_SAMP_VA, 16'd128);
		bind_tbl(1'b0, 1'b0, 3'd1, SET1_TEX_VA, 16'd64);
		bind_tbl(1'b1, 1'b0, 3'd0, CS_TEX_VA,  16'd128);
		bind_tbl(1'b1, 1'b1, 3'd0, CS_SAMP_VA, 16'd64);

		/* 1. 1, 2, 4, 16 textures in order for 2 rounds: round 2 must have 0 desc requests */
		for (r = 0; r < 4; r = r + 1) begin
			n = (r == 0) ? 1 : (r == 1) ? 2 : (r == 2) ? 4 : 16;
			pulse_inval;
			t0 = tex_reqs; s0 = samp_reqs;
			for (i = 0; i < n; i = i + 1) begin
				issue_q(8'h00, 1'b0, 1'b0, i[15:0], i[15:0], 640'd0, 12'd0, 16'h0100 + i[15:0]);
				exp_px = rgba8_to_fp32(texel_for_id(i[7:0], 16'd0));
				check_px("seq_r1", last_tr_px, exp_px);
			end
			check_reqs("seq_r1_cnt", tex_reqs - t0, n, samp_reqs - s0, n);

			t0 = tex_reqs; s0 = samp_reqs;
			for (i = 0; i < n; i = i + 1) begin
				issue_q(8'h00, 1'b0, 1'b0, i[15:0], i[15:0], 640'd0, 12'd0, 16'h0200 + i[15:0]);
				exp_px = rgba8_to_fp32(texel_for_id(i[7:0], 16'd0));
				check_px("seq_r2", last_tr_px, exp_px);
			end
			check_reqs("seq_r2_cnt", tex_reqs - t0, 0, samp_reqs - s0, 0);
		end

		/* 2. Conflict misses: slot 3 vs 19, 3 vs 35, and set0 slot 3 vs set1 slot 8195 (0x2003) */
		pulse_inval;
		for (i = 0; i < 3; i = i + 1) begin
			t0 = tex_reqs; s0 = samp_reqs;
			issue_q(8'h00, 1'b0, 1'b0, 16'd3, 16'd3, 640'd0, 12'd0, 16'h0300 + i[15:0]);
			check_px("conf_3", last_tr_px, rgba8_to_fp32(texel_for_id(8'd3, 16'd0)));
			check_reqs("conf_3_cnt", tex_reqs - t0, 1, samp_reqs - s0, 1);

			t0 = tex_reqs; s0 = samp_reqs;
			issue_q(8'h00, 1'b0, 1'b0, 16'd19, 16'd19, 640'd0, 12'd0, 16'h0310 + i[15:0]);
			check_px("conf_19", last_tr_px, rgba8_to_fp32(texel_for_id(8'd19, 16'd0)));
			check_reqs("conf_19_cnt", tex_reqs - t0, 1, samp_reqs - s0, 1);
		end
		/* Upper tag bits: slot 35 (bit 5) and set 1 slot 3 (bit 13) */
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd35, 16'd19, 640'd0, 12'd0, 16'h0320);
		check_px("conf_35", last_tr_px, rgba8_to_fp32(texel_for_id(8'd35, 16'd0)));
		check_reqs("conf_35_cnt", tex_reqs - t0, 1, samp_reqs - s0, 0);

		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'h2003, 16'd19, 640'd0, 12'd0, 16'h0321);
		check_px("conf_set1_3", last_tr_px, rgba8_to_fp32(texel_for_id(8'd123, 16'd0)));
		check_reqs("conf_set1_3_cnt", tex_reqs - t0, 1, samp_reqs - s0, 0);

		/* 3. Same slot index across CS vs FS (tag bit cs) and VS vs FS (separate bank entries) */
		pulse_inval;
		for (i = 0; i < 2; i = i + 1) begin
			t0 = tex_reqs; s0 = samp_reqs;
			issue_q(8'h00, 1'b0, 1'b0, 16'd5, 16'd5, 640'd0, 12'd0, 16'h0400 + i[15:0]);
			check_px("fs_5", last_tr_px, rgba8_to_fp32(texel_for_id(8'd5, 16'd0)));
			check_reqs("fs_5_cnt", tex_reqs - t0, 1, samp_reqs - s0, 1);

			t0 = tex_reqs; s0 = samp_reqs;
			issue_q(8'h00, 1'b1, 1'b0, 16'd5, 16'd5, 640'd0, 12'd0, 16'h0410 + i[15:0]);
			check_px("cs_5", last_tr_px, rgba8_to_fp32(texel_for_id(8'd85, 16'd0)));
			check_reqs("cs_5_cnt", tex_reqs - t0, 1, samp_reqs - s0, 1);
		end
		/* VS vs FS: entry 5 (vs=0, slot=5) and entry 21 (vs=1, slot=21) must not collide */
		pulse_inval;
		issue_q(8'h00, 1'b0, 1'b0, 16'd5,  16'd5,  640'd0, 12'd0, 16'h0420);
		issue_q(8'h00, 1'b0, 1'b1, 16'd21, 16'd21, 640'd0, 12'd0, 16'h0421);
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd5,  16'd5,  640'd0, 12'd0, 16'h0422);
		check_px("fs_vs_fs5", last_tr_px, rgba8_to_fp32(texel_for_id(8'd5, 16'd0)));
		issue_q(8'h00, 1'b0, 1'b1, 16'd21, 16'd21, 640'd0, 12'd0, 16'h0423);
		check_px("fs_vs_vs21", last_tr_px, rgba8_to_fp32(texel_for_id(8'd21, 16'd0)));
		check_reqs("fs_vs_hit_cnt", tex_reqs - t0, 0, samp_reqs - s0, 0);
		/* Same slot 5 in FS and VS occupy separate entries (5 vs 21): warming VS slot 5 does not evict FS slot 5 */
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b1, 16'd5, 16'd5, 640'd0, 12'd0, 16'h0424);
		check_reqs("vs_5_miss", tex_reqs - t0, 1, samp_reqs - s0, 1);
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd5, 16'd5, 640'd0, 12'd0, 16'h0425);
		check_reqs("fs_5_still_hit", tex_reqs - t0, 0, samp_reqs - s0, 0);

		/* 4. Mismatched texture and sampler slot indices (including GHCI_TEX_LOD fields) */
		pulse_inval;
		fs_tex[2]  = mk_tex(32'h0042_0000, 8'h20, 16'd64, 16'd64, 4'd4, 2'd1, 1'b0);
		fs_samp[2] = mk_samp(8'd2, 8'h00, 8'hFF, 2'd0, 1'b0, 4'd0);
		fs_samp[6] = mk_samp(8'd4, 8'h20, 8'hFF, 2'd0, 1'b0, 4'd0);	/* MCE + min_lod=2.0 */
		fs_samp[9] = mk_samp(8'd2, 8'h00, 8'h10, 2'd0, 1'b0, 4'd0);	/* max_lod=1.0 */
		/* Warm all three pairings */
		issue_q(8'h00, 1'b0, 1'b0, 16'd2, 16'd2, mk_coord(32'hBE80_0000, 32'd0, 32'd0), 12'd0, 16'h0500);
		check_px("mism_2_2", last_tr_px, rgba8_to_fp32(texel_for_id(8'd2, 16'd0)));
		issue_q(8'h00, 1'b0, 1'b0, 16'd2, 16'd6, mk_coord(32'hBE80_0000, 32'd0, 32'd0), 12'd0, 16'h0501);
		check_px("mism_2_6", last_tr_px, rgba8_to_fp32(32'hFFCC_BBAA));
		issue_q(8'h00, 1'b0, 1'b0, 16'd2, 16'd9, mk_coord(32'hBE80_0000, 32'd0, 32'h4040_0000), 12'd0, 16'h0502);
		check_px("mism_2_9", last_tr_px, rgba8_to_fp32(texel_for_id(8'd2, 16'h4000)));
		/* Second round: all hits */
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd2, 16'd6, mk_coord(32'hBE80_0000, 32'd0, 32'd0), 12'd0, 16'h0503);
		check_px("mism_2_6_hit", last_tr_px, rgba8_to_fp32(32'hFFCC_BBAA));
		issue_q(8'h00, 1'b0, 1'b0, 16'd2, 16'd9, mk_coord(32'hBE80_0000, 32'd0, 32'h4040_0000), 12'd0, 16'h0504);
		check_px("mism_2_9_hit", last_tr_px, rgba8_to_fp32(texel_for_id(8'd2, 16'h4000)));
		issue_q(8'h00, 1'b0, 1'b0, 16'd2, 16'd2, mk_coord(32'hBE80_0000, 32'd0, 32'd0), 12'd0, 16'h0505);
		check_px("mism_2_2_hit", last_tr_px, rgba8_to_fp32(texel_for_id(8'd2, 16'd0)));
		check_reqs("mism_hit_cnt", tex_reqs - t0, 0, samp_reqs - s0, 0);
		/* VS mismatched slot */
		issue_q(8'h00, 1'b0, 1'b1, 16'd2, 16'd6, mk_coord(32'hBE80_0000, 32'd0, 32'd0), 12'd0, 16'h0506);
		check_px("mism_vs_2_6", last_tr_px, rgba8_to_fp32(32'hFFCC_BBAA));

		/* 5. Invalidation sources: desc_bind_valid, desc_inval, inv, legacy STATE write (FS & VS), YCbCr table write */
		/* 5a. desc_bind_valid */
		fs_tex[4] = mk_tex(32'h0044_0000, 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
		issue_q(8'h00, 1'b0, 1'b0, 16'd4, 16'd4, 640'd0, 12'd0, 16'h0600);
		check_px("inv_bind_pre", last_tr_px, rgba8_to_fp32(texel_for_id(8'd4, 16'd0)));
		fs_tex[4] = mk_tex(32'h0054_0000, 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
		bind_tbl(1'b0, 1'b0, 3'd0, FS_TEX_VA, 16'd256);
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd4, 16'd4, 640'd0, 12'd0, 16'h0601);
		check_px("inv_bind_post", last_tr_px, rgba8_to_fp32(texel_for_id(8'h14, 16'd0)));
		check_reqs("inv_bind_cnt", tex_reqs - t0, 1, samp_reqs - s0, 1);

		/* 5b. desc_inval */
		fs_tex[4] = mk_tex(32'h0055_0000, 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
		pulse_inval;
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd4, 16'd4, 640'd0, 12'd0, 16'h0602);
		check_px("inv_dinval_post", last_tr_px, rgba8_to_fp32(texel_for_id(8'h15, 16'd0)));
		check_reqs("inv_dinval_cnt", tex_reqs - t0, 1, samp_reqs - s0, 1);

		/* 5c. inv */
		fs_tex[4] = mk_tex(32'h0056_0000, 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
		pulse_inv;
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd4, 16'd4, 640'd0, 12'd0, 16'h0603);
		check_px("inv_l1_post", last_tr_px, rgba8_to_fp32(texel_for_id(8'h16, 16'd0)));
		check_reqs("inv_l1_cnt", tex_reqs - t0, 1, samp_reqs - s0, 1);

		/* 5d. legacy STATE write (FS slot range 0x090..0x18F) */
		fs_tex[4] = mk_tex(32'h0057_0000, 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
		wr_st(10'h0D0, 32'hDEAD_BEEF);
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd4, 16'd4, 640'd0, 12'd0, 16'h0604);
		check_px("inv_leg_fs_post", last_tr_px, rgba8_to_fp32(texel_for_id(8'h17, 16'd0)));
		check_reqs("inv_leg_fs_cnt", tex_reqs - t0, 1, samp_reqs - s0, 1);

		/* 5e. legacy STATE write (VS slot range 0x200..0x2FF) */
		fs_tex[4] = mk_tex(32'h0058_0000, 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
		wr_st(10'h240, 32'hCAFE_BABE);
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd4, 16'd4, 640'd0, 12'd0, 16'h0605);
		check_px("inv_leg_vs_post", last_tr_px, rgba8_to_fp32(texel_for_id(8'h18, 16'd0)));
		check_reqs("inv_leg_vs_cnt", tex_reqs - t0, 1, samp_reqs - s0, 1);

		/* 5f. YCbCr table VA write (0x1F6): invalidates sampler cache, preserves texture cache */
		wr_st(10'h1F6, YCBCR_VA[31:0]);
		wr_st(10'h1F7, YCBCR_VA[63:32]);
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd4, 16'd4, 640'd0, 12'd0, 16'h0606);
		check_reqs("inv_ycc_tbl_cnt", tex_reqs - t0, 0, samp_reqs - s0, 1);

		/* 6. Descriptor fault and bus error must not leave entry valid (other entries stay valid) */
		pulse_inval;
		issue_q(8'h00, 1'b0, 1'b0, 16'd1, 16'd1, 640'd0, 12'd0, 16'h0700);
		/* 6a. Texture fault on slot 7 -> fix -> refetch succeeds */
		fs_tex[7] = mk_tex(32'h0047_0000, 8'h20, 16'd0, 16'd16, 4'd1, 2'd1, 1'b0);
		f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd7, 16'd1, 640'd0, 12'd0, 16'h0701);
		check_fault("tex_fault_7", faults_seen - f0, 1, last_fault_addr, FS_TEX_VA + 64'd7 * 64'd32);
		fs_tex[7] = mk_tex(32'h0047_0000, 8'h20, 16'd16, 16'd16, 4'd1, 2'd1, 1'b0);
		t0 = tex_reqs; s0 = samp_reqs; f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd7, 16'd1, 640'd0, 12'd0, 16'h0702);
		check_fault("tex_fix_7", faults_seen - f0, 0, last_fault_addr, 64'd0);
		check_reqs("tex_fix_7_cnt", tex_reqs - t0, 1, samp_reqs - s0, 0);
		check_px("tex_fix_7_px", last_tr_px, rgba8_to_fp32(texel_for_id(8'd7, 16'd0)));
		/* Slot 1 must still be valid */
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd1, 16'd1, 640'd0, 12'd0, 16'h0703);
		check_reqs("slot1_survive", tex_reqs - t0, 0, samp_reqs - s0, 0);

		/* 6b. Texture bus error (rsp_error=1) on slot 8 (evicting previously cached slot 8!) */
		issue_q(8'h00, 1'b0, 1'b0, 16'd8, 16'd1, 640'd0, 12'd0, 16'h0704);
		inject_tex_err = 1'b1;
		f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd24, 16'd1, 640'd0, 12'd0, 16'h0705);
		inject_tex_err = 1'b0;
		check_fault("tex_berr_24", faults_seen - f0, 0, last_fault_addr, 64'd0);
		/* Entry 8 must NOT still hold old slot 8 as valid! */
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd8, 16'd1, 640'd0, 12'd0, 16'h0706);
		check_reqs("tex_berr_evict", tex_reqs - t0, 1, samp_reqs - s0, 0);
		check_px("tex_berr_px", last_tr_px, rgba8_to_fp32(texel_for_id(8'd8, 16'd0)));

		/* 6c. Sampler fault on slot 7 -> fix -> refetch succeeds */
		fs_samp[7] = mk_samp(8'd7, 8'h00, 8'hFF, 2'd0, 1'b0, 4'd0);
		f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd1, 16'd7, 640'd0, 12'd0, 16'h0707);
		check_fault("samp_fault_7", faults_seen - f0, 1, last_fault_addr, FS_SAMP_VA + 64'd7 * 64'd16);
		fs_samp[7] = mk_samp(8'd2, 8'h00, 8'hFF, 2'd0, 1'b0, 4'd0);
		t0 = tex_reqs; s0 = samp_reqs; f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd1, 16'd7, 640'd0, 12'd0, 16'h0708);
		check_fault("samp_fix_7", faults_seen - f0, 0, last_fault_addr, 64'd0);
		check_reqs("samp_fix_7_cnt", tex_reqs - t0, 0, samp_reqs - s0, 1);

		/* 6d. Sampler bus error (rsp_error=1) on slot 24 evicting slot 8 */
		issue_q(8'h00, 1'b0, 1'b0, 16'd1, 16'd8, 640'd0, 12'd0, 16'h0709);
		inject_samp_err = 1'b1;
		f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd1, 16'd24, 640'd0, 12'd0, 16'h070A);
		inject_samp_err = 1'b0;
		check_fault("samp_berr_24", faults_seen - f0, 0, last_fault_addr, 64'd0);
		t0 = tex_reqs; s0 = samp_reqs;
		issue_q(8'h00, 1'b0, 1'b0, 16'd1, 16'd8, 640'd0, 12'd0, 16'h070B);
		check_reqs("samp_berr_evict", tex_reqs - t0, 0, samp_reqs - s0, 1);

		/* 7. Per-entry attributes (texel buffer, Y'CbCr, min/max) on miss & hit + exact fault address */
		pulse_inval;
		fs_tex[0]  = mk_tex(32'h0040_0000, 8'h20, 16'd256, 16'd0,  4'd1, 2'd0, 1'b1);	/* texel buffer */
		fs_tex[1]  = mk_tex(32'h0041_0000, 8'h20, 16'd16,  16'd16, 4'd1, 2'd1, 1'b0);	/* RGBA8 UNORM (mm ok) */
		fs_tex[2]  = mk_tex(32'h0042_0000, 8'h5A, 16'd16,  16'd16, 4'd1, 2'd1, 1'b0);	/* R32G32_UINT (no mm) */
		fs_tex[3]  = mk_tex(32'h0043_0000, 8'hD0, 16'd16,  16'd16, 4'd1, 2'd1, 1'b0);	/* YCbCr */
		fs_tex[18] = mk_tex(32'h0052_0000, 8'h5A, 16'd16,  16'd16, 4'd1, 2'd1, 1'b0);	/* R32G32_UINT (slot 18) */
		fs_samp[0] = mk_samp(8'd2, 8'h00, 8'hFF, 2'd0, 1'b0, 4'd0);			/* normal */
		fs_samp[1] = mk_samp(8'd2, 8'h00, 8'hFF, 2'd1, 1'b0, 4'd0);			/* min/max */
		fs_samp[2] = mk_samp(8'd2, 8'h00, 8'hFF, 2'd0, 1'b1, 4'd0);			/* YCbCr idx 0 */
		fs_samp[5] = mk_samp(8'd2, 8'h00, 8'hFF, 2'd2, 1'b0, 4'd0);			/* min/max slot 5 */
		fs_samp[6] = mk_samp(8'd2, 8'h00, 8'hFF, 2'd0, 1'b1, 4'd1);			/* YCbCr idx 1 slot 6 */

		/* 7a. Texel buffer fault on MISS -> texture address */
		f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd0, 16'd1, 640'd0, 12'd0, 16'h0800);
		check_fault("tbuf_miss_fault", faults_seen - f0, 1, last_fault_addr, FS_TEX_VA + 64'd0);
		/* Warm tex=0 with valid texf -> no fault */
		f0 = faults_seen;
		issue_q(8'h02, 1'b0, 1'b0, 16'd0, 16'd0, 640'd0, 12'd0, 16'h0801);
		check_fault("tbuf_valid_texf", faults_seen - f0, 0, last_fault_addr, 64'd0);
		/* Texel buffer fault on HIT with sampler-requiring op -> texture address */
		t0 = tex_reqs; s0 = samp_reqs; f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd0, 16'd1, 640'd0, 12'd0, 16'h0802);
		check_reqs("tbuf_hit_cnt", tex_reqs - t0, 0, samp_reqs - s0, 0);
		check_fault("tbuf_hit_fault", faults_seen - f0, 1, last_fault_addr, FS_TEX_VA + 64'd0);
		/* Texel buffer fault on HIT with texf+offset -> texture address */
		t0 = tex_reqs; s0 = samp_reqs; f0 = faults_seen;
		issue_q(8'h02, 1'b0, 1'b0, 16'd0, 16'd1, 640'd0, 12'd1, 16'h0803);
		check_reqs("tbuf_off_hit_cnt", tex_reqs - t0, 0, samp_reqs - s0, 0);
		check_fault("tbuf_off_hit_fault", faults_seen - f0, 1, last_fault_addr, FS_TEX_VA + 64'd0);

		/* 7b. Min/Max valid & fault on all paths -> sampler address */
		f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd1, 16'd1, 640'd0, 12'd0, 16'h0810);	/* RGBA8 + mm: valid */
		issue_q(8'h00, 1'b0, 1'b0, 16'd2, 16'd0, 640'd0, 12'd0, 16'h0811);	/* R32G32_UINT + normal: valid */
		check_fault("mm_warm_valid", faults_seen - f0, 0, last_fault_addr, 64'd0);
		/* Both hit: tex=2 (no mm) + samp=1 (mm) -> fault @ samp 1 */
		t0 = tex_reqs; s0 = samp_reqs; f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd2, 16'd1, 640'd0, 12'd0, 16'h0812);
		check_reqs("mm_hit_cnt", tex_reqs - t0, 0, samp_reqs - s0, 0);
		check_fault("mm_hit_fault", faults_seen - f0, 1, last_fault_addr, FS_SAMP_VA + 64'd1 * 64'd16);
		/* Tex hit + samp miss: tex=2 (hit) + samp=5 (mm, miss) -> fault @ samp 5 */
		t0 = tex_reqs; s0 = samp_reqs; f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd2, 16'd5, 640'd0, 12'd0, 16'h0813);
		check_reqs("mm_smiss_cnt", tex_reqs - t0, 0, samp_reqs - s0, 1);
		check_fault("mm_smiss_fault", faults_seen - f0, 1, last_fault_addr, FS_SAMP_VA + 64'd5 * 64'd16);
		/* Tex miss + samp hit: tex=18 (no mm, miss) + samp=1 (hit) -> fault @ samp 1 */
		t0 = tex_reqs; s0 = samp_reqs; f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd18, 16'd1, 640'd0, 12'd0, 16'h0814);
		check_reqs("mm_tmiss_cnt", tex_reqs - t0, 1, samp_reqs - s0, 0);
		check_fault("mm_tmiss_fault", faults_seen - f0, 1, last_fault_addr, FS_SAMP_VA + 64'd1 * 64'd16);

		/* 7c. Y'CbCr valid & fault on all paths (including after DT_YCBCR_REQ) -> sampler address */
		f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd3, 16'd2, 640'd0, 12'd0, 16'h0820);	/* YCbCr + YCbCr samp: valid */
		check_fault("ycc_warm_valid", faults_seen - f0, 0, last_fault_addr, 64'd0);
		/* Both hit: tex=3 (YCbCr) + samp=0 (normal) -> fault @ samp 0 */
		t0 = tex_reqs; s0 = samp_reqs; f0 = faults_seen;
		issue_q(8'h00, 1'b0, 1'b0, 16'd3, 16'd0, 640'd0, 12'd0, 16'h0821);
		check_reqs("ycc_hit_cnt", tex_reqs - t0, 0, samp_reqs - s0, 0);
		check_fault("ycc_hit_fault", faults_seen - f0, 1, last_fault_addr, FS_SAMP_VA + 64'd0);
		/* Both hit: tex=3 (YCbCr) + samp=2 (YCbCr) with texf (op=2) -> fault @ samp 2 */
		t0 = tex_reqs; s0 = samp_reqs; f0 = faults_seen;
		issue_q(8'h02, 1'b0, 1'b0, 16'd3, 16'd2, 640'd0, 12'd0, 16'h0822);
		check_reqs("ycc_texf_cnt", tex_reqs - t0, 0, samp_reqs - s0, 0);
		check_fault("ycc_texf_fault", faults_seen - f0, 1, last_fault_addr, FS_SAMP_VA + 64'd2 * 64'd16);
		/* Tex hit + samp miss + DT_YCBCR_REQ: tex=3 + samp=6 (conv_idx=1) with gather (op=8) -> fault @ samp 6 */
		t0 = tex_reqs; s0 = samp_reqs; f0 = faults_seen;
		issue_q(8'h08, 1'b0, 1'b0, 16'd3, 16'd6, 640'd0, 12'd0, 16'h0823);
		check_reqs("ycc_after_yreq_cnt", tex_reqs - t0, 0, samp_reqs - s0, 1);
		check_fault("ycc_after_yreq_flt", faults_seen - f0, 1, last_fault_addr, FS_SAMP_VA + 64'd6 * 64'd16);

		/* 8. Board-config (ONE_TAP=1): 16-entry caching, ONE_TAP gather & tbuf fault addresses */
		ku_tex[0] = mk_tex(32'h0040_0000, 8'h20, 16'd256, 16'd0, 4'd1, 2'd0, 1'b1);
		ku_bind_tbl(1'b0, FS_TEX_VA,  16'd128);
		ku_bind_tbl(1'b1, FS_SAMP_VA, 16'd64);

		t0 = ku_tex_reqs; s0 = ku_samp_reqs;
		for (i = 1; i < 16; i = i + 1) begin
			ku_issue_q(8'h00, i[15:0], i[15:0], 16'h0900 + i[15:0]);
			check_px("ku_r1", ku_last_tr_px, rgba8_to_fp32(texel_for_id(i[7:0], 16'd0)));
		end
		check_reqs("ku_r1_cnt", ku_tex_reqs - t0, 15, ku_samp_reqs - s0, 15);
		t0 = ku_tex_reqs; s0 = ku_samp_reqs;
		for (i = 1; i < 16; i = i + 1) begin
			ku_issue_q(8'h00, i[15:0], i[15:0], 16'h0920 + i[15:0]);
			check_px("ku_r2", ku_last_tr_px, rgba8_to_fp32(texel_for_id(i[7:0], 16'd0)));
		end
		check_reqs("ku_r2_cnt", ku_tex_reqs - t0, 0, ku_samp_reqs - s0, 0);

		/* ONE_TAP gather fault on HIT -> sampler address */
		t0 = ku_tex_reqs; s0 = ku_samp_reqs; f0 = ku_faults_seen;
		ku_issue_q(8'h08, 16'd1, 16'd3, 16'h0940);
		check_reqs("ku_gath_hit_cnt", ku_tex_reqs - t0, 0, ku_samp_reqs - s0, 0);
		check_fault("ku_gath_hit_flt", ku_faults_seen - f0, 1, ku_last_fault_addr, FS_SAMP_VA + 64'd3 * 64'd16);
		/* ONE_TAP gather fault on MISS -> sampler address */
		f0 = ku_faults_seen;
		ku_issue_q(8'h08, 16'd17, 16'd7, 16'h0941);
		check_fault("ku_gath_miss_flt", ku_faults_seen - f0, 1, ku_last_fault_addr, FS_SAMP_VA + 64'd7 * 64'd16);
		/* Board texel buffer fault on MISS and HIT -> texture address */
		f0 = ku_faults_seen;
		ku_issue_q(8'h00, 16'd0, 16'd3, 16'h0942);
		check_fault("ku_tbuf_miss_flt", ku_faults_seen - f0, 1, ku_last_fault_addr, FS_TEX_VA + 64'd0);
		ku_issue_q(8'h02, 16'd0, 16'd0, 16'h0943);
		t0 = ku_tex_reqs; s0 = ku_samp_reqs; f0 = ku_faults_seen;
		ku_issue_q(8'h00, 16'd0, 16'd3, 16'h0944);
		check_reqs("ku_tbuf_hit_cnt", ku_tex_reqs - t0, 0, ku_samp_reqs - s0, 0);
		check_fault("ku_tbuf_hit_flt", ku_faults_seen - f0, 1, ku_last_fault_addr, FS_TEX_VA + 64'd0);

		if (errs != 0) begin
			$display("FAIL atg_tu_dt_cache: errs=%0d", errs);
			$fatal(1);
		end
		$display("PASS atg_tu_dt_cache");
		$finish;
	end
endmodule

`default_nettype wire
