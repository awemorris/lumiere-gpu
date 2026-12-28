/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_fetch_tb: atg_vf_fetch against amb_mem and a reference computed
 * here from the memory.  Random attribute sets (some disabled, every
 * format, strides 0..64, per-instance with divisors 0, 1, 2, 3, 7 and 255
 * and a FIRST_INSTANCE above 0) and random warps of 1..32 vertices; af_ready
 * is random (seeded).  Each af is checked in order (lane-major, attributes
 * ascending): attribute, lane, the format's bytes, af_last on the last
 * attribute of the warp's last vertex; a warp without enabled attributes
 * gives one af with af_last.  "addr" keeps attributes inside a line
 * (aligned bases, strides of 16 and formats of at most 16 bytes on 16-byte
 * boundaries); "cross" uses any byte alignment, so attributes cross lines.
 * CAPS[30]: "limit" gives the attributes VkFormats (ATTR_DST[31:24], sizes
 * from a table here, written from the Vulkan formats), the range check
 * (ATTR_DESC[21]) on some of them and ATTR_LIMIT[k] near stride * element +
 * size (small indices so that elements hit the boundary); an attribute past
 * its limit must come with af_oob (its bytes unchecked).  "limit0": the
 * check on with a limit of 0 bytes: every af has af_oob and no request is
 * made.  "size12": R32G32B32 (12 bytes) at any alignment.  "limit32":
 * limits of 2 GiB and more, elements of 1 and 16 bytes that end one byte
 * before, at and one byte past the limit, and offsets or ends of 2^32 and
 * more; an element out of range makes no request.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_fetch_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg st_we = 1'b0;
	reg [8:0] st_idx = 0;
	reg [31:0] st_wdata = 0;
	reg vb_valid = 1'b0;
	reg [31:0] vb_index = 0, vb_inst = 0;
	reg [4:0] vb_lane = 0;
	reg vb_last = 1'b0;
	reg af_ready = 1'b0;
	reg sel_64 = 1'b0;
	reg sel_40 = 1'b0;

	/* 32-byte DUT & memory signals */
	wire vb32_ready, af32_valid, af32_last, af32_oob, busy32;
	wire [3:0] af32_attr;
	wire [4:0] af32_lane;
	wire [127:0] af32_raw;
	wire req32_valid, req32_ready, req32_write, rsp32_valid, rsp32_write, rsp32_error;
	wire [26:0] req32_line;
	wire [31:0] req32_be;
	wire [255:0] req32_wdata, rsp32_rdata;
	wire [7:0] req32_tag, rsp32_tag;

	/* 64-byte DUT & memory signals (KC705 configuration) */
	wire vb64_ready, af64_valid, af64_last, af64_oob, busy64;
	wire [3:0] af64_attr;
	wire [4:0] af64_lane;
	wire [127:0] af64_raw;
	wire req64_valid, req64_ready, req64_write, rsp64_valid, rsp64_write, rsp64_error;
	wire [25:0] req64_line;
	wire [63:0] req64_be;
	wire [511:0] req64_wdata, rsp64_rdata;
	wire [7:0] req64_tag, rsp64_tag;

	/* 40-bit 64-byte DUT signals (XCKU5P board configuration) */
	wire vb40_ready, af40_valid, af40_last, af40_oob, busy40;
	wire [3:0] af40_attr;
	wire [4:0] af40_lane;
	wire [127:0] af40_raw;
	wire req40_valid, req40_write;
	reg  req40_ready = 1'b1;
	wire [33:0] req40_line;
	wire [63:0] req40_be;
	wire [511:0] req40_wdata;
	wire [7:0] req40_tag;
	reg  rsp40_valid = 1'b0;
	reg  [7:0] rsp40_tag = 8'd0;
	reg  [511:0] rsp40_rdata = 512'd0;

	/* Common interface muxed by sel_40 / sel_64 */
	wire vb_ready = sel_40 ? vb40_ready : (sel_64 ? vb64_ready : vb32_ready);
	wire busy     = sel_40 ? busy40     : (sel_64 ? busy64     : busy32);
	wire af_valid = sel_40 ? af40_valid : (sel_64 ? af64_valid : af32_valid);
	wire [3:0] af_attr = sel_40 ? af40_attr : (sel_64 ? af64_attr : af32_attr);
	wire [4:0] af_lane = sel_40 ? af40_lane : (sel_64 ? af64_lane : af32_lane);
	wire [127:0] af_raw = sel_40 ? af40_raw : (sel_64 ? af64_raw : af32_raw);
	wire af_oob = sel_40 ? af40_oob : (sel_64 ? af64_oob : af32_oob);
	wire af_last = sel_40 ? af40_last : (sel_64 ? af64_last : af32_last);

	wire vb32_valid = vb_valid && !sel_64 && !sel_40;
	wire vb64_valid = vb_valid &&  sel_64 && !sel_40;
	wire vb40_valid = vb_valid &&  sel_40;
	wire af32_ready = af_ready && !sel_64 && !sel_40;
	wire af64_ready = af_ready &&  sel_64 && !sel_40;
	wire af40_ready = af_ready &&  sel_40;

	atg_vf_fetch #(.ADDR_W(32), .LINE_BYTES(32), .LINE_SHIFT(5)) dut (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx),
		.st_wdata(st_wdata), .sess_abort(1'b0), .vb_valid(vb32_valid), .vb_ready(vb32_ready), .vb_index(vb_index),
		.vb_inst(vb_inst), .vb_lane(vb_lane), .vb_last(vb_last), .af_valid(af32_valid),
		.af_ready(af32_ready), .af_attr(af32_attr), .af_lane(af32_lane), .af_raw(af32_raw),
		.af_oob(af32_oob), .af_last(af32_last), .busy(busy32),
		.req_valid(req32_valid), .req_ready(req32_ready), .req_write(req32_write),
		.req_line(req32_line), .req_be(req32_be), .req_wdata(req32_wdata), .req_tag(req32_tag),
		.rsp_valid(rsp32_valid), .rsp_write(rsp32_write), .rsp_tag(rsp32_tag),
		.rsp_rdata(rsp32_rdata), .rsp_error(rsp32_error));

	amb_mem #(.ADDR_W(32), .LINE_BYTES(32), .LINE_SHIFT(5), .MEM_WORDS(8192), .SEED(7)) mem (
		.clk(clk), .rst_n(rst_n),
		.req_valid(req32_valid), .req_ready(req32_ready), .req_write(req32_write),
		.req_line(req32_line), .req_be(req32_be), .req_wdata(req32_wdata), .req_tag(req32_tag),
		.rsp_valid(rsp32_valid), .rsp_write(rsp32_write), .rsp_tag(rsp32_tag),
		.rsp_rdata(rsp32_rdata), .rsp_error(rsp32_error));

	atg_vf_fetch #(.ADDR_W(32), .LINE_BYTES(64), .LINE_SHIFT(6)) dut64 (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx),
		.st_wdata(st_wdata), .sess_abort(1'b0), .vb_valid(vb64_valid), .vb_ready(vb64_ready), .vb_index(vb_index),
		.vb_inst(vb_inst), .vb_lane(vb_lane), .vb_last(vb_last), .af_valid(af64_valid),
		.af_ready(af64_ready), .af_attr(af64_attr), .af_lane(af64_lane), .af_raw(af64_raw),
		.af_oob(af64_oob), .af_last(af64_last), .busy(busy64),
		.req_valid(req64_valid), .req_ready(req64_ready), .req_write(req64_write),
		.req_line(req64_line), .req_be(req64_be), .req_wdata(req64_wdata), .req_tag(req64_tag),
		.rsp_valid(rsp64_valid), .rsp_write(rsp64_write), .rsp_tag(rsp64_tag),
		.rsp_rdata(rsp64_rdata), .rsp_error(rsp64_error));

	amb_mem #(.ADDR_W(32), .LINE_BYTES(64), .LINE_SHIFT(6), .MEM_WORDS(8192), .SEED(13)) mem64 (
		.clk(clk), .rst_n(rst_n),
		.req_valid(req64_valid), .req_ready(req64_ready), .req_write(req64_write),
		.req_line(req64_line), .req_be(req64_be), .req_wdata(req64_wdata), .req_tag(req64_tag),
		.rsp_valid(rsp64_valid), .rsp_write(rsp64_write), .rsp_tag(rsp64_tag),
		.rsp_rdata(rsp64_rdata), .rsp_error(rsp64_error));

	atg_vf_fetch #(.ADDR_W(40), .LINE_BYTES(64), .LINE_SHIFT(6)) dut40 (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx),
		.st_wdata(st_wdata), .sess_abort(1'b0), .vb_valid(vb40_valid), .vb_ready(vb40_ready), .vb_index(vb_index),
		.vb_inst(vb_inst), .vb_lane(vb_lane), .vb_last(vb_last), .af_valid(af40_valid),
		.af_ready(af40_ready), .af_attr(af40_attr), .af_lane(af40_lane), .af_raw(af40_raw),
		.af_oob(af40_oob), .af_last(af40_last), .busy(busy40),
		.req_valid(req40_valid), .req_ready(req40_ready), .req_write(req40_write),
		.req_line(req40_line), .req_be(req40_be), .req_wdata(req40_wdata), .req_tag(req40_tag),
		.rsp_valid(rsp40_valid), .rsp_write(1'b0), .rsp_tag(rsp40_tag),
		.rsp_rdata(rsp40_rdata), .rsp_error(1'b0));

	/* 2-cycle behavioral 40-bit responder encoding req40_line into returned words */
	reg        q40_v0, q40_v1;
	reg [7:0]  q40_t0, q40_t1;
	reg [33:0] q40_l0, q40_l1;
	integer    wi40;
	function [31:0] word40;
		input [33:0] ln;
		input [3:0]  widx;
		word40 = {ln[33:26], ln[19:0], widx};
	endfunction
	always @(posedge clk) begin
		if (!rst_n) begin
			q40_v0 <= 1'b0; q40_v1 <= 1'b0;
			q40_t0 <= 8'd0; q40_t1 <= 8'd0;
			q40_l0 <= 34'd0; q40_l1 <= 34'd0;
			rsp40_valid <= 1'b0;
			rsp40_tag   <= 8'd0;
			rsp40_rdata <= 512'd0;
			req40_ready <= 1'b1;
		end else begin
			req40_ready <= ($random(seed) & 3) != 0;
			q40_v0 <= req40_valid && req40_ready;
			q40_t0 <= req40_tag;
			q40_l0 <= req40_line;
			q40_v1 <= q40_v0;
			q40_t1 <= q40_t0;
			q40_l1 <= q40_l0;
			rsp40_valid <= q40_v1;
			rsp40_tag   <= q40_t1;
			for (wi40 = 0; wi40 < 16; wi40 = wi40 + 1)
				rsp40_rdata[32*wi40 +: 32] <= word40(q40_l1, wi40[3:0]);
		end
	end

	integer seed, i, errs, sect_errs, xn, xg, tmo, w, irange, nreq;
	reg [31:0] r_val;
	reg [31:0] finst;
	reg [31:0] a_base [0:15];
	reg [7:0]  a_base_hi [0:15];
	reg [15:0] a_stride [0:15];
	reg [3:0] a_fmt [0:15];
	reg a_inst [0:15];
	reg a_chk [0:15];
	reg [7:0] a_div [0:15];
	reg [7:0] a_dst [0:15];
	reg [7:0] a_vk [0:15];
	reg [31:0] a_lim [0:15];
	/* expected af */
	reg [3:0] x_attr [0:4095];
	reg [4:0] x_lane [0:4095];
	reg [127:0] x_raw [0:4095];
	reg [4:0] x_size [0:4095];
	reg x_last [0:4095];
	reg x_oob [0:4095];

	task st_put;
		input [8:0] i_;
		input [31:0] val;
		begin
			st_we <= 1'b1;
			st_idx <= i_;
			st_wdata <= val;
			@(posedge clk);
			st_we <= 1'b0;
		end
	endtask

	function [7:0] mbyte40;
		input [39:0] a40;
		reg [31:0] wd;
		begin
			wd = word40(a40[39:6], a40[5:2]);
			mbyte40 = wd >> (8 * a40[1:0]);
		end
	endfunction

	function [7:0] mbyte;
		input [31:0] a;
		reg [31:0] wd;
		begin
			wd = sel_64 ? mem64.peek(a & ~32'd3) : mem.peek(a & ~32'd3);
			mbyte = wd >> (8 * (a & 3));
		end
	endfunction

	function [4:0] fsize;
		input [3:0] f;
		case (f)
		4'd1, 4'd7, 4'd9: fsize = 5'd8;
		4'd2: fsize = 5'd12;
		4'd3: fsize = 5'd16;
		default: fsize = 5'd4;
		endcase
	endfunction

	/* Bytes of the GhciFormats the test uses; 0xA0 (unpopulated),
	 * 0xFF (GHCI_FMT_INVALID) and 0x90 (a compressed block) read 4 bytes. */
	function [4:0] vksize;
		input [7:0] f;
		case (f)
		8'h10, 8'h13: vksize = 5'd1;			/* R8_UNORM, R8_SINT */
		8'h18, 8'h1B, 8'h30, 8'h70: vksize = 5'd2;	/* R8G8, R16_UNORM, D16 */
		8'h40, 8'h44, 8'h5A: vksize = 5'd8;		/* R16G16B16A16, R32G32 */
		8'h62, 8'h63, 8'h64: vksize = 5'd12;	/* R32G32B32 */
		8'h6A, 8'h6C: vksize = 5'd16;		/* R32G32B32A32 */
		default: vksize = 5'd4;	/* 0x20, 0x28, 0x23, 0x04, 0x38, 0x52, 0x54, 0x74; 0xA0, 0x90, 0xFF */
		endcase
	endfunction

	/* Push the expected af of one accepted vertex. */
	task expect_vertex;
		input [31:0] idx, inst;
		input [4:0] lane;
		input last;
		integer k, b, nk;
		reg [31:0] e, a;
		reg [39:0] a40;
		reg [127:0] r;
		begin
			nk = 0;
			for (k = 0; k < 16; k = k + 1)
				if (a_dst[k] != 8'd0 || a_vk[k] != 8'd0)
					nk = nk + 1;
			for (k = 0; k < 16; k = k + 1)
				if (a_dst[k] != 8'd0 || a_vk[k] != 8'd0) begin
					if (!a_inst[k])
						e = idx;
					else if (a_div[k] == 8'd0)
						e = finst;
					else
						e = finst + (inst - finst) / a_div[k];
					a = a_base[k] + e * a_stride[k];
					a40 = {a_base_hi[k], a_base[k]} + {8'd0, e * a_stride[k]};
					r = 128'd0;
					for (b = 0; b < 16; b = b + 1)
						r[8 * b +: 8] = sel_40 ? mbyte40(a40 + {35'd0, b[4:0]}) : mbyte(a + b);
					x_attr[xn] = k;
					x_lane[xn] = lane;
					x_raw[xn] = r;
					x_size[xn] = a_vk[k] != 8'd0 ? vksize(a_vk[k]) : fsize(a_fmt[k]);
					x_oob[xn] = a_chk[k] && {32'd0, e} * {48'd0, a_stride[k]} +
						{59'd0, x_size[xn]} > {32'd0, a_lim[k]};
					nk = nk - 1;
					x_last[xn] = last && nk == 0;
					xn = xn + 1;
				end
			nk = 0;
			for (k = 0; k < 16; k = k + 1)
				if (a_dst[k] != 8'd0 || a_vk[k] != 8'd0)
					nk = nk + 1;
			if (last && nk == 0) begin
				x_attr[xn] = 4'd0;
				x_lane[xn] = lane;
				x_raw[xn] = 128'd0;
				x_size[xn] = 5'd0;
				x_oob[xn] = 1'b0;
				x_last[xn] = 1'b1;
				xn = xn + 1;
			end
		end
	endtask

	reg [127:0] m;
	reg last_oob;	/* af_oob of the newest af */
	always @(posedge clk) begin
		if (vb_valid && vb_ready)
			expect_vertex(vb_index, vb_inst, vb_lane, vb_last);
		if (af_valid && af_ready) begin
			m = x_size[xg] == 5'd16 ? {128{1'b1}} : ({128{1'b1}} >> (128 - 8 * x_size[xg]));
			if (xg >= xn) begin
				$display("FAIL atg_vf_fetch: af %0d beyond %0d", xg, xn);
				errs = errs + 1;
			end else if (af_attr !== x_attr[xg] || af_lane !== x_lane[xg] ||
				af_last !== x_last[xg] || af_oob !== x_oob[xg] ||
				(!x_oob[xg] && (af_raw & m) !== (x_raw[xg] & m))) begin
				$display("FAIL atg_vf_fetch: af %0d attr %0d lane %0d last %b oob %b raw %h, want %0d %0d %b %b %h",
					xg, af_attr, af_lane, af_last, af_oob, af_raw & m, x_attr[xg],
					x_lane[xg], x_last[xg], x_oob[xg], x_raw[xg] & m);
				errs = errs + 1;
			end
			last_oob = af_oob;
			xg = xg + 1;
		end
		af_ready <= ($random(seed) & 3) != 0;
		if (sel_40 ? (req40_valid && req40_ready) : (sel_64 ? (req64_valid && req64_ready) : (req32_valid && req32_ready)))
			nreq = nreq + 1;
	end

	/* A random attribute set; crossing: any byte alignment; mode 0 the
	 * earlier formats, 1 VkFormats and limits, 2 limits of 0 bytes, 3
	 * R32G32B32. */
	localparam integer NVK = 24;
	reg [7:0] vks [0:NVK-1];
	task setup;
		input crossing;
		input integer nen;
		input integer mode;
		integer k;
		reg [31:0] r, r2;
		begin
			finst = $unsigned($random(seed)) % 20;
			st_put(9'h027, finst);
			for (k = 0; k < 16; k = k + 1) begin
				r = $random(seed);
				a_fmt[k] = $unsigned($random(seed)) % 10;
				if (crossing) begin
					a_base[k] = $unsigned($random(seed)) % 16384;
					a_stride[k] = $unsigned($random(seed)) % 65;
				end else begin
					a_base[k] = ($unsigned($random(seed)) % 1024) * 16;
					a_stride[k] = 16 * ($unsigned($random(seed)) % 5);
				end
				a_inst[k] = r[0] && r[1];
				case (r[4:2])
				3'd0: a_div[k] = 8'd0;
				3'd1, 3'd2: a_div[k] = 8'd1;
				3'd3: a_div[k] = 8'd2;
				3'd4: a_div[k] = 8'd3;
				3'd5: a_div[k] = 8'd7;
				default: a_div[k] = 8'd255;
				endcase
				a_dst[k] = ($unsigned($random(seed)) % 16) < nen ?
					{r[9:8], r[15:10] | 6'd1} : 8'd0;
				a_vk[k] = 8'd0;
				a_lim[k] = 32'd0;
				a_chk[k] = 1'b0;
				r2 = $random(seed);
				if (mode == 1 && a_dst[k] != 8'd0) begin
					a_vk[k] = vks[$unsigned(r2[15:0]) % NVK];
					if (r2[16] && r2[17])
						a_dst[k] = 8'd0;	/* r0, one component: still enabled */
				end else if (mode == 3 && a_dst[k] != 8'd0)
					a_vk[k] = 8'h62 + {6'd0, r2[17:16] % 2'd3};
				if (mode == 1 && r2[18]) begin
					/* near stride * R + size, R a small element */
					a_chk[k] = 1'b1;
					a_lim[k] = a_stride[k] * ($unsigned(r2[23:20]) % 8) +
						(a_vk[k] != 8'd0 ? vksize(a_vk[k]) : fsize(a_fmt[k])) + r2[25:24] - 2'd1;
				end else if (mode == 2)
					a_chk[k] = 1'b1;
				st_put(9'h030 + 2 * k, a_base[k]);
				st_put(9'h031 + 2 * k, {a_div[k], 2'd0, a_chk[k], a_inst[k], a_fmt[k], a_stride[k]});
				st_put(9'h1C0 + k, {a_vk[k], 16'd0, a_dst[k]});
				st_put(9'h1D0 + k, a_lim[k]);
			end
		end
	endtask

	task warp;
		input integer nv;
		integer v;
		begin
			for (v = 0; v < nv; v = v + 1) begin
				vb_valid <= 1'b1;
				vb_index <= $unsigned($random(seed)) % irange;
				vb_inst <= finst + $unsigned($random(seed)) % (irange < 40 ? irange : 40);
				vb_lane <= v;
				vb_last <= v == nv - 1;
				@(negedge clk);
				while (!vb_ready)
					@(negedge clk);
				@(posedge clk);
				vb_valid <= 1'b0;
				if ($random(seed) & 1)
					@(posedge clk);
			end
			@(negedge clk);
			tmo = 0;
			while ((busy || xg < xn) && tmo < 200000) begin
				@(negedge clk);
				tmo = tmo + 1;
			end
			if (tmo >= 200000 || xg != xn) begin
				$display("FAIL atg_vf_fetch: warp of %0d: %0d of %0d af", nv, xg, xn);
				errs = errs + 1;
			end
			xn = 0;
			xg = 0;
		end
	endtask

	task warp_seq;
		input integer nv;
		integer v;
		begin
			for (v = 0; v < nv; v = v + 1) begin
				vb_valid <= 1'b1;
				vb_index <= v;
				vb_inst <= 32'd0;
				vb_lane <= v;
				vb_last <= v == nv - 1;
				@(negedge clk);
				while (!vb_ready)
					@(negedge clk);
				@(posedge clk);
				vb_valid <= 1'b0;
				if ($random(seed) & 1)
					@(posedge clk);
			end
			@(negedge clk);
			tmo = 0;
			while ((busy || xg < xn) && tmo < 200000) begin
				@(negedge clk);
				tmo = tmo + 1;
			end
			if (tmo >= 200000 || xg != xn) begin
				$display("FAIL atg_vf_fetch: warp_seq of %0d: %0d of %0d af", nv, xg, xn);
				errs = errs + 1;
			end
			xn = 0;
			xg = 0;
		end
	endtask

	/* One vertex of index idx. */
	task warp_at;
		input [31:0] idx;
		begin
			vb_valid <= 1'b1;
			vb_index <= idx;
			vb_inst <= 32'd0;
			vb_lane <= 5'd0;
			vb_last <= 1'b1;
			@(negedge clk);
			while (!vb_ready)
				@(negedge clk);
			@(posedge clk);
			vb_valid <= 1'b0;
			@(negedge clk);
			tmo = 0;
			while ((busy || xg < xn) && tmo < 200000) begin
				@(negedge clk);
				tmo = tmo + 1;
			end
			if (tmo >= 200000 || xg != xn) begin
				$display("FAIL atg_vf_fetch: warp_at %h: %0d of %0d af", idx, xg, xn);
				errs = errs + 1;
			end
			xn = 0;
			xg = 0;
		end
	endtask

	/* Element e of attribute 0 (format vkf, at byte offset e * stride) with
	 * the range check on and a limit of lim bytes.  The base is chosen so
	 * that the element's address is t, inside the memory.  An element out
	 * of range must not be read. */
	task lim_case;
		input [31:0] lim, e;
		input [15:0] stride;
		input [7:0] vkf;
		input [31:0] t;
		input want_oob;
		begin
			a_base[0] = t - e * stride;
			a_stride[0] = stride;
			a_lim[0] = lim;
			a_vk[0] = vkf;
			st_put(9'h030, a_base[0]);
			st_put(9'h031, {8'd0, 2'd0, a_chk[0], a_inst[0], a_fmt[0], a_stride[0]});
			st_put(9'h1C0, {a_vk[0], 16'd0, a_dst[0]});
			st_put(9'h1D0, a_lim[0]);
			nreq = 0;
			last_oob = 1'bx;
			warp_at(e);
			if (last_oob !== want_oob || (want_oob && nreq != 0)) begin
				$display("FAIL atg_vf_fetch: limit %h element %h stride %0d vk %h: oob %b (want %b), %0d requests",
					lim, e, stride, vkf, last_oob, want_oob, nreq);
				errs = errs + 1;
			end
		end
	endtask

	task limit32;
		integer li, si, d;
		reg [31:0] lim, t, sz;
		reg [7:0] vkf;
		begin
			finst = 32'd0;
			st_put(9'h027, finst);
			a_fmt[0] = 4'd0;
			a_inst[0] = 1'b0;
			a_chk[0] = 1'b1;
			a_div[0] = 8'd0;
			a_dst[0] = 8'h01;
			for (li = 1; li < 16; li = li + 1) begin
				a_dst[li] = 8'd0;
				a_vk[li] = 8'd0;
				st_put(9'h1C0 + li, 32'd0);
			end
			t = 32'h100;
			for (li = 0; li < 4; li = li + 1) begin
				case (li)
				0: lim = 32'h7FFFFFFF;
				1: lim = 32'h80000000;
				2: lim = 32'h90000000;
				default: lim = 32'hFFFFFFFF;
				endcase
				for (si = 0; si < 2; si = si + 1) begin
					sz = si == 0 ? 32'd1 : 32'd16;
					vkf = si == 0 ? 8'h10 : 8'h6A;	/* R8, R32G32B32A32 */
					/* stride 1: the element ends at lim + d */
					for (d = -1; d <= 1; d = d + 1) begin
						lim_case(lim, lim - sz + d, 16'd1, vkf, t, d > 0);
						t = t + 32'h100;
					end
				end
			end
			/* ends at 2^32 + 15: the low 32 bits of the end are under the limit */
			lim_case(32'hFFFFFFFF, 32'hFFFFFFFF, 16'd1, 8'h6A, t, 1'b1);
			/* offset 2^32: bits [31:0] of it are 0 */
			lim_case(32'hFFFFFFFF, 32'h10000000, 16'd16, 8'h6A, t + 32'h100, 1'b1);
			/* offset 2 GiB in a buffer of 2.25 GiB */
			lim_case(32'h90000000, 32'h08000000, 16'd16, 8'h6A, t + 32'h200, 1'b0);
		end
	endtask

	task section;
		input [8*16-1:0] name;
		begin
			if (errs == sect_errs)
				$display("PASS atg_vf_fetch.%0s", name);
			sect_errs = errs;
		end
	endtask

	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		errs = 0;
		sect_errs = 0;
		xn = 0;
		xg = 0;
		for (i = 0; i < 8192; i = i + 1) begin
			r_val = $random(seed);
			mem.poke(4 * i, r_val);
			mem64.poke(4 * i, r_val);
		end
		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);

		irange = 100;
		nreq = 0;
		vks[0] = 8'h10; vks[1] = 8'h18; vks[2] = 8'h20; vks[3] = 8'h28; vks[4] = 8'h04;
		vks[5] = 8'h30; vks[6] = 8'h38; vks[7] = 8'h40; vks[8] = 8'h52; vks[9] = 8'h5A;
		vks[10] = 8'h62; vks[11] = 8'h6A; vks[12] = 8'h54; vks[13] = 8'h64;
		vks[14] = 8'h6C; vks[15] = 8'h74; vks[16] = 8'hFF; vks[17] = 8'h90;
		vks[18] = 8'h13; vks[19] = 8'h1B; vks[20] = 8'h44; vks[21] = 8'h23;
		vks[22] = 8'h70; vks[23] = 8'hA0;
		for (w = 0; w < 12; w = w + 1) begin
			setup(1'b0, w == 0 ? 0 : 1 + w, 0);
			warp(w == 1 ? 32 : 1 + ($unsigned($random(seed)) % 32));
			warp(1 + ($unsigned($random(seed)) % 32));
		end
		section("addr");

		for (w = 0; w < 12; w = w + 1) begin
			setup(1'b1, 1 + w, 0);
			warp(1 + ($unsigned($random(seed)) % 32));
			warp(32);
		end
		section("cross");

		irange = 8;
		for (w = 0; w < 24; w = w + 1) begin
			setup(w[0], 4 + w % 12, 1);
			warp(1 + ($unsigned($random(seed)) % 32));
			warp(32);
		end
		section("limit");

		nreq = 0;
		for (w = 0; w < 4; w = w + 1) begin
			setup(w[0], 6 + w, 2);
			warp(32);
		end
		if (nreq != 0) begin
			$display("FAIL atg_vf_fetch: limit0 made %0d requests", nreq);
			errs = errs + 1;
		end
		section("limit0");

		irange = 100;
		for (w = 0; w < 6; w = w + 1) begin
			setup(1'b1, 8, 3);
			warp(32);
		end
		section("size12");

		limit32;
		section("limit32");

		/* --- LINE_BYTES = 64 (KC705 configuration) tests --- */
		sel_64 = 1'b1;
		irange = 100;

		/* Directed KC705 scene: offsets 0, 16, 32, 48 in a single 64-byte line */
		a_base[0] = 32'h0000;
		a_stride[0] = 16'd16;
		a_fmt[0] = 4'd3; /* 16-byte attribute (R32G32B32A32) */
		a_inst[0] = 1'b0;
		a_chk[0] = 1'b0;
		a_div[0] = 8'd0;
		a_dst[0] = 8'h01;
		a_vk[0] = 8'd0;
		a_lim[0] = 32'd0;
		st_put(9'h027, 32'd0);
		st_put(9'h030, a_base[0]);
		st_put(9'h031, {a_div[0], 3'd0, a_inst[0], a_fmt[0], a_stride[0]});
		st_put(9'h1C0, {a_vk[0], 16'd0, a_dst[0]});
		st_put(9'h1D0, a_lim[0]);
		for (i = 1; i < 16; i = i + 1) begin
			a_dst[i] = 8'd0;
			a_vk[i] = 8'd0;
			st_put(9'h1C0 + i, 32'd0);
		end
		warp_seq(4);

		/* Random sets covering offsets >= 32 inside 64-byte lines */
		for (w = 0; w < 12; w = w + 1) begin
			setup(1'b0, w == 0 ? 0 : 1 + w, 0);
			warp(w == 1 ? 32 : 1 + ($unsigned($random(seed)) % 32));
			warp(1 + ($unsigned($random(seed)) % 32));
		end
		section("line64_addr");

		/* Attributes crossing 64-byte line boundaries */
		for (w = 0; w < 12; w = w + 1) begin
			setup(1'b1, 1 + w, 0);
			warp(1 + ($unsigned($random(seed)) % 32));
			warp(32);
		end
		section("line64_cross");

		limit32;
		section("line64_limit32");

		/* Board configuration: ADDR_W=40, LINE_BYTES=64 with ATTR_BASE_HI and 32-bit wrap carry */
		sel_40 = 1'b1;
		st_put(9'h027, 32'd0);
		for (i = 0; i < 16; i = i + 1) begin
			a_base[i] = 32'd0;
			a_base_hi[i] = 8'd0;
			a_stride[i] = 16'd0;
			a_fmt[i] = 4'd0;
			a_inst[i] = 1'b0;
			a_div[i] = 8'd0;
			a_dst[i] = 8'd0;
			a_vk[i] = 8'd0;
			a_lim[i] = 32'd0;
			a_chk[i] = 1'b0;
			st_put(9'h1C0 + i, 32'd0);
			st_put(9'h1D0 + i, 32'd0);
			st_put(9'h1A0 + i, 32'd0);
		end
		a_base[0] = 32'hFFFF_FFE0; a_base_hi[0] = 8'hA5; a_stride[0] = 16'd16; a_fmt[0] = 4'd3; a_dst[0] = 8'h01;
		a_base[1] = 32'hFFFF_FFF8; a_base_hi[1] = 8'h7E; a_stride[1] = 16'd16; a_fmt[1] = 4'd3; a_dst[1] = 8'h05;
		st_put(9'h030, a_base[0]);
		st_put(9'h1A0, {24'd0, a_base_hi[0]});
		st_put(9'h031, {8'd0, 3'd0, 1'b0, a_fmt[0], a_stride[0]});
		st_put(9'h1C0, {8'd0, 16'd0, a_dst[0]});
		st_put(9'h032, a_base[1]);
		st_put(9'h1A1, {24'd0, a_base_hi[1]});
		st_put(9'h033, {8'd0, 3'd0, 1'b0, a_fmt[1], a_stride[1]});
		st_put(9'h1C1, {8'd0, 16'd0, a_dst[1]});
		warp_seq(4);
		section("addr40");

		if (errs == 0)
			$display("PASS atg_vf_fetch");
		$finish;
	end

	initial begin
		#50000000;
		$display("FAIL atg_vf_fetch: timeout");
		$finish;
	end
endmodule

`default_nettype wire
