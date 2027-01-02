/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_tb: the whole TU (atg_tu: addressing, the cache on a memory
 * model, the 8-bit and the fp32 filter paths) against tumodel
 * (sample; sim/vec/tu_quad.txt, tu-vectors), with 32-byte and
 * 64-byte (KC705) lines.  Memory word a is (a >> 2) x 0x9E3779B1; requests
 * are taken and answered after random delays.  The STATE writes go in
 * between quads (after the TU is idle); the quads go in back to back with
 * random gaps, tr_ready is random, and the 16 words, the tag and last of
 * every returned quad are checked in order (quads of the two paths
 * follow each other, so their order is checked too).  Group "quads":
 * random descriptors of the earlier codes and of TEX_FORMAT's formats,
 * every op.  With +texfx every texf of the vectors is sent as texf.x
 * (op bit 4), which has to return the same texels.
 */

`timescale 1ns / 1ps
`default_nettype none

`ifndef CFG_ENABLE_BC
`define CFG_ENABLE_BC 1
`endif
`ifndef CFG_ENABLE_3D_CUBE
`define CFG_ENABLE_3D_CUBE 1
`endif
`ifndef CFG_ENABLE_TRILINEAR
`define CFG_ENABLE_TRILINEAR 1
`endif
`ifndef CFG_TU_ENABLE_FFILT
`define CFG_TU_ENABLE_FFILT 1
`endif
`ifndef CFG_ENABLE_ARRAY
`define CFG_ENABLE_ARRAY 1
`endif
`ifndef CFG_ENABLE_ETC2
`define CFG_ENABLE_ETC2 1
`endif
`ifndef CFG_ENABLE_SEAMLESS_CUBE
`define CFG_ENABLE_SEAMLESS_CUBE 1
`endif
`ifndef CFG_ENABLE_ANISO
`define CFG_ENABLE_ANISO 1
`endif
`ifndef CFG_TU_ENABLE_BILINEAR
`define CFG_TU_ENABLE_BILINEAR 1
`endif
`ifndef CFG_TU_ENABLE_MIPMAP
`define CFG_TU_ENABLE_MIPMAP 1
`endif
`ifndef CFG_ENABLE_MSAA
`define CFG_ENABLE_MSAA 1
`endif

module atg_tu_tb_run #(
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter SEED = 1
) (
	input wire clk,
	input wire rst_n,
	output reg done,
	output reg [31:0] errs,
	output reg [31:0] nq
);
	`include "atg_vk_to_ghci.vh"
	`include "atg_fmt_info.vh"
	`include "atg_fmt_v003.vh"
	localparam LB = LINE_BYTES * 8;

	reg [31:0] d_size [0:31];
	reg [31:0] d_img  [0:31];
	reg [31:0] d_fmt  [0:31];
	reg [31:0] d_row  [0:31];
	integer di, qmax, qstart, qend, qidx;
	reg quick, has_range;

	function [511:0] v3_expect;
		input [7:0] f_op;
		input [4:0] f_slot;
		input [3:0] f_mask;
		input [11:0] f_off;
		input [639:0] f_crd;
		input [511:0] f_data;
		reg [31:0] sz, img, tf, rw;
		reg [3:0] nlev, maxl, lvl;
		reg [2:0] traw;
		reg tiled, arr, is3d, cube, ms, is1d, tbuf;
		reg [1:0] ms_log2;
		reg [15:0] w0, h0, cnt, wl, hl, dl;
		reg [7:0] gfmt;
		reg sten, is_int;
		reg [11:0] swz;
		reg [67:0] inf;
		reg [31:0] one_w, lw0, lx, ly, lz, lw4;
		reg signed [31:0] sx, sy, sz3;
		reg lod_oob, lay_oob, x_oob, y_oob, z_oob, oob;
		reg [2:0] sc;
		integer gl, c;
		begin
			v3_expect = f_data;
			sz  = d_size[f_slot];
			img = d_img[f_slot];
			tf  = d_fmt[f_slot];
			rw  = d_row[f_slot];
			nlev = (img[3:0] == 4'd0) ? 4'd1 : img[3:0];
			maxl = nlev - 4'd1;
			tbuf = rw[3];
			is1d = rw[4];
			if (f_op[1:0] == 2'd3 && !f_op[6] && !tbuf) begin
				for (gl = 0; gl < 4; gl = gl + 1) begin
					if (f_mask[gl]) begin
						lw0 = f_crd[gl*160 +: 32];
						if (lw0[31:4] != 28'd0 || lw0[3:0] > maxl)
							v3_expect[gl*128 +: 32] = 32'd0;
					end
				end
			end else if (f_op[1:0] == 2'd2) begin
				traw = img[11:9];
				tiled = img[8];
				ms_log2 = (!tiled && img[15:12] == 4'd2) ? 2'd2 :
				          (!tiled && img[15:12] == 4'd1) ? 2'd1 : 2'd0;
				ms = (ms_log2 != 2'd0);
				arr = (traw == 3'd1);
				is3d = (traw == 3'd2);
				cube = (traw == 3'd3);
				cnt = (img[31:16] == 16'd0) ? 16'd1 : img[31:16];
				w0 = sz[15:0];
				h0 = sz[31:16];
				gfmt = tf[7:0];
				inf = atg_fmt_info_v3(gfmt);
				sten = tf[8] && inf[13];
				swz = tf[20:9];
				is_int = (gfmt != 8'd0) && (sten || inf[11:9] == ATG_FMT_UINT || inf[11:9] == ATG_FMT_SINT);
				one_w = is_int ? 32'd1 : 32'h3F800000;
				for (gl = 0; gl < 4; gl = gl + 1) begin
					if (f_mask[gl]) begin
						lx  = f_crd[gl*160 +   0 +: 32];
						ly  = f_crd[gl*160 +  32 +: 32];
						lz  = f_crd[gl*160 +  64 +: 32];
						lw4 = f_crd[gl*160 + 128 +: 32];
						sx  = $signed(lx)  + $signed({{28{f_off[3]}},  f_off[3:0]});
						sy  = $signed(ly)  + $signed({{28{f_off[7]}},  f_off[7:4]});
						sz3 = $signed(lw4) + $signed({{28{f_off[11]}}, f_off[11:8]});
						if (tbuf) begin
							oob = (lx >= sz);
						end else begin
							/* The sample index of a multisampled image wraps, so it is never out of range. */
							lod_oob = !ms && (lz[31] || lz[30:4] != 27'd0 || (lz[3:0] > maxl));
							lay_oob = (arr || cube) && (lw4[31] || (lw4[30:0] >= {15'd0, cnt}));
							lvl = (ms || lod_oob) ? 4'd0 : lz[3:0];
							wl = ((w0 >> lvl) == 16'd0) ? 16'd1 : (w0 >> lvl);
							hl = ((h0 >> lvl) == 16'd0) ? 16'd1 : (h0 >> lvl);
							dl = ((cnt >> lvl) == 16'd0) ? 16'd1 : (cnt >> lvl);
							x_oob = sx[31] || ($unsigned(sx) >= {16'd0, wl});
							y_oob = !is1d && (sy[31] || ($unsigned(sy) >= {16'd0, hl}));
							z_oob = is3d && (sz3[31] || ($unsigned(sz3) >= {16'd0, dl}));
							oob = lod_oob || lay_oob || x_oob || y_oob || z_oob;
						end
						if (oob) begin
							for (c = 0; c < 4; c = c + 1) begin
								sc = swz[c*3 +: 3];
								case (sc)
								3'd1: v3_expect[gl*128 + c*32 +: 32] = 32'd0;
								3'd2: v3_expect[gl*128 + c*32 +: 32] = one_w;
								3'd3, 3'd4, 3'd5: v3_expect[gl*128 + c*32 +: 32] = 32'd0;
								3'd6: v3_expect[gl*128 + c*32 +: 32] = one_w;
								/* Reserved swizzle code 7 acts as identity. */
								default: v3_expect[gl*128 + c*32 +: 32] = (c == 3) ? one_w : 32'd0;
								endcase
							end
						end
					end
				end
			end
		end
	endfunction

	/* The state words a depth compare's expected value depends on. */
	reg [31:0] c_img [0:31], c_samp [0:31], c_fmt [0:31];

	/* A depth compare gives (r, 0, 0, 1): it takes no component swizzle.
	 * The vectors have the texture's swizzle applied to it, so r is taken
	 * from a component whose code selects it. */
	function [511:0] cmp_expect;
		input [7:0] f_op;
		input [4:0] f_slot;
		input [3:0] f_mask;
		input [511:0] f_data;
		reg [31:0] tf, r;
		reg depth;
		integer gl, c;
		begin
			cmp_expect = f_data;
			tf = c_fmt[f_slot];
			/* a depth format, or a legacy D24 or D32 image */
			depth = (tf[7:0] == 8'h70) || (tf[7:0] == 8'h71) || (tf[7:0] == 8'h72) ||
			        (tf[7:0] == 8'h74) || (tf[7:0] == 8'h75) ||
			        ((tf[7:0] == 8'h00) && (c_img[f_slot][7:5] == 3'b001));
			/* texl or texb, not a gather nor a LOD query */
			if (!f_op[1] && !f_op[3] && !f_op[6] && c_samp[f_slot][9] && !tf[8] && depth) begin
				for (gl = 0; gl < 4; gl = gl + 1) begin
					if (f_mask[gl]) begin
						r = f_data[gl*128 +: 32];
						if (tf[11:9] != 3'd0 && tf[11:9] != 3'd3 && tf[11:9] != 3'd7)
							for (c = 1; c < 4; c = c + 1)
								if (tf[9 + c*3 +: 3] == 3'd3)
									r = f_data[gl*128 + c*32 +: 32];
						cmp_expect[gl*128 +: 128] = {32'h3F800000, 64'd0, r};
					end
				end
			end
		end
	endfunction

	reg st_we = 1'b0;
	reg [9:0] st_idx = 0;
	reg [31:0] st_wdata = 0;
	reg tx_valid = 1'b0;
	reg [7:0] tx_op = 0;
	reg [15:0] tx_slot = 0, tx_samp_slot = 0;
	reg [3:0] tx_mask = 0;
	reg tx_vs = 1'b0;
	reg [639:0] tx_coord = 0;
	reg [11:0] tx_off = 0;
	reg [15:0] tx_tag = 0;
	reg tx_last = 1'b0;
	reg tr_ready = 1'b0;
	wire tx_ready, tr_valid, tr_last, busy;
	reg tx_hs = 1'b0;
	always @(posedge clk)
		tx_hs <= rst_n && tx_valid && tx_ready;
	wire [15:0] tr_tag;
	wire [511:0] tr_data;
	wire req_valid, req_write;
	reg req_ready = 1'b0;
	wire [31-LINE_SHIFT:0] req_line;
	wire [LINE_BYTES-1:0] req_be;
	wire [LB-1:0] req_wdata;
	wire [7:0] req_tag;
	reg rsp_valid = 1'b0;
	reg [7:0] rsp_tag = 0;
	reg [LB-1:0] rsp_rdata = 0;

	atg_tu #(
		.ADDR_W(32),
		.LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT),
		.ENABLE_BILINEAR(`CFG_TU_ENABLE_BILINEAR),
		.ENABLE_MIPMAP(`CFG_TU_ENABLE_MIPMAP),
		.ENABLE_TRILINEAR(`CFG_ENABLE_TRILINEAR),
		.ENABLE_3D_CUBE(`CFG_ENABLE_3D_CUBE),
		.ENABLE_BC(`CFG_ENABLE_BC),
		.ENABLE_ETC2(`CFG_ENABLE_ETC2),
		.ENABLE_ANISO(`CFG_ENABLE_ANISO),
		.ENABLE_SEAMLESS_CUBE(`CFG_ENABLE_SEAMLESS_CUBE),
		.ENABLE_ARRAY(`CFG_ENABLE_ARRAY),
		.ENABLE_MSAA(`CFG_ENABLE_MSAA),
		.ENABLE_FFILT(`CFG_TU_ENABLE_FFILT)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.inv(1'b0), .busy(busy),
		.desc_bind_valid(1'b0), .desc_bind_cs(1'b0), .desc_bind_kind(1'b0),
		.desc_bind_set(3'd0), .desc_bind_va(64'd0), .desc_bind_size(16'd0), .desc_inval(1'b0),
		.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op), .tx_slot(tx_slot),
		.tx_samp_slot(tx_samp_slot), .tx_slot_oob(2'd0), .tx_cs(1'b0), .tx_vs(tx_vs),
		.tx_mask(tx_mask), .tx_coord(tx_coord), .tx_off(tx_off), .tx_tag(tx_tag),
		.tx_last(tx_last),
		.tr_valid(tr_valid), .tr_ready(tr_ready), .tr_tag(tr_tag), .tr_data(tr_data),
		.tr_last(tr_last),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(1'b0), .rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata),
		.rsp_error(1'b0)
	);

	integer seed = SEED;

	/* The memory: pipelined response queue (supports multiple outstanding requests). */
	localparam MQ_DEPTH = 16;
	reg [LB-1:0] mq_data [0:MQ_DEPTH-1];
	reg [7:0]    mq_tag  [0:MQ_DEPTH-1];
	integer      mq_due  [0:MQ_DEPTH-1];
	integer      mq_head = 0, mq_tail = 0, mq_cnt = 0, now = 0;
	reg [31:0] la;
	reg [LB-1:0] line;
	integer w;

	always @(posedge clk) begin
		now = now + 1;
		rsp_valid <= 1'b0;

		/* Service due response from queue */
		if (mq_cnt > 0 && mq_due[mq_head] <= now) begin
			rsp_valid <= 1'b1;
			rsp_rdata <= mq_data[mq_head];
			rsp_tag   <= mq_tag[mq_head];
			mq_head = (mq_head + 1) % MQ_DEPTH;
			mq_cnt = mq_cnt - 1;
		end

		/* Accept new request when queue has space */
		req_ready <= (mq_cnt < MQ_DEPTH) && (($random(seed) & 1) == 0);
		if (req_valid && req_ready) begin
			la = {req_line, {LINE_SHIFT{1'b0}}};
			if (req_write)
				$display("FAIL atg_tu(%0d): a write request", LINE_BYTES);
			for (w = 0; w < LINE_BYTES / 4; w = w + 1)
				line[w*32 +: 32] = ((la >> 2) + w) * 32'h9E3779B1;
			mq_data[mq_tail] = line;
			mq_tag[mq_tail]  = req_tag;
			mq_due[mq_tail]  = now + ($random(seed) & 7) + 1;
			mq_tail = (mq_tail + 1) % MQ_DEPTH;
			mq_cnt = mq_cnt + 1;
		end
	end

	/* The expected returns, in order. */
	reg [511:0] x_data [0:2047];
	reg x_last [0:2047];
	integer nx, nr;
	integer fd, code, k;
	reg [8*12-1:0] kind, gname;
	reg [9:0] sidx;
	reg [31:0] sval;
	reg [7:0] op;
	reg [4:0] slot;
	reg [3:0] mask;
	reg [11:0] off;
	reg [639:0] crd;
	reg [511:0] data;
	reg [31:0] gerrs;

	/* The checker. */
	always @(posedge clk)
		if (rst_n) begin
			tr_ready <= ($random(seed) & 3) != 0;
			if (tr_valid && tr_ready) begin
				if (nr >= nx) begin
					$display("FAIL atg_tu(%0d): an unexpected return", LINE_BYTES);
					gerrs = gerrs + 1;
				end else begin
					for (k = 0; k < 16; k = k + 1)
						if (tr_data[k*32 +: 32] !== x_data[nr % 2048][k*32 +: 32]) begin
							if (gerrs < 10)
								$display("FAIL atg_tu(%0d): quad %0d word %0d: %h, model %h",
									LINE_BYTES, nr, k, tr_data[k*32 +: 32],
									x_data[nr % 2048][k*32 +: 32]);
							gerrs = gerrs + 1;
						end
					if (tr_tag !== nr[15:0] || tr_last !== x_last[nr % 2048]) begin
						$display("FAIL atg_tu(%0d): quad %0d: tag %h last %b", LINE_BYTES, nr,
							tr_tag, tr_last);
						gerrs = gerrs + 1;
					end
				end
				nr = nr + 1;
			end
		end

	initial begin
		done = 1'b0;
		errs = 0;
		gerrs = 0;
		nq = 0;
		nx = 0;
		nr = 0;
		quick = $test$plusargs("quick");
		qstart = 0;
		qend = 0;
		has_range = 1'b0;
		if ($value$plusargs("qstart=%d", qstart))
			has_range = 1'b1;
		if ($value$plusargs("qend=%d", qend))
			has_range = 1'b1;
		qmax = quick ? 50 : 0;
		qidx = 0;
		for (di = 0; di < 32; di = di + 1) begin
			d_size[di] = 32'd0;
			d_img[di]  = 32'd0;
			d_fmt[di]  = 32'd0;
			d_row[di]  = 32'd0;
		end
		fd = $fopen("sim/vec/tu_quad.txt", "r");
		if (fd == 0) begin
			$display("FAIL atg_tu: no sim/vec/tu_quad.txt");
			$finish;
		end
		@(posedge rst_n);
		@(negedge clk);
		while (!$feof(fd) && (qmax == 0 || nq < qmax) && (qend == 0 || qidx < qend)) begin
			code = $fscanf(fd, "%s", kind);
			if (code != 1) begin
				/* end of file */
			end else if (kind == "S") begin
				code = $fscanf(fd, "%h %h\n", sidx, sval);
				if (sidx >= 10'h090 && sidx < 10'h190 || sidx >= 10'h200 && sidx < 10'h300) begin : note_state
					reg [4:0] s;
					s = (sidx < 10'h190) ? (sidx - 10'h090) >> 4 : 5'd16 + sidx[7:4];
					if (sidx[3:0] == 4'h2) c_img[s] = sval;
					if (sidx[3:0] == 4'h4) c_samp[s] = sval;
					if (sidx[3:0] == 4'h6) c_fmt[s] = {sval[31:8], vk_to_ghci(sval[7:0])};
				end
				/* STATE changes only between quads (the CP waits for the TU). */
				while (nr < nx || busy)
					@(negedge clk);
				st_we = 1'b1;
				st_idx = sidx;
				if (((sidx >= 10'h090 && sidx < 10'h190) ||
				     (sidx >= 10'h200 && sidx < 10'h300)) && sidx[3:0] == 4'h6)
					st_wdata = {sval[31:8], vk_to_ghci(sval[7:0])};
				else if (((sidx >= 10'h090 && sidx < 10'h190) ||
				          (sidx >= 10'h200 && sidx < 10'h300)) && sidx[3:0] == 4'h2 && sval[3:0] > 4'd13)
					/* Clamp legacy vector mip_levels > 13 to 13. */
					st_wdata = {sval[31:4], 4'd13};
				else
					st_wdata = sval;
				if (sidx >= 10'h090 && sidx < 10'h190) begin
					case (sidx[3:0])
					4'h1: d_size[(sidx - 10'h090) >> 4] = sval;
					4'h2: d_img [(sidx - 10'h090) >> 4] = (sval[3:0] > 4'd13) ? {sval[31:4], 4'd13} : sval;
					4'h6: d_fmt [(sidx - 10'h090) >> 4] = {sval[31:8], vk_to_ghci(sval[7:0])};
					4'h7: d_row [(sidx - 10'h090) >> 4] = sval;
					default: ;
					endcase
				end else if (sidx >= 10'h200 && sidx < 10'h300) begin
					case (sidx[3:0])
					4'h1: d_size[16 + sidx[7:4]] = sval;
					4'h2: d_img [16 + sidx[7:4]] = (sval[3:0] > 4'd13) ? {sval[31:4], 4'd13} : sval;
					4'h6: d_fmt [16 + sidx[7:4]] = {sval[31:8], vk_to_ghci(sval[7:0])};
					4'h7: d_row [16 + sidx[7:4]] = sval;
					default: ;
					endcase
				end
				@(negedge clk);
				st_we = 1'b0;
			end else if (kind == "Q") begin
				code = $fscanf(fd, "%h %h %h %h %h %h\n", op, slot, mask, off, crd, data);
				if (qidx >= qstart) begin
					if ($test$plusargs("texfx") && op[1:0] == 2'd2)
						op = op | 8'h10;
					while (nx - nr >= 2000)
						@(negedge clk);
					x_data[nx % 2048] = cmp_expect(op, slot, mask,
						v3_expect(op, slot, mask, off, crd, data));
					x_last[nx % 2048] = $random(seed);
					while (($random(seed) & 3) == 0)
						@(negedge clk);
					tx_valid = 1'b1;
					tx_op = op;
					tx_slot = {2'd0, slot[3:0]};
					tx_samp_slot = {2'd0, slot[3:0]};
					tx_vs = slot[4];
					tx_mask = mask;
					tx_coord = crd;
					tx_off = off;
					tx_tag = nx[15:0];
					tx_last = x_last[nx % 2048];
					nx = nx + 1;
					@(negedge clk);
					while (!tx_hs)
						@(negedge clk);
					tx_valid = 1'b0;
					nq = nq + 1;
				end
				qidx = qidx + 1;
			end else if (kind == "P") begin
				code = $fscanf(fd, "%s\n", gname);
				while (nr < nx)
					@(negedge clk);
				if (gerrs == 0)
					$display("PASS atg_tu.%0s (%0d)", gname, LINE_BYTES);
				errs = errs + gerrs;
				gerrs = 0;
			end
		end
		if (qmax != 0) begin
			while (nr < nx)
				@(negedge clk);
			errs = errs + gerrs;
			gerrs = 0;
		end
		$fclose(fd);

		/*
		 * Directed mip levels 13 & 14 (16384x1 linear R32_UINT, nlev=15, base=0x00100000):
		 *   plane_bytes(l) = roundup((16384 >> l) * 4, 64)
		 *   off(0..10) = 65536+32768+...+64 = 0x1FFC0; l=11,12: +2*0x40 -> off(13) = 0x20040 (w=2)
		 *   l=13: +0x40 -> off(14) = 0x20080 (w=1)
		 *   mem(a) = ((a >> 2) * 0x9E3779B1) & 0xFFFFFFFF:
		 *     L13 x=0: a=0x00120040 -> 0x00048010 * 0x9E3779B1 = 0x87141B10
		 *     L13 x=1: a=0x00120044 -> 0x00048011 * 0x9E3779B1 = 0x254B94C1
		 *     L14 x=0: a=0x00120080 -> 0x00048020 * 0x9E3779B1 = 0x6A8BB620
		 */
		while (nr < nx || busy)
			@(negedge clk);
		st_we = 1'b1; st_idx = 10'h090; st_wdata = 32'h0010_0000; @(negedge clk); st_we = 1'b0;
		while (busy) @(negedge clk);
		st_we = 1'b1; st_idx = 10'h091; st_wdata = 32'h0001_4000; @(negedge clk); st_we = 1'b0;
		while (busy) @(negedge clk);
		st_we = 1'b1; st_idx = 10'h092; st_wdata = 32'h0001_000F; @(negedge clk); st_we = 1'b0;
		while (busy) @(negedge clk);
		st_we = 1'b1; st_idx = 10'h093; st_wdata = 32'd0;        @(negedge clk); st_we = 1'b0;
		while (busy) @(negedge clk);
		st_we = 1'b1; st_idx = 10'h094; st_wdata = 32'd0;        @(negedge clk); st_we = 1'b0;
		while (busy) @(negedge clk);
		st_we = 1'b1; st_idx = 10'h095; st_wdata = 32'd0;        @(negedge clk); st_we = 1'b0;
		while (busy) @(negedge clk);
		st_we = 1'b1; st_idx = 10'h096; st_wdata = 32'h0000_0052; @(negedge clk); st_we = 1'b0;
		while (busy) @(negedge clk);
		st_we = 1'b1; st_idx = 10'h097; st_wdata = 32'd0;        @(negedge clk); st_we = 1'b0;
		while (busy) @(negedge clk);

		/* TEXF: L13 x=0, L13 x=1, L14 x=0, L14 x=1 (OOB) */
		x_data[nx % 2048] = {
			32'd1, 32'd0, 32'd0, 32'd0,
			32'd1, 32'd0, 32'd0, 32'h6A8B_B620,
			32'd1, 32'd0, 32'd0, 32'h254B_94C1,
			32'd1, 32'd0, 32'd0, 32'h8714_1B10
		};
		x_last[nx % 2048] = 1'b0;
		tx_valid = 1'b1;
		tx_op = 8'h02;
		tx_slot = 16'd0;
		tx_samp_slot = 16'd0;
		tx_vs = 1'b0;
		tx_mask = 4'hF;
		tx_coord = {
			32'd0, 32'd0, 32'd14, 32'd0, 32'd1,
			32'd0, 32'd0, 32'd14, 32'd0, 32'd0,
			32'd0, 32'd0, 32'd13, 32'd0, 32'd1,
			32'd0, 32'd0, 32'd13, 32'd0, 32'd0
		};
		tx_off = 12'd0;
		tx_tag = nx[15:0];
		tx_last = 1'b0;
		nx = nx + 1;
		@(negedge clk);
		while (!tx_hs)
			@(negedge clk);
		tx_valid = 1'b0;
		nq = nq + 1;

		/* TEXB: du/dx = 2^-14 -> lam_quad = 0; bias 13.0, 14.0, 20.0 (clamped to 14), 13.0 (u=0.75 -> x=1) */
		x_data[nx % 2048] = {
			32'd1, 32'd0, 32'd0, 32'h254B_94C1,
			32'd1, 32'd0, 32'd0, 32'h6A8B_B620,
			32'd1, 32'd0, 32'd0, 32'h6A8B_B620,
			32'd1, 32'd0, 32'd0, 32'h8714_1B10
		};
		x_last[nx % 2048] = 1'b1;
		tx_valid = 1'b1;
		tx_op = 8'h01;
		tx_slot = 16'd0;
		tx_samp_slot = 16'd0;
		tx_vs = 1'b0;
		tx_mask = 4'hF;
		tx_coord = {
			32'd0, 32'd0, 32'h4150_0000, 32'h3F00_0000, 32'h3F40_0000,
			32'd0, 32'd0, 32'h41A0_0000, 32'h3F00_0000, 32'h0000_0000,
			32'd0, 32'd0, 32'h4160_0000, 32'h3F00_0000, 32'h3880_0000,
			32'd0, 32'd0, 32'h4150_0000, 32'h3F00_0000, 32'h0000_0000
		};
		tx_off = 12'd0;
		tx_tag = nx[15:0];
		tx_last = 1'b1;
		nx = nx + 1;
		@(negedge clk);
		while (!tx_hs)
			@(negedge clk);
		tx_valid = 1'b0;
		nq = nq + 1;

		while (nr < nx)
			@(negedge clk);
		if (gerrs == 0)
			$display("PASS atg_tu.mip15 (%0d)", LINE_BYTES);
		errs = errs + gerrs;
		gerrs = 0;
		done = 1'b1;
	end
endmodule

/*
 * atg_tu_tb_oob: with the legacy descriptor registers in use (a STATE write
 * into the TU range, no descriptor table), a texture or sampler slot beyond
 * the 16 registers reads as a null descriptor: (0, 0, 0, 1) per texel
 * (0 for the size query), no memory request and no hang.
 */
module atg_tu_tb_oob (
	input wire clk,
	input wire rst_n,
	output reg done,
	output reg [31:0] errs
);
	reg st_we = 1'b0;
	reg [9:0] st_idx = 0;
	reg tx_valid = 1'b0;
	reg [7:0] tx_op = 0;
	reg [15:0] tx_slot = 0, tx_samp_slot = 0;
	reg [15:0] tx_tag = 0;
	reg tr_ready = 1'b1;
	wire tx_ready, tr_valid, tr_last, busy;
	wire [15:0] tr_tag;
	wire [511:0] tr_data;
	wire req_valid;
	reg tx_hs = 1'b0;
	reg tr_hs = 1'b0;
	reg tr_last_r = 1'b0;
	reg [15:0] tr_tag_r = 16'd0;
	reg [511:0] tr_data_r = 512'd0;
	always @(posedge clk) begin
		tx_hs <= rst_n && tx_valid && tx_ready;
		tr_hs <= rst_n && tr_valid && tr_ready;
		if (rst_n && tr_valid && tr_ready) begin
			tr_last_r <= tr_last;
			tr_tag_r  <= tr_tag;
			tr_data_r <= tr_data;
		end
	end

	atg_tu #(
		.ADDR_W(32),
		.LINE_BYTES(32),
		.LINE_SHIFT(5),
		.ENABLE_BILINEAR(`CFG_TU_ENABLE_BILINEAR),
		.ENABLE_MIPMAP(`CFG_TU_ENABLE_MIPMAP),
		.ENABLE_TRILINEAR(`CFG_ENABLE_TRILINEAR),
		.ENABLE_3D_CUBE(`CFG_ENABLE_3D_CUBE),
		.ENABLE_BC(`CFG_ENABLE_BC),
		.ENABLE_ETC2(`CFG_ENABLE_ETC2),
		.ENABLE_ANISO(`CFG_ENABLE_ANISO),
		.ENABLE_SEAMLESS_CUBE(`CFG_ENABLE_SEAMLESS_CUBE),
		.ENABLE_ARRAY(`CFG_ENABLE_ARRAY),
		.ENABLE_MSAA(`CFG_ENABLE_MSAA),
		.ENABLE_FFILT(`CFG_TU_ENABLE_FFILT)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .st_we(st_we), .st_idx(st_idx), .st_wdata(32'd0),
		.inv(1'b0), .busy(busy),
		.desc_bind_valid(1'b0), .desc_bind_cs(1'b0), .desc_bind_kind(1'b0),
		.desc_bind_set(3'd0), .desc_bind_va(64'd0), .desc_bind_size(16'd0), .desc_inval(1'b0),
		.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op), .tx_slot(tx_slot),
		.tx_samp_slot(tx_samp_slot), .tx_slot_oob(2'd0), .tx_cs(1'b0), .tx_vs(1'b0),
		.tx_mask(4'hF), .tx_coord(640'd0), .tx_off(12'd0), .tx_tag(tx_tag),
		.tx_last(1'b1),
		.tr_valid(tr_valid), .tr_ready(tr_ready), .tr_tag(tr_tag), .tr_data(tr_data),
		.tr_last(tr_last),
		.req_valid(req_valid), .req_ready(1'b1), .req_write(),
		.req_line(), .req_be(), .req_wdata(), .req_tag(),
		.rsp_valid(1'b0), .rsp_write(1'b0), .rsp_tag(8'd0), .rsp_rdata(256'd0),
		.rsp_error(1'b0)
	);

	localparam [511:0] ONE_W = {4{32'h3F800000, 32'd0, 32'd0, 32'd0}};
	integer c, t;
	reg got;

	always @(posedge clk)
		if (rst_n && req_valid) begin
			$display("FAIL atg_tu.oob: a memory request");
			errs = errs + 1;
		end

	task quad(input [7:0] op, input [15:0] slot, input [15:0] samp, input [15:0] tag);
		begin
			tx_valid = 1'b1;
			tx_op = op;
			tx_slot = slot;
			tx_samp_slot = samp;
			tx_tag = tag;
			@(negedge clk);
			t = 0;
			while (!tx_hs && t < 200) begin
				@(negedge clk);
				t = t + 1;
			end
			if (!tx_hs) begin
				$display("FAIL atg_tu.oob: op %0d slot %0d samp %0d not accepted", op, slot, samp);
				errs = errs + 1;
			end
			tx_valid = 1'b0;
			got = tr_hs;
			t = 0;
			while (!got && t < 200) begin
				@(negedge clk);
				t = t + 1;
				if (tr_hs) got = 1'b1;
			end
			if (!got) begin
				$display("FAIL atg_tu.oob: op %0d slot %0d samp %0d: no return", op, slot, samp);
				errs = errs + 1;
			end else if (tr_data_r !== ((op[1:0] == 2'd3) ? 512'd0 : ONE_W) || tr_tag_r !== tag || tr_last_r !== 1'b1) begin
				$display("FAIL atg_tu.oob: op %0d slot %0d samp %0d: %h tag %h last %b",
					op, slot, samp, tr_data_r, tr_tag_r, tr_last_r);
				errs = errs + 1;
			end
			repeat (4) @(negedge clk);
		end
	endtask

	initial begin
		done = 1'b0;
		errs = 0;
		@(posedge rst_n);
		repeat (2) @(negedge clk);
		st_we = 1'b1;
		st_idx = 10'h090;
		@(negedge clk);
		st_we = 1'b0;
		repeat (4) @(negedge clk);
		/* ops: 0 and 1 need a sampler, 2 and 3 do not (3 is the size query). */
		quad(8'd0, 16'd16, 16'd0, 16'h0101);
		quad(8'd0, 16'd0, 16'd16, 16'h0102);
		quad(8'd1, 16'h0100, 16'd0, 16'h0103);
		quad(8'd0, 16'hFFFF, 16'hFFFF, 16'h0104);
		quad(8'd3, 16'd16, 16'd0, 16'h0105);
		quad(8'd3, 16'h8000, 16'd0, 16'h0106);
		quad(8'd2, 16'd17, 16'd0, 16'h0107);
		quad(8'h12, 16'd17, 16'd0, 16'h0108);	/* texf.x */
		if (errs == 0)
			$display("PASS atg_tu.oob");
		done = 1'b1;
	end
endmodule

module atg_tu_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	wire d32, d64, dob;
	wire [31:0] e32, e64, n32, n64, eob;
	atg_tu_tb_run #(.LINE_BYTES(32), .LINE_SHIFT(5), .SEED(21)) r32 (
		.clk(clk), .rst_n(rst_n), .done(d32), .errs(e32), .nq(n32));
	atg_tu_tb_run #(.LINE_BYTES(64), .LINE_SHIFT(6), .SEED(22)) r64 (
		.clk(clk), .rst_n(rst_n), .done(d64), .errs(e64), .nq(n64));
	atg_tu_tb_oob rob (.clk(clk), .rst_n(rst_n), .done(dob), .errs(eob));

	initial begin
		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		wait (d32 && d64 && dob);
		if (e32 == 0 && e64 == 0 && eob == 0 &&
		    ($test$plusargs("quick") ? (n32 >= 50 && n64 >= 50) :
		     ($test$plusargs("qstart") || $test$plusargs("qend")) ? (n32 > 0 && n64 > 0) :
		     (n32 > 1000 && n64 > 1000)))
			$display("PASS atg_tu");
		else
			$display("FAIL atg_tu: %0d / %0d / %0d errors, %0d / %0d quads", e32, e64, eob, n32, n64);
		$finish;
	end

	initial begin
		#400000000;
		$display("FAIL atg_tu: timeout");
		$finish;
	end
endmodule

`default_nettype wire
