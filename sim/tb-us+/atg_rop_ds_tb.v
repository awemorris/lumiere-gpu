/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_ds_tb: atg_rop_ds against amb_mem and the reference model
 * (sim/vec/rop_ds.txt from rx-vectors): each of the 8 depth
 * functions with D32F and D24S8, with and without the write, on a 16x16
 * buffer of random depths (NaN, 0, 1 among them), 60 overlapping quads per
 * run in order (later quads read what earlier ones wrote), and a run with
 * the test off.  Checks the passing lanes on d_*, the colour (DEBUG_COLOR
 * or the SU's), and the buffer at the end (the stencil byte of D24S8
 * kept).  Then sim/vec/ghci-1.1/rop_ds2.txt (rop-vectors, CAPS[30]): runs
 * of D24S8 with the stencil test and ops (random faces per quad), of D16
 * (2-byte pixels) and of the depth bounds of the three formats, with the
 * same checks.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop_ds_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg st_we = 1'b0;
	reg [8:0] st_idx = 0;
	reg [31:0] st_wdata = 0;
	reg q_valid = 1'b0, q_dbg = 1'b0, d_ready = 1'b0, q_front = 1'b0;
	reg [31:0] q_xy = 0;
	reg [3:0] q_mask = 0;	/* one sample: lane l is q_smask bit 4 l */
	reg [511:0] q_color = 0;
	reg [127:0] q_depth = 0;
	wire q_ready, d_valid, busy;
	wire [31:0] d_xy;
	wire [15:0] d_smask;
	wire [3:0] d_mask = {d_smask[12], d_smask[8], d_smask[4], d_smask[0]};
	wire [511:0] d_color;
	wire [4:0] d_beat;
	wire req_valid, req_ready, req_write, rsp_valid, rsp_write, rsp_error;
	wire [26:0] req_line;
	wire [31:0] req_be;
	wire [255:0] req_wdata, rsp_rdata;
	wire [7:0] req_tag, rsp_tag;
	integer seed;

	atg_rop_ds #(.STENCIL(1), .ENABLE_DEPTH_BOUNDS(1)) dut (.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .up_busy(1'b0), .flush_hint(1'b0), .st_we(st_we), .st_idx(st_idx),
		.st_wdata(st_wdata), .q_valid(q_valid), .q_ready(q_ready), .q_xy(q_xy),
		.q_smask({3'd0, q_mask[3], 3'd0, q_mask[2], 3'd0, q_mask[1], 3'd0, q_mask[0]}),
		.q_color(q_color), .q_color1(512'd0),
		.q_sdepth({96'd0, q_depth[127:96], 96'd0, q_depth[95:64], 96'd0, q_depth[63:32], 96'd0,
			q_depth[31:0]}), .q_dbg(q_dbg), .q_front(q_front), .q_beat(5'b00001), .q_layer(12'd0),
		.eds_req_valid(1'b0), .eds_req_xy(32'd0), .eds_req_smask(16'd0),
		.eds_req_sdepth(512'd0), .eds_req_front(1'b1), .eds_req_layer(12'd0),
		.d_valid(d_valid), .d_ready(d_ready), .d_xy(d_xy), .d_smask(d_smask),
		.d_color(d_color), .d_beat(d_beat), .busy(busy),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error));

	amb_mem #(.MEM_WORDS(4096), .SEED(5)) mem (.clk(clk), .rst_n(rst_n),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error));

	/* Board-config instance (64B line, D24S8+stencil only, no bounds/D32F/D16/MSAA) */
	reg ku_st_we = 1'b0;
	reg [8:0] ku_st_idx = 9'd0;
	reg [31:0] ku_st_wdata = 32'd0;
	reg ku_q_valid = 1'b0, ku_q_dbg = 1'b0, ku_d_ready = 1'b0, ku_q_front = 1'b1;
	reg [31:0] ku_q_xy = 32'd0;
	reg [3:0] ku_q_mask = 4'd0;
	reg [511:0] ku_q_color = 512'd0;
	reg [127:0] ku_q_depth = 128'd0;
	wire ku_q_ready, ku_d_valid, ku_busy;
	wire [31:0] ku_d_xy;
	wire [15:0] ku_d_smask;
	wire [3:0] ku_d_mask = {ku_d_smask[12], ku_d_smask[8], ku_d_smask[4], ku_d_smask[0]};
	wire [511:0] ku_d_color;
	wire [4:0] ku_d_beat;
	wire ku_req_valid, ku_req_ready, ku_req_write, ku_rsp_valid, ku_rsp_write, ku_rsp_error;
	wire [25:0] ku_req_line;
	wire [63:0] ku_req_be;
	wire [511:0] ku_req_wdata, ku_rsp_rdata;
	wire [7:0] ku_req_tag, ku_rsp_tag;

	atg_rop_ds #(
		.LINE_BYTES(64), .LINE_SHIFT(6),
		.STENCIL(1), .ENABLE_DEPTH_BOUNDS(0), .ENABLE_EARLY_DS(1),
		.ENABLE_DEPTH32F(0), .ENABLE_DEPTH24_S8(1), .ENABLE_DEPTH16(0),
		.ENABLE_MSAA(0)
	) dut_ku (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.up_busy(1'b0), .flush_hint(1'b0),
		.st_we(ku_st_we), .st_idx(ku_st_idx), .st_wdata(ku_st_wdata),
		.q_valid(ku_q_valid), .q_ready(ku_q_ready), .q_xy(ku_q_xy),
		.q_smask({3'd0, ku_q_mask[3], 3'd0, ku_q_mask[2], 3'd0, ku_q_mask[1], 3'd0, ku_q_mask[0]}),
		.q_color(ku_q_color), .q_color1(512'd0),
		.q_sdepth({96'd0, ku_q_depth[127:96], 96'd0, ku_q_depth[95:64],
			96'd0, ku_q_depth[63:32], 96'd0, ku_q_depth[31:0]}),
		.q_dbg(ku_q_dbg), .q_front(ku_q_front), .q_beat(5'b00001), .q_layer(12'd0),
		.eds_req_valid(1'b0), .eds_req_xy(32'd0), .eds_req_smask(16'd0),
		.eds_req_sdepth(512'd0), .eds_req_front(1'b1), .eds_req_layer(12'd0),
		.d_valid(ku_d_valid), .d_ready(ku_d_ready), .d_xy(ku_d_xy), .d_smask(ku_d_smask),
		.d_color(ku_d_color), .d_beat(ku_d_beat), .busy(ku_busy),
		.req_valid(ku_req_valid), .req_ready(ku_req_ready), .req_write(ku_req_write),
		.req_line(ku_req_line), .req_be(ku_req_be), .req_wdata(ku_req_wdata), .req_tag(ku_req_tag),
		.rsp_valid(ku_rsp_valid), .rsp_write(ku_rsp_write), .rsp_tag(ku_rsp_tag),
		.rsp_rdata(ku_rsp_rdata), .rsp_error(ku_rsp_error)
	);

	amb_mem #(.LINE_BYTES(64), .LINE_SHIFT(6), .MEM_WORDS(4096), .SEED(11)) mem_ku (
		.clk(clk), .rst_n(rst_n),
		.req_valid(ku_req_valid), .req_ready(ku_req_ready), .req_write(ku_req_write),
		.req_line(ku_req_line), .req_be(ku_req_be), .req_wdata(ku_req_wdata), .req_tag(ku_req_tag),
		.rsp_valid(ku_rsp_valid), .rsp_write(ku_rsp_write), .rsp_tag(ku_rsp_tag),
		.rsp_rdata(ku_rsp_rdata), .rsp_error(ku_rsp_error)
	);

	`include "atg_rop_unorm8.vh"

	localparam [31:0] DS_BASE = 32'h1000;
	integer fd, code, i, j, nrun, nq, e_funcs = 0, e_raw = 0, e_out = 0, sect, nrun2, fr;
	integer e_s [0:2];
	reg [31:0] v_dep, v_sf, v_sb, v_sops, v_bmin, v_bmax, v_str;
	reg [7:0] tag, dep;
	reg [31:0] dbgc, v, x, y, z0, z1, z2, z3, wt;
	reg [3:0] m, pass;
	/* expected d_* outputs of the run */
	reg [31:0] o_xy [0:63];
	reg [3:0] o_m [0:63];
	reg [511:0] o_c [0:63];
	integer o_n, o_got;

	integer e_ku = 0, ku_seed = 17;
	reg [31:0] ku_o_xy [0:31];
	reg [3:0] ku_o_m [0:31];
	reg [511:0] ku_o_c [0:31];
	integer ku_o_n = 0, ku_o_got = 0;

	always @(posedge clk) begin
		d_ready <= ($random(seed) & 3) != 0;
		ku_d_ready <= ($random(ku_seed) & 3) != 0;
		if (d_valid && d_ready) begin
			if (o_got >= o_n || d_xy !== o_xy[o_got] || d_mask !== o_m[o_got] ||
			    (d_smask & 16'hEEEE) !== 16'd0 ||
			    d_color !== o_c[o_got]) begin
				e_out = e_out + 1;
				if (e_out < 8)
					$display("FAIL atg_rop_ds: run %0d output %0d: %h mask %h, expected %h %h",
						nrun, o_got, d_xy, d_mask, o_xy[o_got], o_m[o_got]);
			end
			o_got = o_got + 1;
		end
		if (ku_d_valid && ku_d_ready) begin
			if (ku_o_got >= ku_o_n || ku_d_xy !== ku_o_xy[ku_o_got] || ku_d_mask !== ku_o_m[ku_o_got] ||
			    (ku_d_smask & 16'hEEEE) !== 16'd0 ||
			    ku_d_color !== ku_o_c[ku_o_got]) begin
				e_ku = e_ku + 1;
				if (e_ku < 8)
					$display("FAIL atg_rop_ds.ku_cfg: output %0d: xy %h mask %h, expected %h %h",
						ku_o_got, ku_d_xy, ku_d_mask, ku_o_xy[ku_o_got], ku_o_m[ku_o_got]);
			end
			ku_o_got = ku_o_got + 1;
		end
	end

	task ku_st_put;
		input [8:0] i_;
		input [31:0] val;
		begin
			ku_st_we <= 1'b1;
			ku_st_idx <= i_;
			ku_st_wdata <= val;
			@(posedge clk);
			ku_st_we <= 1'b0;
		end
	endtask

	task ku_send;
		input [15:0] sx;
		input [15:0] sy;
		input [3:0] sm;
		input sfr;
		input sdbg;
		input [127:0] sz;
		input [511:0] scol;
		input [3:0] exp_m;
		input [511:0] exp_c;
		begin
			ku_q_valid <= 1'b1;
			ku_q_xy <= {sy, sx};
			ku_q_mask <= sm;
			ku_q_front <= sfr;
			ku_q_dbg <= sdbg;
			ku_q_depth <= sz;
			ku_q_color <= scol;
			@(posedge clk);
			while (!ku_q_ready)
				@(posedge clk);
			if (exp_m != 4'd0) begin
				ku_o_xy[ku_o_n] = {sy, sx};
				ku_o_m[ku_o_n] = exp_m;
				ku_o_c[ku_o_n] = exp_c;
				ku_o_n = ku_o_n + 1;
			end
			ku_q_valid <= 1'b0;
			@(posedge clk);
		end
	endtask

	task ku_wait;
		integer tw;
		begin
			tw = 0;
			while ((ku_busy || ku_o_got < ku_o_n) && tw < 20000) begin
				@(posedge clk);
				tw = tw + 1;
			end
			if (ku_o_got != ku_o_n) begin
				e_ku = e_ku + 1;
				$display("FAIL atg_rop_ds.ku_cfg: %0d of %0d outputs", ku_o_got, ku_o_n);
			end
		end
	endtask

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

	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		fd = $fopen("sim/vec/rop_ds.txt", "r");
		if (fd == 0) begin
			$display("FAIL atg_rop_ds: no sim/vec/rop_ds.txt");
			$finish;
		end
		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);
		st_put(9'h074, DS_BASE);
		st_put(9'h075, 32'd64);
		nrun = 0;
		code = 1;
		while (code > 0) begin
			code = $fscanf(fd, "%c", tag);
			if (tag == "R") begin
				code = $fscanf(fd, " %h %h", dep, dbgc);
				for (i = 0; i < 256; i = i + 1) begin
					code = $fscanf(fd, " %h", wt);
					mem.poke(DS_BASE + 4 * i, wt);
				end
				code = $fscanf(fd, "%c", tag);
				st_put(9'h076, {24'd0, dep});
				st_put(9'h05C, dbgc);
				o_n = 0;
				o_got = 0;
				nq = 0;
			end else if (tag == "Q") begin
				code = $fscanf(fd, " %h %h %h %h %h %h %h %h\n", x, y, m, z0, z1, z2, z3, pass);
				q_valid <= 1'b1;
				q_xy <= {y[15:0], x[15:0]};
				q_mask <= m;
				q_depth <= {z3, z2, z1, z0};
				q_dbg <= nq[0];
				q_color <= {16{$random(seed)}};
				@(posedge clk);
				while (!q_ready)
					@(posedge clk);
				if (pass != 4'd0) begin
					o_xy[o_n] = {y[15:0], x[15:0]};
					o_m[o_n] = pass;
					o_c[o_n] = nq[0] ? {4{atg_rop_unorm8(dbgc[31:24]), atg_rop_unorm8(dbgc[23:16]),
						atg_rop_unorm8(dbgc[15:8]), atg_rop_unorm8(dbgc[7:0])}} : q_color;
					o_n = o_n + 1;
				end
				q_valid <= 1'b0;
				@(posedge clk);
				nq = nq + 1;
			end else if (tag == "F") begin
				j = 0;
				while ((busy || o_got < o_n) && j < 20000) begin
					@(posedge clk);
					j = j + 1;
				end
				if (o_got != o_n) begin
					e_out = e_out + 1;
					$display("FAIL atg_rop_ds: run %0d: %0d of %0d outputs", nrun, o_got, o_n);
				end
				for (i = 0; i < 256; i = i + 1) begin
					code = $fscanf(fd, " %h", wt);
					v = mem.peek(DS_BASE + 4 * i);
					if (v !== wt) begin
						if (nrun < 32)
							e_funcs = e_funcs + 1;
						else
							e_raw = e_raw + 1;
						if (e_funcs + e_raw < 8)
							$display("FAIL atg_rop_ds: run %0d (DEPTH %h) pixel %0d = %h, expected %h",
								nrun, dep, i, v, wt);
					end
				end
				code = $fscanf(fd, "%c", tag);
				nrun = nrun + 1;
			end else
				code = 0;
		end
		$fclose(fd);

		/* CAPS[30] (the earlier output errors kept in e_funcs) */
		e_funcs = e_funcs + e_out;
		for (i = 0; i < 3; i = i + 1)
			e_s[i] = 0;
		nrun2 = 0;
		fd = $fopen("sim/vec/ghci-1.1/rop_ds2.txt", "r");
		if (fd == 0) begin
			$display("FAIL atg_rop_ds: no sim/vec/ghci-1.1/rop_ds2.txt");
			$finish;
		end
		code = 1;
		while (code > 0) begin
			code = $fscanf(fd, "%c", tag);
			if (tag == "R") begin
				code = $fscanf(fd, " %d %h %h %h %h %h %h %h %h", sect, v_dep, v_sf, v_sb, v_sops,
					v_bmin, v_bmax, dbgc, v_str);
				for (i = 0; i < 256; i = i + 1) begin
					code = $fscanf(fd, " %h", wt);
					mem.poke(DS_BASE + 4 * i, wt);
				end
				code = $fscanf(fd, "%c", tag);
				st_put(9'h076, v_dep);
				st_put(9'h077, v_sf);
				st_put(9'h079, v_sb);
				st_put(9'h078, v_sops);
				st_put(9'h08B, v_bmin);
				st_put(9'h08C, v_bmax);
				st_put(9'h075, v_str);
				st_put(9'h05C, dbgc);
				o_n = 0;
				o_got = 0;
				nq = 0;
				e_out = 0;
			end else if (tag == "Q") begin
				code = $fscanf(fd, " %h %h %h %d %h %h %h %h %h\n", x, y, m, fr, z0, z1, z2, z3,
					pass);
				q_valid <= 1'b1;
				q_xy <= {y[15:0], x[15:0]};
				q_mask <= m;
				q_depth <= {z3, z2, z1, z0};
				q_dbg <= 1'b0;
				q_front <= fr != 0;
				q_color <= {16{$random(seed)}};
				@(posedge clk);
				while (!q_ready)
					@(posedge clk);
				if (pass != 4'd0) begin
					o_xy[o_n] = {y[15:0], x[15:0]};
					o_m[o_n] = pass;
					o_c[o_n] = q_color;
					o_n = o_n + 1;
				end
				q_valid <= 1'b0;
				@(posedge clk);
				nq = nq + 1;
			end else if (tag == "F") begin
				j = 0;
				while ((busy || o_got < o_n) && j < 20000) begin
					@(posedge clk);
					j = j + 1;
				end
				if (o_got != o_n || e_out != 0) begin
					e_s[sect] = e_s[sect] + 1;
					$display("FAIL atg_rop_ds: CAPS[30] run %0d: %0d of %0d outputs, %0d wrong",
						nrun2, o_got, o_n, e_out);
				end
				for (i = 0; i < 256; i = i + 1) begin
					code = $fscanf(fd, " %h", wt);
					v = mem.peek(DS_BASE + 4 * i);
					if (v !== wt) begin
						e_s[sect] = e_s[sect] + 1;
						if (e_s[0] + e_s[1] + e_s[2] < 8)
							$display("FAIL atg_rop_ds: CAPS[30] run %0d (section %0d DEPTH %h) word %0d = %h, expected %h",
								nrun2, sect, v_dep, i, v, wt);
					end
				end
				code = $fscanf(fd, "%c", tag);
				nrun2 = nrun2 + 1;
			end else
				code = 0;
		end
		$fclose(fd);
		e_out = 0;

		/* -------------------------------------------------------------
		 * Test case for X8_D24_UNORM_PACK32 (format 125) without firmware:
		 * Depth writes [23:0], leaves [31:24] untouched.
		 * ------------------------------------------------------------- */
		begin : blk_x8_d24
			reg [31:0] p_val;
			integer pix;
			reg x8_err;
			x8_err = 1'b0;

			/* Preset memory: byte 3 = 0xA5, bytes 2..0 = 0x112233 */
			for (pix = 0; pix < 32; pix = pix + 1)
				mem.poke(DS_BASE + 4 * pix, 32'hA5112233);

			/* Configure depth state (0x076):
			 * format: D24 (depth[7:5] = 3'b001)
			 * fn: ALWAYS (depth[4:2] = 3'b111)
			 * write: enabled (depth[1] = 1)
			 * test: enabled (depth[0] = 1)
			 * stencil: disabled (depth[8] = 0)
			 * bounds: disabled (depth[9] = 0)
			 * value = 10'h03F (32'h0000003F)
			 */
			st_put(9'h075, 32'd64);
			st_put(9'h076, 32'h0000003F);
			st_put(9'h05C, 32'h00000000);

			o_xy[0] = 32'd0;
			o_m[0] = 4'hF;
			o_c[0] = {16{32'd0}};
			o_n = 1;
			o_got = 0;

			/* Send a 2x2 quad at (0, 0) with float depth 0.5f (0x3F000000) */
			q_valid <= 1'b1;
			q_xy <= 32'd0;
			q_mask <= 4'hF;
			q_depth <= {4{32'h3F000000}};
			q_dbg <= 1'b0;
			q_color <= {16{32'd0}};
			@(posedge clk);
			while (!q_ready)
				@(posedge clk);
			q_valid <= 1'b0;
			@(posedge clk);

			/* Wait for pipeline to finish */
			j = 0;
			while ((busy || o_got < o_n) && j < 20000) begin
				@(posedge clk);
				j = j + 1;
			end

			/* Check pixels (0,0) [pix 0], (1,0) [pix 1], (0,1) [pix 16], (1,1) [pix 17] */
			p_val = mem.peek(DS_BASE + 4 * 0);
			if (p_val[31:24] !== 8'hA5 || p_val[23:0] !== 24'h800000) begin
				x8_err = 1'b1;
				$display("FAIL atg_rop_ds.x8_d24: pixel 0 = %08h (expected A5800000)", p_val);
			end
			p_val = mem.peek(DS_BASE + 4 * 1);
			if (p_val[31:24] !== 8'hA5 || p_val[23:0] !== 24'h800000) begin
				x8_err = 1'b1;
				$display("FAIL atg_rop_ds.x8_d24: pixel 1 = %08h (expected A5800000)", p_val);
			end
			p_val = mem.peek(DS_BASE + 4 * 16);
			if (p_val[31:24] !== 8'hA5 || p_val[23:0] !== 24'h800000) begin
				x8_err = 1'b1;
				$display("FAIL atg_rop_ds.x8_d24: pixel 16 = %08h (expected A5800000)", p_val);
			end
			p_val = mem.peek(DS_BASE + 4 * 17);
			if (p_val[31:24] !== 8'hA5 || p_val[23:0] !== 24'h800000) begin
				x8_err = 1'b1;
				$display("FAIL atg_rop_ds.x8_d24: pixel 17 = %08h (expected A5800000)", p_val);
			end

			/* Check untouched pixel 2 */
			p_val = mem.peek(DS_BASE + 4 * 2);
			if (p_val !== 32'hA5112233) begin
				x8_err = 1'b1;
				$display("FAIL atg_rop_ds.x8_d24: untouched pixel 2 = %08h", p_val);
			end

			if (!x8_err) begin
				$display("PASS atg_rop_ds.x8_d24");
			end else begin
				e_raw = e_raw + 1;
			end
		end

		/* -------------------------------------------------------------
		 * Board-config tests on dut_ku (64B line, D24S8+stencil, MSAA=0):
		 * Phase A (MS_CTRL=0): bypass, D24S8 depth+stencil, odd-aligned
		 * line-crossing X8_D24, stencil-only and depth-fail ops.
		 * Phase B (MS_CTRL=2 and 1): MSAA=0 ignores MS_CTRL (1x layout).
		 * ------------------------------------------------------------- */
		begin : blk_ku_cfg
			integer pix;
			reg [31:0] p_val;
			reg [511:0] c_a, c_b, c_dbg;
			c_a = {16{32'h3F200000}};
			c_b = {16{32'h3E800000}};
			c_dbg = {4{atg_rop_unorm8(8'h80), atg_rop_unorm8(8'h40),
				atg_rop_unorm8(8'h20), atg_rop_unorm8(8'hFF)}};

			for (pix = 0; pix < 256; pix = pix + 1)
				mem_ku.poke(DS_BASE + 4 * pix, 32'h10800000);

			ku_st_put(9'h074, DS_BASE);
			ku_st_put(9'h075, 32'd64);
			ku_st_put(9'h05C, 32'h804020FF);
			ku_st_put(9'h05E, 32'd0);

			/* 1. Depth/stencil disabled bypass */
			ku_st_put(9'h076, 32'd0);
			ku_o_n = 0;
			ku_o_got = 0;
			ku_send(16'd0, 16'd0, 4'b1011, 1'b1, 1'b0, {4{32'h3E800000}}, c_a, 4'b1011, c_a);
			ku_send(16'd2, 16'd0, 4'b0101, 1'b1, 1'b1, {4{32'h3E800000}}, c_a, 4'b0101, c_dbg);
			ku_wait();
			if (mem_ku.peek(DS_BASE) !== 32'h10800000) begin
				e_ku = e_ku + 1;
				$display("FAIL atg_rop_ds.ku_cfg: bypass modified memory");
			end

			/* 2. D24S8 depth LESS + write + front/back stencil ops
			 * DEPTH = 0x127: stencil=1, fmt=D24(001), fn=LESS(001), write=1, test=1
			 * front: fn=ALWAYS(7), wm=FF, cm=FF, ref=0x55 -> 27'h7FFFF55
			 * back:  fn=EQUAL(2),  wm=FF, cm=FF, ref=0x55 -> 27'h2FFFF55
			 * sops:  front dfail=INC_CLAMP(3), dpass=REPLACE(2), fail=KEEP(0) -> 9'b011_010_000 = 9'h0D0
			 *        back  dfail=DEC_CLAMP(4), dpass=INVERT(5),  fail=ZERO(1) -> 9'b100_101_001 = 9'h129
			 */
			ku_st_put(9'h076, 32'h00000127);
			ku_st_put(9'h077, 32'h07FFFF55);
			ku_st_put(9'h079, 32'h02FFFF55);
			ku_st_put(9'h078, {7'd0, 9'h129, 7'd0, 9'h0D0});
			ku_o_n = 0;
			ku_o_got = 0;
			/* Quad at (0,0) front: lanes 0,2 depth 0.25 (<0.5 pass->d=400000,s=55),
			 * lanes 1,3 depth 0.75 (>0.5 dfail->d=800000,s=11) */
			ku_send(16'd0, 16'd0, 4'b1111, 1'b1, 1'b0,
				{32'h3F400000, 32'h3E800000, 32'h3F400000, 32'h3E800000},
				c_a, 4'b0101, c_a);
			/* Overlapping quad at (0,0) back: lane 0,2 s=0x55 matches ref(0x55):
			 *   lane 0 z=0.0 (<0.25 pass->d=000000,s=~55=AA),
			 *   lane 2 z=0.5 (>0.25 dfail->d=400000,s=54);
			 * lane 1 s=0x11 != 0x55 (sfail->s=00,d=800000); lane 3 masked off */
			ku_send(16'd0, 16'd0, 4'b0111, 1'b0, 1'b0,
				{32'h00000000, 32'h3F000000, 32'h00000000, 32'h00000000},
				c_b, 4'b0001, c_b);
			ku_wait();
			p_val = mem_ku.peek(DS_BASE + 4 * 0);
			if (p_val !== 32'hAA000000) begin e_ku = e_ku + 1; $display("FAIL ku_cfg pix0=%08h want AA000000", p_val); end
			p_val = mem_ku.peek(DS_BASE + 4 * 1);
			if (p_val !== 32'h00800000) begin e_ku = e_ku + 1; $display("FAIL ku_cfg pix1=%08h want 00800000", p_val); end
			p_val = mem_ku.peek(DS_BASE + 4 * 16);
			if (p_val !== 32'h54400000) begin e_ku = e_ku + 1; $display("FAIL ku_cfg pix16=%08h want 54400000", p_val); end
			p_val = mem_ku.peek(DS_BASE + 4 * 17);
			if (p_val !== 32'h11800000) begin e_ku = e_ku + 1; $display("FAIL ku_cfg pix17=%08h want 11800000", p_val); end

			/* 3. Odd 32-bit base (DS_BASE + 4) at x=12 (word 13 odd, word 14 even inside same 64B line),
			 * X8_D24 (stencil=0, depth ALWAYS + write) preserves stencil byte 0xA5 */
			for (pix = 0; pix < 64; pix = pix + 1)
				mem_ku.poke(DS_BASE + 4 + 4 * pix, 32'hA5123456);
			ku_st_put(9'h074, DS_BASE + 32'd4);
			ku_st_put(9'h075, 32'd64);
			ku_st_put(9'h076, 32'h0000003F);
			ku_o_n = 0;
			ku_o_got = 0;
			ku_send(16'd12, 16'd0, 4'b1111, 1'b1, 1'b0,
				{32'h3F400000, 32'h3F000000, 32'h3E800000, 32'h3F800000},
				c_a, 4'b1111, c_a);
			/* Also odd-base quad at x=2 with partial mask 4'b1010 (lanes 1 and 3 -> even word offset) */
			ku_send(16'd2, 16'd0, 4'b1010, 1'b1, 1'b0,
				{32'h3E800000, 32'h00000000, 32'h3F000000, 32'h00000000},
				c_b, 4'b1010, c_b);
			ku_wait();
			if (mem_ku.peek(DS_BASE + 4 + 4 * 12) !== 32'hA5FFFFFF) begin e_ku = e_ku + 1; $display("FAIL ku_cfg odd12=%08h", mem_ku.peek(DS_BASE + 4 + 4 * 12)); end
			if (mem_ku.peek(DS_BASE + 4 + 4 * 13) !== 32'hA5400000) begin e_ku = e_ku + 1; $display("FAIL ku_cfg odd13=%08h", mem_ku.peek(DS_BASE + 4 + 4 * 13)); end
			if (mem_ku.peek(DS_BASE + 4 + 4 * 28) !== 32'hA5800000) begin e_ku = e_ku + 1; $display("FAIL ku_cfg odd28=%08h", mem_ku.peek(DS_BASE + 4 + 4 * 28)); end
			if (mem_ku.peek(DS_BASE + 4 + 4 * 29) !== 32'hA5BFFFFF) begin e_ku = e_ku + 1; $display("FAIL ku_cfg odd29=%08h", mem_ku.peek(DS_BASE + 4 + 4 * 29)); end
			if (mem_ku.peek(DS_BASE + 4 + 4 * 2)  !== 32'hA5123456) begin e_ku = e_ku + 1; $display("FAIL ku_cfg odd2=%08h", mem_ku.peek(DS_BASE + 4 + 4 * 2)); end
			if (mem_ku.peek(DS_BASE + 4 + 4 * 3)  !== 32'hA5800000) begin e_ku = e_ku + 1; $display("FAIL ku_cfg odd3=%08h", mem_ku.peek(DS_BASE + 4 + 4 * 3)); end
			if (mem_ku.peek(DS_BASE + 4 + 4 * 18) !== 32'hA5123456) begin e_ku = e_ku + 1; $display("FAIL ku_cfg odd18=%08h", mem_ku.peek(DS_BASE + 4 + 4 * 18)); end
			if (mem_ku.peek(DS_BASE + 4 + 4 * 19) !== 32'hA5400000) begin e_ku = e_ku + 1; $display("FAIL ku_cfg odd19=%08h", mem_ku.peek(DS_BASE + 4 + 4 * 19)); end

			/* 4. Stencil-only write (depth test ALWAYS, depth write OFF, stencil REPLACE=0x77) */
			ku_st_put(9'h074, DS_BASE);
			ku_st_put(9'h076, 32'h0000013D);
			ku_st_put(9'h077, 32'h07FFFF77);
			ku_st_put(9'h078, {16'd0, 7'd0, 9'h010});
			mem_ku.poke(DS_BASE + 4 * 4, 32'h22334455);
			mem_ku.poke(DS_BASE + 4 * 5, 32'h22334455);
			ku_o_n = 0;
			ku_o_got = 0;
			ku_send(16'd4, 16'd0, 4'b0011, 1'b1, 1'b0, {4{32'h3F000000}}, c_a, 4'b0011, c_a);
			ku_wait();
			if (mem_ku.peek(DS_BASE + 4 * 4) !== 32'h77334455 || mem_ku.peek(DS_BASE + 4 * 5) !== 32'h77334455) begin
				e_ku = e_ku + 1;
				$display("FAIL ku_cfg stencil-only=%08h %08h", mem_ku.peek(DS_BASE + 4 * 4), mem_ku.peek(DS_BASE + 4 * 5));
			end

			/* 5. Phase B: MS_CTRL = 2 (4x) and 1 (2x) must be ignored when ENABLE_MSAA=0 */
			for (pix = 0; pix < 64; pix = pix + 1)
				mem_ku.poke(DS_BASE + 4 * pix, 32'h33800000);
			ku_st_put(9'h074, DS_BASE);
			ku_st_put(9'h075, 32'd64);
			ku_st_put(9'h076, 32'h0000003F);
			ku_st_put(9'h05E, 32'd2);
			ku_o_n = 0;
			ku_o_got = 0;
			ku_send(16'd2, 16'd0, 4'b1111, 1'b1, 1'b0,
				{32'h3F400000, 32'h3F000000, 32'h3E800000, 32'h00000000},
				c_a, 4'b1111, c_a);
			ku_wait();
			if (mem_ku.peek(DS_BASE + 4 * 2) !== 32'h33000000 ||
			    mem_ku.peek(DS_BASE + 4 * 3) !== 32'h33400000 ||
			    mem_ku.peek(DS_BASE + 4 * 18) !== 32'h33800000 ||
			    mem_ku.peek(DS_BASE + 4 * 19) !== 32'h33BFFFFF) begin
				e_ku = e_ku + 1;
				$display("FAIL ku_cfg ms4 ignored: %08h %08h %08h %08h",
					mem_ku.peek(DS_BASE + 4 * 2), mem_ku.peek(DS_BASE + 4 * 3),
					mem_ku.peek(DS_BASE + 4 * 18), mem_ku.peek(DS_BASE + 4 * 19));
			end
			ku_st_put(9'h05E, 32'd1);
			ku_o_n = 0;
			ku_o_got = 0;
			ku_send(16'd6, 16'd0, 4'b1111, 1'b1, 1'b0,
				{32'h3F800000, 32'h3E800000, 32'h3F000000, 32'h3F400000},
				c_b, 4'b1111, c_b);
			ku_wait();
			if (mem_ku.peek(DS_BASE + 4 * 6) !== 32'h33BFFFFF ||
			    mem_ku.peek(DS_BASE + 4 * 7) !== 32'h33800000 ||
			    mem_ku.peek(DS_BASE + 4 * 22) !== 32'h33400000 ||
			    mem_ku.peek(DS_BASE + 4 * 23) !== 32'h33FFFFFF) begin
				e_ku = e_ku + 1;
				$display("FAIL ku_cfg ms2 ignored: %08h %08h %08h %08h",
					mem_ku.peek(DS_BASE + 4 * 6), mem_ku.peek(DS_BASE + 4 * 7),
					mem_ku.peek(DS_BASE + 4 * 22), mem_ku.peek(DS_BASE + 4 * 23));
			end

			if (e_ku == 0)
				$display("PASS atg_rop_ds.ku_cfg");
		end
		$display("atg_rop_ds: %0d runs, %0d CAPS[30] runs", nrun, nrun2);
		if (e_funcs == 0 && e_out == 0)
			$display("PASS atg_rop_ds.funcs");
		if (e_s[0] == 0 && nrun2 > 0)
			$display("PASS atg_rop_ds.stencil");
		if (e_raw == 0 && e_out == 0)
			$display("PASS atg_rop_ds.raw");
		if (e_s[1] == 0 && nrun2 > 0)
			$display("PASS atg_rop_ds.d16");
		if (e_s[2] == 0 && nrun2 > 0)
			$display("PASS atg_rop_ds.bounds");
		if (e_funcs + e_raw + e_out + e_s[0] + e_s[1] + e_s[2] + e_ku == 0 && nrun2 > 0)
			$display("PASS atg_rop_ds");
		$finish;
	end
endmodule

`default_nettype wire
