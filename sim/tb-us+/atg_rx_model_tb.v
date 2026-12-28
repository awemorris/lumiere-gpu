/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_model_tb: atg_rx against the functional model of the rasterizer.
 * sim/vec/rx_model.txt (made by sim/model/atg_rx_model.py, which describes the
 * file) has scenes as STATE writes, the contents of the post-transform buffer
 * and primitives, and what the model makes of them.  Two shapes of the RX are
 * built; each scene names its own.
 *
 * Compared for each primitive: the number of warps, and of each warp the
 * number of quads, front and layer (fl_info), and the words of the primitive
 * table; the quads of all its warps by position and sample mask, with r0..r9
 * of all four lanes bit for bit, qbc, and the warp and slot where the model
 * has the quad.  Over the scene: the requests of the early test, each with
 * its mask, depths, front and layer, in any order, and the post-transform
 * entries that come back.  The order number of a warp is the number of warps
 * launched before it.  Not compared: registers, table words and depths that
 * the specification does not define (see the generator), any timing, the order
 * of the early requests, and operand 126 (no port).  PRIMITIVE_ID serves to
 * find the primitive of a warp.
 *
 * The answers of the early test follow a rule of x, y and the sample that the
 * model uses too.  The grant of a warp slot comes after a delay of the scene.
 * Some scenes run first twice with an abort in the middle: the RX must become
 * idle, and the scene must then run as if nothing had been.
 *
 * Plusargs: +seed=n, +vec=FILE, +scene=n (only that scene), +verbose (every
 * difference, not only the first few of each kind, and the time of each scene).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_model_tb;
	localparam MAXW = 4000000;
	localparam NW = 160;		/* warps of a scene */
	localparam NT = 256;		/* table words of a warp */
	localparam NE = 4096;		/* early test requests of a scene */

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	/* ---- The two shapes ---- */
	reg sel = 1'b0;
	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg sess_abort = 1'b0;
	reg prim_valid = 1'b0;
	reg [25:0] prim_vtx = 26'd0;
	reg [2:0] prim_free = 3'd0;
	reg prim_last = 1'b0;
	reg [31:0] prim_id = 32'd0;
	reg [31:0] pt_rdata = 32'd0;
	reg fl_gnt = 1'b0;
	reg eds_req_ready = 1'b0;
	reg eds_rsp_valid = 1'b0;
	reg [15:0] eds_rsp_smask = 16'd0;

	/* Only the shape of the scene has a clock (sel changes while clk is low). */
	wire [1:0] shape_clk = {clk && sel, clk && !sel};

	wire [1:0] busy_o, prim_ready_o, pt_rd_o, pt_free_o, fl_req_o, fl_we_o, fl_pw_we_o, fl_go_o;
	wire [1:0] eds_req_valid_o, eds_req_front_o, dx_valid_o;
	wire [7:0] pt_idx_o [0:1], pt_free_idx_o [0:1];
	wire [6:0] pt_word_o [0:1];
	wire [5:0] fl_reg_o [0:1];
	wire [4:0] fl_lane_o [0:1];
	wire [31:0] fl_data_o [0:1], fl_pw_data_o [0:1], fl_mask_o [0:1], eds_req_xy_o [0:1];
	wire [11:0] fl_pw_addr_o [0:1], eds_req_layer_o [0:1];
	wire [95:0] fl_info_o [0:1];
	wire [15:0] eds_req_smask_o [0:1];
	wire [511:0] eds_req_sdepth_o [0:1];

`define ATG_RX_PORTS(N) \
	.clk(shape_clk[N]), .rst_n(rst_n), .st_we(st_we && sel == (N)), .st_idx(st_idx), \
	.st_wdata(st_wdata), .raw_kick(1'b0), .sess_abort(sess_abort && sel == (N)), \
	.busy(busy_o[N]), .fsm(), \
	.prim_valid(prim_valid && sel == (N)), .prim_ready(prim_ready_o[N]), \
	.prim_vtx(prim_vtx), .prim_free(prim_free), .prim_last(prim_last), .prim_id(prim_id), \
	.pt_rd(pt_rd_o[N]), .pt_idx(pt_idx_o[N]), .pt_word(pt_word_o[N]), .pt_rdata(pt_rdata), \
	.pt_free(pt_free_o[N]), .pt_free_idx(pt_free_idx_o[N]), \
	.fl_req(fl_req_o[N]), .fl_gnt(fl_gnt && sel == (N)), .fl_we(fl_we_o[N]), \
	.fl_reg(fl_reg_o[N]), .fl_lane(fl_lane_o[N]), .fl_data(fl_data_o[N]), \
	.fl_pw_we(fl_pw_we_o[N]), .fl_pw_addr(fl_pw_addr_o[N]), .fl_pw_data(fl_pw_data_o[N]), \
	.fl_go(fl_go_o[N]), .fl_mask(fl_mask_o[N]), .fl_info(fl_info_o[N]), \
	.eds_req_valid(eds_req_valid_o[N]), .eds_req_ready(eds_req_ready && sel == (N)), \
	.eds_req_xy(eds_req_xy_o[N]), .eds_req_smask(eds_req_smask_o[N]), \
	.eds_req_sdepth(eds_req_sdepth_o[N]), .eds_req_front(eds_req_front_o[N]), \
	.eds_req_layer(eds_req_layer_o[N]), .eds_rsp_valid(eds_rsp_valid && sel == (N)), \
	.eds_rsp_smask(eds_rsp_smask), \
	.dx_valid(dx_valid_o[N]), .dx_ready(1'b1), .dx_seq(), .dx_xy(), .dx_mask(), .dx_depth(), \
	.dx_last(), .ord_valid(), .ord_seq(), \
	.mesh_valid(1'b0), .mesh_ready(), .mesh_tri(702'd0), .mesh_last(1'b0), .mesh_id(16'd0)

	atg_rx #(.HAS_SU(1), .ENABLE_MSAA(1), .MSAA_SAMPLES(4), .ENABLE_EARLY_Z(1),
		.COARSE_SCAN(1), .ENABLE_CPOLY(1), .ENABLE_MULTIVIEWPORT(1), .MAX_VIEWPORTS(16),
		.MAX_FB_LAYERS(256), .ENABLE_EARLY_DS(1)) dut0 (`ATG_RX_PORTS(0));
	atg_rx #(.HAS_SU(1), .ENABLE_MSAA(0), .MSAA_SAMPLES(1), .ENABLE_EARLY_Z(0),
		.COARSE_SCAN(0), .ENABLE_CPOLY(0), .ENABLE_MULTIVIEWPORT(0), .MAX_VIEWPORTS(1),
		.MAX_FB_LAYERS(1), .ENABLE_EARLY_DS(1)) dut1 (`ATG_RX_PORTS(1));

	wire busy = busy_o[sel];
	wire prim_ready = prim_ready_o[sel];
	wire pt_rd = pt_rd_o[sel];
	wire [7:0] pt_idx = pt_idx_o[sel];
	wire [6:0] pt_word = pt_word_o[sel];
	wire pt_free = pt_free_o[sel];
	wire [7:0] pt_free_idx = pt_free_idx_o[sel];
	wire fl_req = fl_req_o[sel];
	wire fl_we = fl_we_o[sel];
	wire [5:0] fl_reg = fl_reg_o[sel];
	wire [4:0] fl_lane = fl_lane_o[sel];
	wire [31:0] fl_data = fl_data_o[sel];
	wire fl_pw_we = fl_pw_we_o[sel];
	wire [11:0] fl_pw_addr = fl_pw_addr_o[sel];
	wire [31:0] fl_pw_data = fl_pw_data_o[sel];
	wire fl_go = fl_go_o[sel];
	wire [31:0] fl_mask = fl_mask_o[sel];
	wire [95:0] fl_info = fl_info_o[sel];
	wire eds_req_valid = eds_req_valid_o[sel];
	wire [31:0] eds_req_xy = eds_req_xy_o[sel];
	wire [15:0] eds_req_smask = eds_req_smask_o[sel];
	wire [511:0] eds_req_sdepth = eds_req_sdepth_o[sel];
	wire eds_req_front = eds_req_front_o[sel];
	wire [11:0] eds_req_layer = eds_req_layer_o[sel];

	/* The vectors. */
	reg [31:0] v [0:MAXW-1];

	/* ---- The post-transform buffer: 3 cycles of read latency ---- */
	reg [31:0] pt_mem [0:32767];
	reg [31:0] pt_pipe1, pt_pipe2;
	always @(posedge clk) begin
		pt_pipe1 <= pt_mem[{pt_idx, pt_word}];
		pt_pipe2 <= pt_pipe1;
		pt_rdata <= pt_pipe2;
	end

	/* ---- What comes out of the RX ---- */
	integer n_warp, n_test, n_launch, overflow;
	reg [31:0] w_reg [0:NW*32*10-1];
	reg [9:0] w_set [0:NW*32-1];
	reg [31:0] w_mask [0:NW-1];
	reg [95:0] w_info [0:NW-1];
	integer w_ntab [0:NW-1];
	reg [11:0] w_taddr [0:NW*NT-1];
	reg [31:0] w_tdata [0:NW*NT-1];
	reg [31:0] e_xy [0:NE-1];
	reg [15:0] e_mask [0:NE-1];
	reg [511:0] e_depth [0:NE-1];
	reg [31:0] e_fl [0:NE-1];
	reg e_used [0:NE-1];
	integer freed [0:255];
	integer twice_reg;

	/* The grant of a warp slot and the answers of the early test. */
	integer seed, grant_delay, early_rule, gwait;
	reg granted, pending;
	integer rsp_wait;
	reg [15:0] rsp_mask;

	function [15:0] answer;
		input integer rule;
		input [31:0] xy;
		input [15:0] mask;
		integer i;
		reg [15:0] px, py, s, x, y;
		reg keep;
		begin
			answer = mask;
			x = xy[15:0];
			y = xy[31:16];
			for (i = 0; i < 16; i = i + 1) begin
				px = x | {15'd0, i[2]};
				py = y | {15'd0, i[3]};
				s = {14'd0, i[1:0]};
				keep = rule == 0 || (rule == 1 && ((px ^ (py >> 1) ^ s) & 16'd3) != 16'd1 &&
					(((x >> 1) + (y >> 1)) & 16'd3) != 16'd3);
				if (!keep)
					answer[i] = 1'b0;
			end
		end
	endfunction

	integer i_w, i_l, i_b;
	always @(posedge clk) begin
		fl_gnt <= 1'b0;
		eds_rsp_valid <= 1'b0;
		eds_req_ready <= ($random(seed) & 3) != 0;
		if (!rst_n || sess_abort) begin
			granted <= 1'b0;
			pending <= 1'b0;
			gwait <= 0;
		end else begin
			if (fl_req && !granted && !fl_gnt) begin
				if (gwait >= grant_delay) begin
					fl_gnt <= 1'b1;
					granted <= 1'b1;
					gwait <= 0;
				end else
					gwait <= gwait + 1;
			end
			if (fl_go)
				granted <= 1'b0;
			if (eds_req_valid && eds_req_ready) begin
				if (n_test < NE) begin
					e_xy[n_test] = eds_req_xy;
					e_mask[n_test] = eds_req_smask;
					e_depth[n_test] = eds_req_sdepth;
					e_fl[n_test] = {19'd0, eds_req_front, eds_req_layer};
					n_test = n_test + 1;
				end else
					overflow = 1;
				pending <= 1'b1;
				rsp_wait <= 1 + ($random(seed) & 3);
				rsp_mask <= answer(early_rule, eds_req_xy, eds_req_smask);
				eds_req_ready <= 1'b0;
			end
			if (pending) begin
				eds_req_ready <= 1'b0;
				if (rsp_wait > 0)
					rsp_wait <= rsp_wait - 1;
				else begin
					eds_rsp_valid <= 1'b1;
					eds_rsp_smask <= rsp_mask;
					pending <= 1'b0;
				end
			end
		end
		if (rst_n) begin
			if (fl_we) begin
				if (n_warp < NW) begin
					if (fl_reg < 6'd10) begin
						if (w_set[n_warp * 32 + fl_lane][fl_reg])
							twice_reg = twice_reg + 1;
						w_set[n_warp * 32 + fl_lane][fl_reg] = 1'b1;
						w_reg[(n_warp * 32 + fl_lane) * 10 + fl_reg] = fl_data;
					end else
						twice_reg = twice_reg + 1;
				end else
					overflow = 1;
			end
			if (fl_pw_we && n_warp < NW) begin
				if (w_ntab[n_warp] < NT) begin
					w_taddr[n_warp * NT + w_ntab[n_warp]] = fl_pw_addr;
					w_tdata[n_warp * NT + w_ntab[n_warp]] = fl_pw_data;
					w_ntab[n_warp] = w_ntab[n_warp] + 1;
				end else
					overflow = 1;
			end
			if (fl_go) begin
				if (n_warp < NW) begin
					w_mask[n_warp] = fl_mask;
					w_info[n_warp] = fl_info;
					n_warp = n_warp + 1;
				end else
					overflow = 1;
				n_launch = n_launch + 1;
			end
			if (pt_free)
				freed[pt_free_idx] = freed[pt_free_idx] + 1;
			if (dx_valid_o[sel]) begin
				$display("FAIL atg_rx_model: a raw quad comes out");
				$finish;
			end
		end
	end

	task clear_outputs;
		integer i;
		begin
			for (i = 0; i < NW * 32; i = i + 1)
				w_set[i] = 10'd0;
			for (i = 0; i < NW; i = i + 1)
				w_ntab[i] = 0;
			for (i = 0; i < 256; i = i + 1)
				freed[i] = 0;
			n_warp = 0;
			n_test = 0;
			twice_reg = 0;
			overflow = 0;
		end
	endtask

	/* ---- Differences ---- */
	localparam C_WARPS = 0, C_HEADER = 1, C_MISSING = 2, C_EXTRA = 3, C_REG = 4, C_REGX = 5,
		C_QBC = 6, C_ORDER = 7, C_TABLE = 8, C_TMISS = 9, C_TEXTRA = 10, C_TVALUE = 11,
		C_FREE = 12, C_SEQ = 13, C_HANG = 14, NC = 15;
	integer total [0:NC-1];
	integer here [0:NC-1];
	integer scenes_bad [0:NC-1];
	integer scene_no, verbose;
	time started;

	function [8*12-1:0] cname;
		input integer c;
		begin
			case (c)
			C_WARPS: cname = "warps";
			C_HEADER: cname = "header";
			C_MISSING: cname = "quad-missing";
			C_EXTRA: cname = "quad-extra";
			C_REG: cname = "register";
			C_REGX: cname = "reg-written";
			C_QBC: cname = "qbc";
			C_ORDER: cname = "order";
			C_TABLE: cname = "table";
			C_TMISS: cname = "test-missing";
			C_TEXTRA: cname = "test-extra";
			C_TVALUE: cname = "test-value";
			C_FREE: cname = "free";
			C_SEQ: cname = "sequence";
			default: cname = "hang";
			endcase
		end
	endfunction

	/* Counts a difference; 1 if it is to be printed. */
	function note;
		input integer c;
		begin
			total[c] = total[c] + 1;
			if (here[c] == 0)
				scenes_bad[c] = scenes_bad[c] + 1;
			here[c] = here[c] + 1;
			note = verbose != 0 || here[c] <= 2;
		end
	endfunction

	/* ---- The sequence numbers ---- */
	integer n_seen [0:1];
	always @(posedge clk)
		if (rst_n && fl_go) begin
			if (fl_info[47:32] !== n_seen[sel][15:0]) begin
				if (note(C_SEQ))
					$display("DIFF scene %0d sequence: warp has number %0d, want %0d", scene_no,
						fl_info[47:32], n_seen[sel][15:0]);
			end
			n_seen[sel] = n_seen[sel] + 1;
		end

	/* ---- Comparison ---- */
	integer nprim, prim_pos, at;
	reg quad_used [0:NW*8-1];
	integer my_warp [0:NW-1];
	integer n_my;

	function integer quads_of;
		input [31:0] mask;
		integer i;
		begin
			quads_of = 0;
			for (i = 0; i < 8; i = i + 1)
				if (mask[4 * i])
					quads_of = i + 1;
		end
	endfunction

	function [31:0] rreg;
		input integer w, lane, r;
		rreg = w_reg[(w * 32 + lane) * 10 + r];
	endfunction

	task compare_quad;
		input integer pid;
		input integer p;	/* where the expected quad is */
		integer ewarp, eslot, nibble, care, i, s, l, r, hit_w, hit_s, hit_i, pass, key_ok;
		reg [31:0] want;
		reg [3:0] got_nibble;
		begin
			ewarp = v[p][31:16];
			eslot = v[p][15:8];
			nibble = v[p][3:0];
			care = v[p + 1];
			hit_w = -1;
			/* The same position and r6 first, then the same position. */
			for (pass = 0; pass < 2 && hit_w < 0; pass = pass + 1)
				for (i = 0; i < n_my && hit_w < 0; i = i + 1)
					for (s = 0; s < quads_of(w_mask[my_warp[i]]) && hit_w < 0; s = s + 1) begin
						key_ok = !quad_used[my_warp[i] * 8 + s] &&
							rreg(my_warp[i], 4 * s, 4) === v[p + 2 + 4] &&
							rreg(my_warp[i], 4 * s, 5) === v[p + 2 + 5];
						if (pass == 0)
							for (l = 0; l < 4; l = l + 1)
								if (rreg(my_warp[i], 4 * s + l, 6) !== v[p + 2 + 10 * l + 6])
									key_ok = 0;
						if (key_ok) begin
							hit_w = my_warp[i];
							hit_i = i;
							hit_s = s;
						end
					end
			if (hit_w < 0) begin
				if (note(C_MISSING))
					$display("DIFF scene %0d quad-missing: prim %0d warp %0d slot %0d r4 %h r5 %h r6 %h %h %h %h",
						scene_no, pid, ewarp, eslot, v[p + 6], v[p + 7], v[p + 8], v[p + 18],
						v[p + 28], v[p + 38]);
			end else begin
				quad_used[hit_w * 8 + hit_s] = 1'b1;
				if (hit_i != ewarp || hit_s != eslot) begin
					if (note(C_ORDER))
						$display("DIFF scene %0d order: prim %0d quad r4 %h r5 %h is in warp %0d slot %0d, want %0d %0d",
							scene_no, pid, v[p + 6], v[p + 7], hit_i, hit_s, ewarp, eslot);
				end
				got_nibble = w_info[hit_w][4 * hit_s +: 4];
				if (got_nibble !== nibble[3:0]) begin
					if (note(C_QBC))
						$display("DIFF scene %0d qbc: prim %0d quad r4 %h r5 %h qbc %h, want %h",
							scene_no, pid, v[p + 6], v[p + 7], got_nibble, nibble[3:0]);
				end
				for (l = 0; l < 4; l = l + 1)
					for (r = 0; r < 10; r = r + 1) begin
						want = v[p + 2 + 10 * l + r];
						if (care[r]) begin
							if (!w_set[hit_w * 32 + 4 * hit_s + l][r]) begin
								if (note(C_REG))
									$display("DIFF scene %0d register: prim %0d quad r4 %h r5 %h lane %0d r%0d is not written, want %h",
										scene_no, pid, v[p + 6], v[p + 7], l, r, want);
							end else if (rreg(hit_w, 4 * hit_s + l, r) !== want) begin
								if (note(C_REG))
									$display("DIFF scene %0d register: prim %0d quad r4 %h r5 %h lane %0d r%0d = %h, want %h",
										scene_no, pid, v[p + 6], v[p + 7], l, r,
										rreg(hit_w, 4 * hit_s + l, r), want);
							end
						end else if (r >= 7 && care[16] &&
							w_set[hit_w * 32 + 4 * hit_s + l][r]) begin
							if (note(C_REGX))
								$display("DIFF scene %0d reg-written: prim %0d lane %0d r%0d is written without fs_centroid",
									scene_no, pid, l, r);
						end
					end
			end
		end
	endtask

	/* A table address of a vertex that the primitive does not have. */
	function spare;
		input [11:0] a;
		input integer nverts, ms2;
		integer vv;
		begin
			spare = 1'b0;
			if (a >= 12'hF00 && a <= 12'hF0B) begin
				vv = (a - 12'hF00) / 4;
				spare = vv >= nverts;
			end else if (a < 12'h0C0) begin
				vv = a / 64;
				spare = vv >= nverts;
			end else if (a == 12'hFFA || a == 12'hFFB)
				spare = ms2 != 0;
		end
	endfunction

	task compare_table;
		input integer pid, w, nverts, ms2, ntab, p;
		integer i, j, found, k;
		reg [NT-1:0] used;
		begin
			used = {NT{1'b0}};
			for (i = 0; i < ntab; i = i + 1) begin
				found = 0;
				for (j = 0; j < w_ntab[w]; j = j + 1)
					if (w_taddr[w * NT + j] == v[p + 2 * i][11:0]) begin
						if (found) begin
							if (note(C_TABLE))
								$display("DIFF scene %0d table: prim %0d word %h is written twice",
									scene_no, pid, v[p + 2 * i][11:0]);
						end else if (w_tdata[w * NT + j] !== v[p + 2 * i + 1]) begin
							if (note(C_TABLE))
								$display("DIFF scene %0d table: prim %0d word %h = %h, want %h",
									scene_no, pid, v[p + 2 * i][11:0], w_tdata[w * NT + j],
									v[p + 2 * i + 1]);
						end
						found = 1;
						used[j] = 1'b1;
					end
				if (!found) begin
					if (note(C_TABLE))
						$display("DIFF scene %0d table: prim %0d word %h is not written, want %h",
							scene_no, pid, v[p + 2 * i][11:0], v[p + 2 * i + 1]);
				end
			end
			for (j = 0; j < w_ntab[w]; j = j + 1)
				if (!used[j] && !spare(w_taddr[w * NT + j], nverts, ms2)) begin
					if (note(C_TABLE))
						$display("DIFF scene %0d table: prim %0d word %h = %h is written, want nothing",
							scene_no, pid, w_taddr[w * NT + j], w_tdata[w * NT + j]);
				end
		end
	endtask

	integer n_warps_total, n_quads_total, n_tests_total, n_values;

	reg [511:0] want_depth;

	/* The depths of the samples in the mask, 0 for the others. */
	function [511:0] masked;
		input [511:0] depth;
		input [15:0] mask;
		integer b;
		begin
			for (b = 0; b < 16; b = b + 1)
				masked[32 * b +: 32] = mask[b] ? depth[32 * b +: 32] : 32'd0;
		end
	endfunction

	task compare_scene;
		integer k, i, w, n, front, layer, ntab, nwarps, pid, nverts, ms2, nquads, q, last_prim,
			t, j, found, ntests, nfree, p;
		integer want_free [0:255];
		integer warp_prim [0:NW-1];
		begin
			p = at;
			for (i = 0; i < NW * 8; i = i + 1)
				quad_used[i] = 1'b0;
			for (i = 0; i < NW; i = i + 1)
				warp_prim[i] = -1;
			for (k = 0; k < nprim; k = k + 1) begin
				pid = v[p];
				nverts = v[p + 1];
				ms2 = v[p + 2];
				nwarps = v[p + 3];
				p = p + 4;
				n_my = 0;
				for (i = 0; i < n_warp; i = i + 1)
					if (w_info[i][92:61] === pid && warp_prim[i] < 0) begin
						my_warp[n_my] = i;
						warp_prim[i] = k;
						n_my = n_my + 1;
					end
				if (n_my != nwarps) begin
					if (note(C_WARPS))
						$display("DIFF scene %0d warps: prim %0d (id %h) has %0d warps, want %0d",
							scene_no, k, pid, n_my, nwarps);
				end
				n_warps_total = n_warps_total + nwarps;
				for (i = 0; i < nwarps; i = i + 1) begin
					n = v[p];
					front = v[p + 1];
					layer = v[p + 2];
					ntab = v[p + 3];
					p = p + 4;
					if (i < n_my) begin
						w = my_warp[i];
						if (quads_of(w_mask[w]) != n || w_info[w][48] !== front[0] ||
							w_info[w][60:49] !== layer[11:0] ||
							w_mask[w] !== (32'hFFFFFFFF >> (32 - 4 * quads_of(w_mask[w])))) begin
							if (note(C_HEADER))
								$display("DIFF scene %0d header: prim %0d warp %0d mask %h front %b layer %h, want %0d quads front %0d layer %h",
									scene_no, k, i, w_mask[w], w_info[w][48], w_info[w][60:49], n,
									front, layer[11:0]);
						end
						compare_table(k, w, nverts, ms2, ntab, p);
						n_values = n_values + ntab + 3;
					end
					p = p + 2 * ntab;
				end
				nquads = v[p];
				p = p + 1;
				for (q = 0; q < nquads; q = q + 1) begin
					compare_quad(k, p);
					p = p + 42;
					n_quads_total = n_quads_total + 1;
					n_values = n_values + 40;
				end
				/* Quads that the model does not have, and qbc above the last quad. */
				for (i = 0; i < n_my; i = i + 1) begin
					w = my_warp[i];
					for (j = 0; j < quads_of(w_mask[w]); j = j + 1)
						if (!quad_used[w * 8 + j]) begin
							if (note(C_EXTRA))
								$display("DIFF scene %0d quad-extra: prim %0d warp %0d slot %0d r4 %h r5 %h r6 %h %h %h %h",
									scene_no, k, i, j, rreg(w, 4 * j, 4), rreg(w, 4 * j, 5),
									rreg(w, 4 * j, 6), rreg(w, 4 * j + 1, 6), rreg(w, 4 * j + 2, 6),
									rreg(w, 4 * j + 3, 6));
						end
					if (quads_of(w_mask[w]) < 8 &&
						(w_info[w][31:0] >> (4 * quads_of(w_mask[w]))) != 0) begin
						if (note(C_QBC))
							$display("DIFF scene %0d qbc: prim %0d warp %0d qbc %h beyond its quads",
								scene_no, k, i, w_info[w][31:0]);
					end
				end
			end
			/* Every warp belongs to a primitive, in the order of the draw. */
			last_prim = 0;
			for (i = 0; i < n_warp; i = i + 1) begin
				if (warp_prim[i] < 0) begin
					if (note(C_WARPS))
						$display("DIFF scene %0d warps: a warp has PRIMITIVE_ID %h", scene_no,
							w_info[i][92:61]);
				end else if (warp_prim[i] < last_prim) begin
					if (note(C_ORDER))
						$display("DIFF scene %0d order: warp %0d of prim %0d after prim %0d", scene_no,
							i, warp_prim[i], last_prim);
				end else
					last_prim = warp_prim[i];
			end
			/* Early tests. */
			ntests = v[p];
			p = p + 1;
			for (i = 0; i < n_test; i = i + 1)
				e_used[i] = 1'b0;
			/* A request matches one of the model with the same place and mask,
			 * in any order; an equal one first. */
			for (t = 0; t < ntests; t = t + 1) begin
				for (j = 0; j < 16; j = j + 1)
					want_depth[32 * j +: 32] = v[p + 3 + j];
				found = -1;
				for (i = 0; i < n_test && found < 0; i = i + 1)
					if (!e_used[i] && e_xy[i] === v[p] && e_mask[i] === v[p + 1][15:0] &&
							e_fl[i] === v[p + 2] &&
							masked(e_depth[i], e_mask[i]) === want_depth)
						found = i;
				for (i = 0; i < n_test && found < 0; i = i + 1)
					if (!e_used[i] && e_xy[i] === v[p] && e_mask[i] === v[p + 1][15:0])
						found = i;
				if (found < 0) begin
					if (note(C_TMISS))
						$display("DIFF scene %0d test-missing: x %0d y %0d mask %h", scene_no,
							v[p][15:0], v[p][31:16], v[p + 1][15:0]);
				end else begin
					e_used[found] = 1'b1;
					if (e_fl[found] !== v[p + 2]) begin
						if (note(C_TVALUE))
							$display("DIFF scene %0d test-value: x %0d y %0d mask %h front/layer %h, want %h",
								scene_no, v[p][15:0], v[p][31:16], v[p + 1][15:0],
								e_fl[found], v[p + 2]);
					end
					for (j = 0; j < 16; j = j + 1)
						if (v[p + 1][j] && e_depth[found][32 * j +: 32] !== v[p + 3 + j]) begin
							if (note(C_TVALUE))
								$display("DIFF scene %0d test-value: x %0d y %0d bit %0d depth %h, want %h",
									scene_no, v[p][15:0], v[p][31:16], j,
									e_depth[found][32 * j +: 32], v[p + 3 + j]);
						end
				end
				p = p + 19;
				n_values = n_values + 2;
				for (j = 0; j < 16; j = j + 1)
					if (v[p - 18][j])
						n_values = n_values + 1;
			end
			n_tests_total = n_tests_total + ntests;
			for (i = 0; i < n_test; i = i + 1)
				if (!e_used[i]) begin
					if (note(C_TEXTRA))
						$display("DIFF scene %0d test-extra: x %0d y %0d mask %h", scene_no,
							e_xy[i][15:0], e_xy[i][31:16], e_mask[i]);
				end
			/* Entries. */
			for (i = 0; i < 256; i = i + 1)
				want_free[i] = 0;
			nfree = v[p];
			p = p + 1;
			for (i = 0; i < nfree; i = i + 1) begin
				want_free[v[p]] = v[p + 1];
				p = p + 2;
			end
			for (i = 0; i < 256; i = i + 1)
				if (freed[i] != want_free[i]) begin
					if (note(C_FREE))
						$display("DIFF scene %0d free: entry %0d comes back %0d times, want %0d",
							scene_no, i, freed[i], want_free[i]);
				end
			if (twice_reg != 0) begin
				if (note(C_REGX))
					$display("DIFF scene %0d reg-written: %0d registers written twice or out of range",
						scene_no, twice_reg);
			end
			if (overflow != 0) begin
				$display("FAIL atg_rx_model: scene %0d has more output than the testbench holds",
					scene_no);
				$finish;
			end
			at = p;
		end
	endtask

	/* Skips the expected part of a scene that is not run. */
	task skip_expected;
		integer k, i, nwarps, n;
		begin
			for (k = 0; k < nprim; k = k + 1) begin
				nwarps = v[at + 3];
				at = at + 4;
				for (i = 0; i < nwarps; i = i + 1)
					at = at + 4 + 2 * v[at + 3];
				at = at + 1 + 42 * v[at];
			end
			at = at + 1 + 19 * v[at];
			at = at + 1 + 2 * v[at];
		end
	endtask

	/* ---- Driving ---- */
	/* Sends the primitives at prim_pos; with abort_at >= 0 raises sess_abort after
	 * that many cycles.  Ends when the RX is idle. */
	task run_draw;
		input integer abort_at;
		integer k, cyc, idle, gap, aborted;
		begin
			k = 0;
			idle = 0;
			gap = 0;
			aborted = 0;
			prim_valid = 1'b0;
			for (cyc = 0; idle < 40; cyc = cyc + 1) begin
				if (cyc == abort_at) begin
					aborted = 1;
					sess_abort = 1'b1;
					prim_valid = 1'b0;
				end
				if (!aborted && !prim_valid && k < nprim && gap == 0) begin
					prim_valid = 1'b1;
					prim_vtx = v[prim_pos + 3 * k][25:0];
					prim_free = v[prim_pos + 3 * k + 1][2:0];
					prim_id = v[prim_pos + 3 * k + 2];
					prim_last = k == nprim - 1;
				end
				@(posedge clk);
				if (prim_valid && prim_ready) begin
					k = k + 1;
					#1 prim_valid = 1'b0;
					gap = ($random(seed) & 3) == 0 ? ($random(seed) & 31) : 0;
				end
				@(negedge clk);
				if (gap > 0)
					gap = gap - 1;
				if (!busy && !prim_valid && (aborted || k == nprim) && !fl_req)
					idle = idle + 1;
				else
					idle = 0;
				if (cyc > 200000) begin
					$display("FAIL atg_rx_model: scene %0d does not end (abort %0d, %0d of %0d primitives sent)",
						scene_no, aborted, k, nprim);
					$finish;
				end
			end
			if (aborted) begin
				repeat (4) @(negedge clk);
				sess_abort = 1'b0;
				repeat (8) @(negedge clk);
			end
		end
	endtask

	integer n_scene, s, i, n_state, npt, only, shape, abort_first, at_state, at_pt, pos,
		ran, aborts, bad_scenes, after, c, fd;
	reg [8*256-1:0] vec_name;
	reg [31:0] word;

	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		if (!$value$plusargs("vec=%s", vec_name))
			vec_name = "sim/vec/rx_model.txt";
		if (!$value$plusargs("scene=%d", only))
			only = -1;
		verbose = $test$plusargs("verbose") ? 1 : 0;
		/* Word by word: $readmemh warns about a file shorter than the memory. */
		fd = $fopen(vec_name, "r");
		if (fd == 0) begin
			$display("FAIL atg_rx_model: no vector file");
			$finish;
		end
		for (i = 0; i < MAXW && $fscanf(fd, "%h", word) == 1; i = i + 1)
			v[i] = word;
		$fclose(fd);
		for (c = 0; c < NC; c = c + 1) begin
			total[c] = 0;
			scenes_bad[c] = 0;
		end
		for (i = 0; i < 32768; i = i + 1)
			pt_mem[i] = 32'hDEADBEEF;
		n_seen[0] = 0;
		n_seen[1] = 0;
		n_launch = 0;
		n_warps_total = 0;
		n_quads_total = 0;
		n_tests_total = 0;
		n_values = 0;
		ran = 0;
		aborts = 0;
		bad_scenes = 0;
		grant_delay = 0;
		early_rule = 0;
		clear_outputs;
		/* Both shapes see the reset. */
		repeat (4) @(negedge clk);
		sel = 1'b1;
		repeat (4) @(negedge clk);
		sel = 1'b0;
		rst_n = 1'b1;
		repeat (8) @(negedge clk);
		n_scene = v[0];
		pos = 1;
		for (s = 0; s < n_scene; s = s + 1) begin
			scene_no = v[pos];
			shape = v[pos + 1];
			grant_delay = v[pos + 2];
			early_rule = v[pos + 3];
			abort_first = v[pos + 4];
			n_state = v[pos + 5];
			at_state = pos + 6;
			pos = at_state + 2 * n_state;
			npt = v[pos];
			at_pt = pos + 1;
			pos = at_pt + 3 * npt;
			nprim = v[pos];
			prim_pos = pos + 1;
			at = prim_pos + 3 * nprim;
			if (only >= 0 && only != scene_no) begin
				skip_expected;
				pos = at;
			end else begin
				ran = ran + 1;
				started = $time;
				sel = shape[0];
				for (i = 0; i < npt; i = i + 1)
					pt_mem[{v[at_pt + 3 * i][7:0], v[at_pt + 3 * i + 1][6:0]}] =
						v[at_pt + 3 * i + 2];
				@(negedge clk);
				for (i = 0; i < n_state; i = i + 1) begin
					st_we = 1'b1;
					st_idx = v[at_state + 2 * i][8:0];
					st_wdata = v[at_state + 2 * i + 1];
					@(negedge clk);
				end
				st_we = 1'b0;
				repeat (24) @(negedge clk);
				for (c = 0; c < NC; c = c + 1)
					here[c] = 0;
				if (abort_first != 0) begin
					clear_outputs;
					run_draw(1 + ($random(seed) & 127));
					aborts = aborts + 1;
					clear_outputs;
					run_draw(100 + ($random(seed) & 1023));
					aborts = aborts + 1;
				end
				clear_outputs;
				run_draw(-1);
				compare_scene;
				if (verbose)
					$display("scene %0d: shape %0d, %0d ns", scene_no, shape, $time - started);
				pos = at;
				after = 0;
				for (c = 0; c < NC; c = c + 1)
					after = after + here[c];
				if (after != 0)
					bad_scenes = bad_scenes + 1;
			end
		end
		$display("atg_rx_model: %0d scenes (%0d aborts), %0d warps, %0d quads, %0d early requests, %0d values",
			ran, aborts, n_warps_total, n_quads_total, n_tests_total, n_values);
		after = 0;
		for (c = 0; c < NC; c = c + 1) begin
			after = after + total[c];
			if (total[c] != 0)
				$display("  %0s: %0d differences in %0d scenes", cname(c), total[c], scenes_bad[c]);
		end
		if (after == 0 && ran > 0)
			$display("PASS atg_rx_model");
		else
			$display("FAIL atg_rx_model: %0d differences, %0d of %0d scenes", after, bad_scenes,
				ran);
		$finish;
	end
endmodule

`default_nettype wire
