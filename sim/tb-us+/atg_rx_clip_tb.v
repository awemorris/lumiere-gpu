/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_clip_tb: 60 primitives read from a PT model (all inside, all
 * outside, one and two vertices behind the near plane, random) and 4
 * DRAW_RAW triangles through atg_rx_clip; each cl_tri compared with the
 * reference model's (sim/vec/rx_clip.txt from rx-vectors).
 * pt_busy is random and no PT read may happen under it; cl_ready is
 * random.  Then the CAPS[30] cases of sim/vec/rx_clip2.txt (from
 * rx-clip-vectors, the model's clip2): lines, points, DEPTH_CLAMP,
 * the w, far and guard-band planes, the last-use flags and rasterizer
 * discard, each with its STATE writes; every output word by word, the
 * kind included.  With +exp every vector runs again with STATE 0x1FA
 * (the vertices' LAYER and VIEWPORT_INDEX) set and those words 0.  Last, in
 * both runs, triangles whose first vertex has a LAYER, a VIEWPORT_INDEX
 * and a word 70, the last not selected.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_clip_tb;
	localparam MAXC = 512;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg st_we = 1'b0, raw_kick = 1'b0, prim_valid = 1'b0, prim_last = 1'b0;
	reg [8:0] st_idx = 0;
	reg [31:0] st_wdata = 0;
	reg [25:0] prim_vtx = 0;
	reg [2:0] prim_free = 0;
	reg [31:0] prim_id = 32'd0;
	wire [31:0] cl_prim_id, cl_layer, cl_vp_idx;
	reg [95:0] hdr [0:255];		/* the entry's words 70, 69 and 68 */
	integer e_hdr = 0, n_hdr = 0;
	reg with_exp;
	reg pt_busy = 1'b0, cl_ready = 1'b0;
	reg [31:0] pt_rdata = 0;
	wire prim_ready, pt_rd, cl_valid, cl_last, busy;
	wire [7:0] pt_idx;
	wire [6:0] pt_word;
	wire [701:0] cl_tri;

	atg_rx_clip dut (.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx),
		.st_wdata(st_wdata), .raw_kick(raw_kick), .sess_abort(1'b0), .prim_valid(prim_valid),
		.prim_ready(prim_ready), .prim_vtx(prim_vtx), .prim_free(prim_free),
		.prim_last(prim_last), .prim_id(prim_id), .pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word),
		.pt_rdata(pt_rdata), .pt_busy(pt_busy), .pt_active(), .cl_valid(cl_valid), .cl_ready(cl_ready),
		.cl_prim_id(cl_prim_id), .cl_layer(cl_layer), .cl_vp_idx(cl_vp_idx),
		.cl_tri(cl_tri), .cl_last(cl_last), .busy(busy));

	/* ENABLE_CPOLY = 0 instance */
	reg nc_prim_valid = 1'b0, nc_prim_last = 1'b0;
	reg [25:0] nc_prim_vtx = 26'd0;
	reg [2:0] nc_prim_free = 3'd0;
	wire nc_prim_ready, nc_pt_rd, nc_cl_valid, nc_cl_last, nc_busy;
	wire [7:0] nc_pt_idx;
	wire [6:0] nc_pt_word;
	wire [701:0] nc_cl_tri;
	reg nc_pt_busy = 1'b0, nc_cl_ready = 1'b1;
	reg [31:0] nc_pt_pipe1 = 32'd0, nc_pt_pipe2 = 32'd0, nc_pt_rdata = 32'd0;

	atg_rx_clip #(.ENABLE_CPOLY(0)) dut_nocpoly (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx),
		.st_wdata(st_wdata), .raw_kick(raw_kick), .sess_abort(1'b0),
		.prim_valid(nc_prim_valid), .prim_ready(nc_prim_ready),
		.prim_vtx(nc_prim_vtx), .prim_free(nc_prim_free),
		.prim_last(nc_prim_last), .prim_id(32'd0), .pt_rd(nc_pt_rd), .pt_idx(nc_pt_idx), .pt_word(nc_pt_word),
		.pt_rdata(nc_pt_rdata), .pt_busy(nc_pt_busy), .pt_active(),
		.cl_valid(nc_cl_valid), .cl_ready(nc_cl_ready),
		.cl_tri(nc_cl_tri), .cl_last(nc_cl_last), .busy(nc_busy));

	always @(posedge clk) begin
		nc_pt_pipe1 <= pt[nc_pt_idx][nc_pt_word[1:0]];
		nc_pt_pipe2 <= nc_pt_pipe1;
		nc_pt_rdata <= nc_pt_pipe2;
	end

	reg [31:0] pt [0:255][0:3];
	reg [701:0] exp_c [0:MAXC-1];
	reg exp_l [0:MAXC-1];
	reg exp_last [0:MAXC-1];	/* the last output of its primitive */
	integer exp_n = 0, got = 0;
	integer e_pass = 0, e_near = 0, e_raw = 0, e_busy = 0;
	integer e_nocpoly = 0, e_guard_w = 0;
	reg check_exp = 1'b0;
	integer is_raw [0:MAXC-1];
	integer is_near [0:MAXC-1];
	integer sect_of [0:MAXC-1];	/* -1: rx_clip.txt; 0-7: rx_clip2.txt's section */
	integer e_s [0:7];
	integer e_lu = 0, nfail = 0;
	reg [8:0] sidx;
	reg [31:0] sval;
	integer sect, kind, lst;
	integer fd, code, i, j, seed, nt, cnt;
	reg [7:0] tag;
	reg [31:0] wv [0:11];
	reg [7:0] e0, e1, e2;
	reg [2:0] fr;
	reg [699:0] cv;

	/* the PT model: 3-cycle read latency */
	reg [31:0] pt_pipe1, pt_pipe2;
	always @(posedge clk) begin
		pt_busy <= ($random(seed) & 3) == 0;
		cl_ready <= ($random(seed) & 1) != 0;
		if (pt_rd) begin
			if (pt_busy) begin
				e_busy = e_busy + 1;
				$display("FAIL atg_rx_clip: PT read under pt_busy");
			end
		end
		pt_pipe1 <= pt_word == 7'd68 ? hdr[pt_idx][31:0] :
			pt_word == 7'd69 ? hdr[pt_idx][63:32] :
			pt_word == 7'd70 ? hdr[pt_idx][95:64] : pt[pt_idx][pt_word[1:0]];
		pt_pipe2 <= pt_pipe1;
		pt_rdata <= pt_pipe2;
		if (check_exp && cl_valid && cl_ready) begin
			if (got < exp_n && cl_tri[698:696] != 3'd0 && !exp_last[got]) begin
				e_lu = e_lu + 1;
				$display("FAIL atg_rx_clip: output %0d has last-use flags but is not its primitive's last", got);
			end
			if (got >= exp_n || cl_tri !== exp_c[got] || cl_last !== exp_l[got]) begin
				if (got < exp_n && sect_of[got] >= 0)
					e_s[sect_of[got]] = e_s[sect_of[got]] + 1;
				else if (is_raw[got])
					e_raw = e_raw + 1;
				else if (is_near[got])
					e_near = e_near + 1;
				else
					e_pass = e_pass + 1;
				nfail = nfail + 1;
				if (nfail < 8)
					$display("FAIL atg_rx_clip: triangle %0d last %b\n got %h\n exp %h", got,
						cl_last, cl_tri, exp_c[got]);
			end
			got = got + 1;
		end
	end

	task st_put;
		input [8:0] i_;
		input [31:0] v;
		begin
			st_we <= 1'b1;
			st_idx <= i_;
			st_wdata <= v;
			@(posedge clk);
			st_we <= 1'b0;
		end
	endtask

	/* One triangle inside the volume whose vertex 0 has the three words. */
	task send_hdr;
		input [31:0] layer, vp, pid, want_layer, want_vp;
		input drop;
		begin
			hdr[8'd249] = {pid, vp, layer};
			prim_id <= 32'd77 + n_hdr;
			prim_valid <= 1'b1;
			prim_vtx <= {2'd2, 8'd251, 8'd250, 8'd249};
			prim_free <= 3'd0;
			prim_last <= 1'b1;
			@(posedge clk);
			while (!prim_ready)
				@(posedge clk);
			prim_valid <= 1'b0;
			@(posedge clk);
			while (!(cl_valid && cl_ready))
				@(posedge clk);
			if ((cl_tri[127:0] === {32'h3F800000, 96'd0}) !== drop ||
				(!drop && (cl_layer !== want_layer || cl_vp_idx !== want_vp ||
				cl_prim_id !== 32'd77 + n_hdr))) begin
				e_hdr = e_hdr + 1;
				$display("FAIL atg_rx_clip.hdr: %0d layer %0d vp %0d id %0d empty %b", n_hdr,
					cl_layer, cl_vp_idx, cl_prim_id, cl_tri[127:0] === {32'h3F800000, 96'd0});
			end
			n_hdr = n_hdr + 1;
			while (busy)
				@(posedge clk);
		end
	endtask

	reg nc_got_out;
	task send_tri_both;
		input [7:0] i0, i1, i2;
		input exp_accept;
		input exp_guard;
		begin
			nc_prim_valid <= 1'b1;
			nc_prim_vtx <= {2'd2, i2, i1, i0};
			nc_prim_free <= 3'd0;
			nc_prim_last <= 1'b1;

			prim_valid <= 1'b1;
			prim_vtx <= {2'd2, i2, i1, i0};
			prim_free <= 3'd0;
			prim_last <= 1'b1;

			@(posedge clk);
			while (!prim_ready || !nc_prim_ready)
				@(posedge clk);
			prim_valid <= 1'b0;
			nc_prim_valid <= 1'b0;
			@(posedge clk);

			nc_got_out = 1'b0;
			while (busy || nc_busy) begin
				if (nc_cl_valid && nc_cl_ready) begin
					nc_got_out = 1'b1;
					if (exp_accept) begin
						if (nc_cl_tri[127:0] === {32'h3F800000, 32'd0, 32'd0, 32'd0} || nc_cl_tri[701:700] !== 2'd2) begin
							e_nocpoly = e_nocpoly + 1;
							$display("FAIL atg_rx_clip.nocpoly: triangle (%0d,%0d,%0d) dropped (got EMPTY %h)",
								i0, i1, i2, nc_cl_tri[31:0]);
						end
					end else begin
						if (nc_cl_tri[127:0] !== {32'h3F800000, 32'd0, 32'd0, 32'd0}) begin
							e_nocpoly = e_nocpoly + 1;
							$display("FAIL atg_rx_clip.nocpoly: triangle (%0d,%0d,%0d) expected drop but accepted nc_cl_tri[127:0]=%h",
								i0, i1, i2, nc_cl_tri[127:0]);
						end
					end
				end
				@(posedge clk);
			end
			if (exp_accept && !nc_got_out) begin
				e_nocpoly = e_nocpoly + 1;
				$display("FAIL atg_rx_clip.nocpoly: triangle (%0d,%0d,%0d) no output produced", i0, i1, i2);
			end

			if (dut.r_guard !== exp_guard) begin
				e_guard_w = e_guard_w + 1;
				$display("FAIL atg_rx_clip.guard_w: triangle (%0d,%0d,%0d) r_guard got %b exp %b",
					i0, i1, i2, dut.r_guard, exp_guard);
			end
			if (dut.r_accept !== exp_accept) begin
				e_nocpoly = e_nocpoly + 1;
				$display("FAIL atg_rx_clip.guard_w: triangle (%0d,%0d,%0d) dut.r_accept got %b exp %b",
					i0, i1, i2, dut.r_accept, exp_accept);
			end
		end
	endtask

	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		with_exp = $test$plusargs("exp");
		for (i = 0; i < 256; i = i + 1)
			hdr[i] = 96'd0;
		fd = $fopen("sim/vec/rx_clip.txt", "r");
		if (fd == 0) begin
			$display("FAIL atg_rx_clip: no sim/vec/rx_clip.txt");
			$finish;
		end
		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);

		/* Directed test: w-transitions across primitives and ENABLE_CPOLY=0 */
		/* Triangle 0: right after reset (v2 w=0.25). Inside frustum */
		pt[240][0] = 32'h3D4CCCCD; pt[240][1] = 32'h3D4CCCCD; pt[240][2] = 32'h3D4CCCCD; pt[240][3] = 32'h3E800000;
		pt[241][0] = 32'hBD4CCCCD; pt[241][1] = 32'h3D4CCCCD; pt[241][2] = 32'h3D4CCCCD; pt[241][3] = 32'h3E800000;
		pt[242][0] = 32'h00000000; pt[242][1] = 32'hBD4CCCCD; pt[242][2] = 32'h3D4CCCCD; pt[242][3] = 32'h3E800000;
		send_tri_both(8'd240, 8'd241, 8'd242, 1'b1, 1'b0);

		/* Triangle 1: last vertex w differs from previous (prev w=0.25, now w=2.0, x=1.5). Inside frustum */
		pt[243][0] = 32'h3DCCCCCD; pt[243][1] = 32'h3DCCCCCD; pt[243][2] = 32'h3F000000; pt[243][3] = 32'h40000000;
		pt[244][0] = 32'hBDCCCCCD; pt[244][1] = 32'h3DCCCCCD; pt[244][2] = 32'h3F000000; pt[244][3] = 32'h40000000;
		pt[245][0] = 32'h3FC00000; pt[245][1] = 32'h3FC00000; pt[245][2] = 32'h3F000000; pt[245][3] = 32'h40000000;
		send_tri_both(8'd243, 8'd244, 8'd245, 1'b1, 1'b0);

		/* Triangle 2: last vertex w differs (prev w=2.0, now w=0.5, 4w=2.0, x=3.0). Outside guard band */
		pt[246][0] = 32'h3DCCCCCD; pt[246][1] = 32'h3DCCCCCD; pt[246][2] = 32'h3DCCCCCD; pt[246][3] = 32'h3F000000;
		pt[247][0] = 32'hBDCCCCCD; pt[247][1] = 32'h3DCCCCCD; pt[247][2] = 32'h3DCCCCCD; pt[247][3] = 32'h3F000000;
		pt[248][0] = 32'h40400000; pt[248][1] = 32'h3DCCCCCD; pt[248][2] = 32'h3DCCCCCD; pt[248][3] = 32'h3F000000;
		send_tri_both(8'd246, 8'd247, 8'd248, 1'b0, 1'b1);

		/* Triangle 3: last vertex w differs (prev w=0.5, now w=1.0, x=0.5). Back inside frustum */
		pt[249][0] = 32'h3DCCCCCD; pt[249][1] = 32'h3DCCCCCD; pt[249][2] = 32'h3DCCCCCD; pt[249][3] = 32'h3F800000;
		pt[250][0] = 32'hBDCCCCCD; pt[250][1] = 32'h3DCCCCCD; pt[250][2] = 32'h3DCCCCCD; pt[250][3] = 32'h3F800000;
		pt[251][0] = 32'h3F000000; pt[251][1] = 32'h3F000000; pt[251][2] = 32'h3DCCCCCD; pt[251][3] = 32'h3F800000;
		send_tri_both(8'd249, 8'd250, 8'd251, 1'b1, 1'b0);

		/* Reset DUTs prior to rx_clip.txt vector test */
		rst_n <= 1'b0;
		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);
		if (with_exp)
			st_put(9'h1FA, 32'd3);
		check_exp <= 1'b1;
		code = 1;
		cnt = 0;
		while (code > 0) begin
			code = $fscanf(fd, "%c", tag);
			if (tag == "P") begin
				code = $fscanf(fd, " %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %d\n",
					wv[0], wv[1], wv[2], wv[3], wv[4], wv[5], wv[6], wv[7], wv[8], wv[9],
					wv[10], wv[11], e0, e1, e2, fr, nt);
				for (j = 0; j < 4; j = j + 1) begin
					pt[e0][j] = wv[j];
					pt[e1][j] = wv[4 + j];
					pt[e2][j] = wv[8 + j];
				end
				for (i = 0; i < nt; i = i + 1) begin
					code = $fscanf(fd, "C %h\n", cv);
					exp_c[exp_n] = {2'd2, cv};
					exp_l[exp_n] = i == nt - 1 && cnt[0];
					is_raw[exp_n] = 0;
					is_near[exp_n] = wv[2][31] || wv[6][31] || wv[10][31];
					sect_of[exp_n] = -1;
					exp_last[exp_n] = i == nt - 1;
					exp_n = exp_n + 1;
				end
				prim_valid <= 1'b1;
				prim_vtx <= {2'd2, e2, e1, e0};
				prim_free <= fr;
				prim_last <= cnt[0];
				@(posedge clk);
				while (!prim_ready)
					@(posedge clk);
				prim_valid <= 1'b0;
				@(posedge clk);
				while (busy)
					@(posedge clk);
				cnt = cnt + 1;
			end else if (tag == "R") begin
				code = $fscanf(fd, " %h %h %h %h %h %h %h %h %h\n", wv[0], wv[1], wv[2], wv[3],
					wv[4], wv[5], wv[6], wv[7], wv[8]);
				code = $fscanf(fd, "C %h\n", cv);
				exp_c[exp_n] = {2'd2, cv};
				exp_l[exp_n] = 1'b1;
				is_raw[exp_n] = 1;
				is_near[exp_n] = 0;
				sect_of[exp_n] = -1;
				exp_last[exp_n] = 1'b1;
				exp_n = exp_n + 1;
				for (j = 0; j < 9; j = j + 1)
					st_put(9'h1E0 + j, wv[j]);
				raw_kick <= 1'b1;
				@(posedge clk);
				raw_kick <= 1'b0;
				@(posedge clk);
				while (busy)
					@(posedge clk);
			end else
				code = 0;
		end
		$fclose(fd);

		/* the CAPS[30] cases */
		for (i = 0; i < 8; i = i + 1)
			e_s[i] = 0;
		fd = $fopen("sim/vec/rx_clip2.txt", "r");
		if (fd == 0) begin
			$display("FAIL atg_rx_clip: no sim/vec/rx_clip2.txt");
			$finish;
		end
		code = 1;
		while (code > 0) begin
			code = $fscanf(fd, "%c", tag);
			if (tag == "S") begin
				code = $fscanf(fd, " %h %h\n", sidx, sval);
				st_put(sidx, sval);
			end else if (tag == "P") begin
				code = $fscanf(fd, " %d %d %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %d %d\n",
					sect, kind, wv[0], wv[1], wv[2], wv[3], wv[4], wv[5], wv[6], wv[7], wv[8],
					wv[9], wv[10], wv[11], e0, e1, e2, fr, lst, nt);
				for (j = 0; j < 4; j = j + 1) begin
					pt[e0][j] = wv[j];
					pt[e1][j] = wv[4 + j];
					pt[e2][j] = wv[8 + j];
				end
				for (i = 0; i < nt; i = i + 1) begin
					code = $fscanf(fd, "C %h\n", exp_c[exp_n]);
					exp_l[exp_n] = i == nt - 1 && lst != 0;
					exp_last[exp_n] = i == nt - 1;
					is_raw[exp_n] = 0;
					is_near[exp_n] = 0;
					sect_of[exp_n] = sect;
					exp_n = exp_n + 1;
				end
				prim_valid <= 1'b1;
				prim_vtx <= {kind[1:0], e2, e1, e0};
				prim_free <= fr;
				prim_last <= lst != 0;
				@(posedge clk);
				while (!prim_ready)
					@(posedge clk);
				prim_valid <= 1'b0;
				@(posedge clk);
				while (busy)
					@(posedge clk);
				cnt = cnt + 1;
			end else
				code = 0;
		end
		$fclose(fd);
		repeat (4) @(posedge clk);

		/* LAYER, VIEWPORT_INDEX and the primitive's number */
		check_exp <= 1'b0;
		rst_n <= 1'b0;
		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);
		pt[249][0] = 32'h3DCCCCCD; pt[249][1] = 32'h3DCCCCCD; pt[249][2] = 32'h3DCCCCCD; pt[249][3] = 32'h3F800000;
		pt[250][0] = 32'hBDCCCCCD; pt[250][1] = 32'h3DCCCCCD; pt[250][2] = 32'h3DCCCCCD; pt[250][3] = 32'h3F800000;
		pt[251][0] = 32'h3F000000; pt[251][1] = 32'h3F000000; pt[251][2] = 32'h3DCCCCCD; pt[251][3] = 32'h3F800000;
		st_put(9'h1FA, 32'd3);
		st_put(9'h02B, 32'd2 << 9);	/* two layers */
		send_hdr(32'd0, 32'd0, 32'd9, 32'd0, 32'd0, 1'b0);
		send_hdr(32'd1, 32'd5, 32'd9, 32'd1, 32'd5, 1'b0);
		send_hdr(32'd2, 32'd0, 32'd9, 32'd0, 32'd0, 1'b1);
		send_hdr(32'h10000, 32'd0, 32'd9, 32'd0, 32'd0, 1'b1);
		send_hdr(32'd0, 32'd1, 32'd0, 32'd0, 32'd1, 1'b0);
		st_put(9'h02B, 32'h103 | (32'd2 << 9));	/* view 3 of a multiview draw */
		send_hdr(32'd1, 32'd0, 32'd9, 32'd3, 32'd0, 1'b0);
		if (e_hdr == 0)
			$display("PASS atg_rx_clip.hdr");

		if (got != exp_n) begin
			e_pass = e_pass + 1;
			$display("FAIL atg_rx_clip: %0d of %0d triangles", got, exp_n);
		end
		$display("atg_rx_clip: %0d primitives, %0d triangles", cnt, got);
		if (e_pass == 0)
			$display("PASS atg_rx_clip.pass");
		if (e_near == 0)
			$display("PASS atg_rx_clip.near");
		if (e_raw == 0)
			$display("PASS atg_rx_clip.raw");
		if (e_busy == 0)
			$display("PASS atg_rx_clip.ptbusy");
		if (e_s[0] == 0)
			$display("PASS atg_rx_clip.line");
		if (e_s[1] == 0)
			$display("PASS atg_rx_clip.point");
		if (e_s[2] == 0)
			$display("PASS atg_rx_clip.clampw");
		if (e_s[3] == 0)
			$display("PASS atg_rx_clip.wneg");
		if (e_s[4] == 0 && e_guard_w == 0)
			$display("PASS atg_rx_clip.guard");
		if (e_s[5] == 0)
			$display("PASS atg_rx_clip.guardline");
		if (e_s[6] == 0 && e_lu == 0)
			$display("PASS atg_rx_clip.lastuse");
		if (e_s[7] == 0)
			$display("PASS atg_rx_clip.discard");
		if (e_nocpoly == 0)
			$display("PASS atg_rx_clip.nocpoly");
		if (e_pass + e_near + e_raw + e_busy + e_lu + e_s[0] + e_s[1] + e_s[2] + e_s[3] +
			e_s[4] + e_s[5] + e_s[6] + e_s[7] + e_nocpoly + e_guard_w + e_hdr == 0)
			$display("PASS atg_rx_clip");
		$finish;
	end
endmodule

`default_nettype wire
