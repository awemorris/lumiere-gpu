/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_pt_tb: atg_su_pt (NPHYS 8, 4 warps, 128 entries = 4 blocks, 64
 * varyings: the KC705's PT words 0-67) driven like atg_su: grants (pt_take with a slot), exp lane
 * groups of vertex warps on the execution bus, vl_go, warp ends, RX's
 * reads and frees.
 *   pt    — vertex exports (position 0-3, varyings 0x10+k, random lanes of
 *           the side-effect mask) land in entry base + lane and read back;
 *           fragment warps' exp, point size 0x004 and targets past the
 *           varyings are not stored.
 *   alloc — a reference count per 32-entry block: pt_ok/pt_base (lowest
 *           free block), vl_go returning the lanes outside vl_mask (also
 *           mask 0), pt_free; pt_done only after the owning warp's end,
 *           cleared at the next take, not set by an earlier owner's end.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_pt_tb;
	`include "atg_su_uop.vh"
	localparam NPHYS = 8, G = 4, NE = 128, NB = 4, VW = 64, WPV = 68;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg x_valid = 1'b0;
	reg [1:0] x_warp = 0;
	reg [1:0] x_grp = 0;
	reg [ATG_UOP_W-1:0] x_uop = 0;
	reg [NPHYS*32-1:0] x_b = 0;
	reg [2*NPHYS-1:0] x_mask = 0;
	reg [31:0] x_info = 0;
	reg pt_rd = 1'b0, pt_free = 1'b0, pt_take = 1'b0, vl_go = 1'b0, wc_end = 1'b0;
	reg [7:0] pt_idx = 0, pt_free_idx = 0;
	reg [6:0] pt_word = 0;
	reg [1:0] pt_warp = 0, wc_warp = 0;
	reg [31:0] vl_mask = 0;
	wire [31:0] pt_rdata;
	wire pt_ok;
	wire [7:0] pt_base, pt_done;

	atg_su_pt #(.NPHYS(NPHYS), .PT_ENTRIES(NE), .VARY_WORDS(VW)) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .x_valid(x_valid), .x_warp(x_warp), .x_grp(x_grp),
		.pt_exp_valid(1'b0), .pt_exp_ready(), .pt_exp_end(1'b0), .pt_exp_blk(3'd0),
		.pt_exp_grp({2{1'b0}}), .pt_exp_word(7'd0), .pt_exp_mask({NPHYS{1'b0}}), .pt_exp_data({(NPHYS*32){1'b0}}),
		.scrub(1'b0), .scrub_busy(),
		.x_uop(x_uop), .x_b(x_b), .x_mask(x_mask), .x_info(x_info),
		.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(pt_rdata),
		.pt_free(pt_free), .pt_free_idx(pt_free_idx), .pt_ok(pt_ok), .pt_take(pt_take),
		.pt_warp(pt_warp), .pt_base(pt_base), .vl_go(vl_go), .vl_mask(vl_mask),
		.pt_done(pt_done), .wc_end(wc_end), .wc_warp(wc_warp));

	/* Board shape: NPHYS=4, NWARPS=2, WARP_W=2, GRP_W=3, PT_ENTRIES=64, VARY_WORDS=64 */
	reg bx_valid = 1'b0, bpt_rd = 1'b0, bpt_free = 1'b0, bpt_take = 1'b0, bvl_go = 1'b0, bwc_end = 1'b0, bscrub = 1'b0;
	reg [1:0] bx_warp = 0, bpt_warp = 0, bwc_warp = 0;
	reg [2:0] bx_grp = 0;
	reg [ATG_UOP_W-1:0] bx_uop = 0;
	reg [127:0] bx_b = 0;
	reg [7:0] bx_mask = 0;
	reg [31:0] bx_info = 0, bvl_mask = 0;
	reg [7:0] bpt_idx = 0, bpt_free_idx = 0;
	reg [6:0] bpt_word = 0;
	wire [31:0] bpt_rdata;
	wire bpt_ok, bscrub_busy;
	wire [7:0] bpt_base, bpt_done;
	integer b_err = 0, sc_cyc = 0;

	atg_su_pt #(.NPHYS(4), .NWARPS(2), .WARP_W(2), .GRP_W(3), .PT_ENTRIES(64), .VARY_WORDS(64)) dut_board (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .x_valid(bx_valid), .x_warp(bx_warp), .x_grp(bx_grp),
		.pt_exp_valid(1'b0), .pt_exp_ready(), .pt_exp_end(1'b0), .pt_exp_blk(3'd0),
		.pt_exp_grp(3'd0), .pt_exp_word(7'd0), .pt_exp_mask(4'd0), .pt_exp_data(128'd0),
		.scrub(bscrub), .scrub_busy(bscrub_busy),
		.x_uop(bx_uop), .x_b(bx_b), .x_mask(bx_mask), .x_info(bx_info),
		.pt_rd(bpt_rd), .pt_idx(bpt_idx), .pt_word(bpt_word), .pt_rdata(bpt_rdata),
		.pt_free(bpt_free), .pt_free_idx(bpt_free_idx), .pt_ok(bpt_ok), .pt_take(bpt_take),
		.pt_warp(bpt_warp), .pt_base(bpt_base), .vl_go(bvl_go), .vl_mask(bvl_mask),
		.pt_done(bpt_done), .wc_end(bwc_end), .wc_warp(bwc_warp)
	);

	integer seed = 1, errors = 0, e0, i, j, k, t, n;
	reg [31:0] mem [0:NE*WPV-1];	/* reference PT */
	reg [NE*WPV-1:0] known;
	integer cnt [0:NB-1];
	integer owner [0:NB-1];
	reg [NB-1:0] rdone;
	integer wblk [0:3];

	task tick;
		begin
			@(posedge clk);
			#1;
		end
	endtask

	/* one exp lane group: warp w, group g, target tg, kind kd, side lanes sm */
	task exp_grp;
		input [1:0] w;
		input [1:0] g;
		input [31:0] tg;
		input [1:0] kd;
		input [NPHYS-1:0] sm;
		integer l, word;
		begin
			x_valid = 1'b1;
			x_warp = w;
			x_grp = g;
			x_uop = {ATG_UOP_W{1'b0}};
			x_uop[3:0] = 4'd10;
			x_uop[40 +: 32] = tg;
			x_info = {14'd0, kd, 16'd0};
			x_mask = {sm, {NPHYS{1'b1}}};
			for (l = 0; l < NPHYS; l = l + 1)
				x_b[32 * l +: 32] = $random(seed);
			word = tg < 4 ? tg : tg >= 32'h10 && tg < 32'h10 + VW ? tg - 32'h10 + 4 : -1;
			if (kd == 2'd0 && word >= 0)
				for (l = 0; l < NPHYS; l = l + 1)
					if (sm[l]) begin
						mem[(wblk[w] * 32 + g * NPHYS + l) * WPV + word] = x_b[32 * l +: 32];
						known[(wblk[w] * 32 + g * NPHYS + l) * WPV + word] = 1'b1;
					end
			tick;
			x_valid = 1'b0;
		end
	endtask

	task take;
		input [1:0] w;
		begin
			if (!pt_ok) begin
				errors = errors + 1;
				$display("FAIL atg_su_pt.alloc: no free block for a take");
			end
			wblk[w] = pt_base >> 5;
			cnt[wblk[w]] = 32;
			owner[wblk[w]] = w;
			rdone[wblk[w]] = 1'b0;
			pt_take = 1'b1;
			pt_warp = w;
			tick;
			pt_take = 1'b0;
		end
	endtask

	task go;
		input [31:0] m;
		input [1:0] w;
		integer l;
		begin
			vl_go = 1'b1;
			vl_mask = m;
			for (l = 0; l < 32; l = l + 1)
				if (!m[l])
					cnt[wblk[w]] = cnt[wblk[w]] - 1;
			tick;
			vl_go = 1'b0;
		end
	endtask

	task wend;
		input [1:0] w;
		begin
			wc_end = 1'b1;
			wc_warp = w;
			if (owner[wblk[w]] == w)
				rdone[wblk[w]] = 1'b1;
			tick;
			wc_end = 1'b0;
		end
	endtask

	task free1;
		input [7:0] e;
		begin
			pt_free = 1'b1;
			pt_free_idx = e;
			cnt[e >> 5] = cnt[e >> 5] - 1;
			tick;
			pt_free = 1'b0;
		end
	endtask

	/* the model's view: lowest free block, done bits */
	task check_alloc;
		input [8*8-1:0] what;
		integer b, fb;
		begin
			fb = -1;
			for (b = NB - 1; b >= 0; b = b - 1)
				if (cnt[b] == 0)
					fb = b;
			if (pt_ok !== (fb >= 0) || (fb >= 0 && pt_base !== fb * 32)) begin
				errors = errors + 1;
				$display("FAIL atg_su_pt.alloc (%0s): pt_ok %b base %0d, model block %0d", what,
					pt_ok, pt_base, fb);
			end
			if (pt_done[NB-1:0] !== rdone) begin
				errors = errors + 1;
				$display("FAIL atg_su_pt.alloc (%0s): pt_done %b, model %b", what, pt_done, rdone);
			end
		end
	endtask

	task read_all;
		integer e, wd, got;
		begin
			for (e = 0; e < NE; e = e + 1)
				for (wd = 0; wd < WPV; wd = wd + 1)
					if (known[e * WPV + wd]) begin
						pt_rd = 1'b1;
						pt_idx = e;
						pt_word = wd;
						tick;
						pt_rd = 1'b0;
						pt_idx = $random(seed);	/* the data must not follow pt_idx */
						tick;
						tick;
						got = pt_rdata;
						if (got !== mem[e * WPV + wd]) begin
							errors = errors + 1;
							$display("FAIL atg_su_pt.pt: entry %0d word %0d: %h want %h", e, wd,
								got, mem[e * WPV + wd]);
						end
					end
		end
	endtask

	initial begin
		known = 0;
		for (i = 0; i < NB; i = i + 1) begin
			cnt[i] = 0;
			owner[i] = -1;
		end
		rdone = 0;
		repeat (3) tick;
		rst_n = 1'b1;
		tick;

		/* pt: two vertex warps (slots 1, 2), every word of every group with
		 * random side masks; fragment and out-of-range exports between. */
		take(2'd1);
		take(2'd2);
		for (k = 0; k < 2; k = k + 1)
			for (j = 0; j < G; j = j + 1)
				for (i = 0; i < WPV + 4; i = i + 1) begin
					t = i < 4 ? i : i < WPV ? 32'h10 + i - 4 : i == WPV ? 4 :
						i == WPV + 1 ? 32'h10 + VW : i == WPV + 2 ? 32'h100 : 32'h7F;
					exp_grp(k + 1, j, t, 2'd0, $random(seed) | (i == 0 ? 8'hFF : 8'h00));
					if (i < 4)
						exp_grp(k + 1, j, t, 2'd1, 8'hFF);	/* fragment: ignored */
				end
		tick;
		read_all;
		if (errors == 0)
			$display("PASS atg_su_pt.pt");
		e0 = errors;

		/* alloc: return the two blocks, then random rounds of grants. */
		go(32'hFFFFFFFF, 2'd2);
		check_alloc("go");
		wend(2'd1);
		wend(2'd2);
		check_alloc("end");
		for (i = 0; i < 64; i = i + 1)
			free1(wblk[1] * 32 + i % 32 + (i >= 32 ? (wblk[2] - wblk[1]) * 32 : 0));
		check_alloc("free");
		for (n = 0; n < 200; n = n + 1) begin
			/* a take when possible, the warp in slot n % 4 */
			if (pt_ok) begin
				k = n % 4;
				take(k);
				check_alloc("take");
				case ($random(seed) & 3)
				0: go(32'd0, k);
				1: go(32'hFFFFFFFF, k);
				default: go($random(seed), k);
				endcase
				check_alloc("go");
				wend(k);
				check_alloc("end");
			end
			/* free some entries still counted */
			for (j = 0; j < 8; j = j + 1) begin
				t = $unsigned($random(seed)) % NB;
				if (cnt[t] > 0 && rdone[t])
					free1(t * 32);
			end
			check_alloc("frees");
		end
		/* a stale end: warp 0 takes, ends after warp 1 took the same block */
		for (t = 0; t < NB; t = t + 1)
			while (cnt[t] > 0)
				free1(t * 32);
		check_alloc("drain");
		take(2'd0);
		go(32'd0, 2'd0);
		take(2'd1);	/* the same block (its count is 0 again) */
		check_alloc("retake");
		wend(2'd0);	/* not the owner any more */
		check_alloc("stale");
		wend(2'd1);
		check_alloc("owner");
		if (errors == e0)
			$display("PASS atg_su_pt.alloc");

		/* hdr: LAYER(68)/VIEWPORT(69)/PRIMITIVE_ID(70) write, reuse clear, and same-cycle take+write */
		e0 = errors;
		for (t = 0; t < NB; t = t + 1)
			while (cnt[t] > 0)
				free1(t * 32);
		take(2'd0);
		/* Write LAYER (tg=5 -> word 68), VIEWPORT (tg=6 -> word 69), PRIMITIVE_ID (tg=7 -> word 70) */
		exp_grp(2'd0, 2'd0, 32'd5, 2'd0, 8'hFF);
		exp_grp(2'd0, 2'd0, 32'd6, 2'd0, 8'hAA);
		exp_grp(2'd0, 2'd0, 32'd7, 2'd0, 8'h55);
		tick;
		/* Free block 0 and retake it: all hdr words in block 0 must read back 0 */
		go(32'd0, 2'd0);
		take(2'd1);
		for (i = 0; i < NPHYS; i = i + 1) begin
			for (j = 68; j <= 70; j = j + 1) begin
				pt_rd = 1'b1; pt_idx = i[7:0]; pt_word = j[6:0];
				tick;
				pt_rd = 1'b0;
				tick;
				tick;
				if (pt_rdata !== 32'd0) begin
					errors = errors + 1;
					$display("FAIL atg_su_pt.hdr: reused entry %0d word %0d = %h want 0", i, j, pt_rdata);
				end
			end
		end
		/* Same-cycle pt_take + hdr write collision on block 0: pt_take clear takes priority */
		go(32'd0, 2'd1);
		x_valid = 1'b1; x_warp = 2'd1; x_grp = 2'd0;
		x_uop = {ATG_UOP_W{1'b0}}; x_uop[3:0] = 4'd10; x_uop[40 +: 32] = 32'd5;
		x_info = 32'd0; x_mask = {8'hFF, 8'hFF};
		for (i = 0; i < NPHYS; i = i + 1)
			x_b[32 * i +: 32] = 32'hCAFE_0000 + i;
		tick;
		x_valid = 1'b0;
		pt_take = 1'b1; pt_warp = 2'd2;
		tick;
		pt_take = 1'b0;
		for (i = 0; i < NPHYS; i = i + 1) begin
			pt_rd = 1'b1; pt_idx = i[7:0]; pt_word = 7'd68;
			tick;
			pt_rd = 1'b0;
			tick;
			tick;
			if (pt_rdata !== 32'd0) begin
				errors = errors + 1;
				$display("FAIL atg_su_pt.hdr: same-cycle take+write entry %0d = %h want 0", i, pt_rdata);
			end
		end
		if (errors == e0)
			$display("PASS atg_su_pt.hdr");

		/* Board shape (NPHYS=4, PT_ENTRIES=64, VARY_WORDS=64): pos/vary, hdr readback + reuse clear, scrub */
		bpt_take = 1'b1; bpt_warp = 2'd0; tick; bpt_take = 1'b0;
		bpt_take = 1'b1; bpt_warp = 2'd1; tick; bpt_take = 1'b0;
		for (k = 0; k < 2; k = k + 1) begin
			for (j = 0; j < 8; j = j + 1) begin
				/* Write pos 0, vary 0 (0x10), vary 63 (0x4F), hdr 5/6/7 (words 68/69/70) */
				for (i = 0; i < 6; i = i + 1) begin
					bx_valid = 1'b1; bx_warp = k[1:0]; bx_grp = j[2:0];
					bx_uop = {ATG_UOP_W{1'b0}};
					bx_uop[3:0] = 4'd10;
					bx_uop[40 +: 32] = (i == 0) ? 32'd0 : (i == 1) ? 32'h10 : (i == 2) ? 32'h4F :
						(i == 3) ? 32'd5 : (i == 4) ? 32'd6 : 32'd7;
					bx_info = 32'd0;
					bx_mask = 8'hFF;
					bx_b[31:0]   = 32'hA000_0000 | (k << 16) | (j << 8) | (i << 4) | 0;
					bx_b[63:32]  = 32'hA000_0000 | (k << 16) | (j << 8) | (i << 4) | 1;
					bx_b[95:64]  = 32'hA000_0000 | (k << 16) | (j << 8) | (i << 4) | 2;
					bx_b[127:96] = 32'hA000_0000 | (k << 16) | (j << 8) | (i << 4) | 3;
					tick;
					bx_valid = 1'b0;
				end
			end
		end
		tick;
		for (k = 0; k < 2; k = k + 1) begin
			for (j = 0; j < 8; j = j + 1) begin
				for (i = 0; i < 6; i = i + 1) begin
					bpt_rd = 1'b1;
					bpt_idx = (k * 32 + j * 4 + (j & 3));
					bpt_word = (i == 0) ? 7'd0 : (i == 1) ? 7'd4 : (i == 2) ? 7'd67 :
						(i == 3) ? 7'd68 : (i == 4) ? 7'd69 : 7'd70;
					tick;
					bpt_rd = 1'b0;
					tick; tick;
					if (bpt_rdata !== (32'hA000_0000 | (k << 16) | (j << 8) | (i << 4) | (j & 3))) begin
						$display("FAIL atg_su_pt.board: k=%0d j=%0d w=%0d got=%h", k, j, bpt_word, bpt_rdata);
						b_err = b_err + 1;
					end
				end
			end
		end
		/* Scrub: must last exactly DEPTH = 16 * 68 = 1088 cycles and zero pos/vary/hdr */
		bscrub = 1'b1; tick; bscrub = 1'b0;
		sc_cyc = 0;
		while (bscrub_busy && sc_cyc < 2000) begin
			sc_cyc = sc_cyc + 1;
			tick;
		end
		if (sc_cyc !== 1088) begin
			$display("FAIL atg_su_pt.board: scrub cycles=%0d want 1088", sc_cyc);
			b_err = b_err + 1;
		end
		for (i = 0; i < 6; i = i + 1) begin
			bpt_rd = 1'b1; bpt_idx = 8'd35;
			bpt_word = (i == 0) ? 7'd0 : (i == 1) ? 7'd4 : (i == 2) ? 7'd67 :
				(i == 3) ? 7'd68 : (i == 4) ? 7'd69 : 7'd70;
			tick; bpt_rd = 1'b0; tick; tick;
			if (bpt_rdata !== 32'd0) begin
				$display("FAIL atg_su_pt.board: post-scrub word=%0d got=%h", bpt_word, bpt_rdata);
				b_err = b_err + 1;
			end
		end
		if (b_err == 0)
			$display("PASS atg_su_pt.board");

		if (errors + b_err == 0)
			$display("PASS atg_su_pt");
		else
			$display("FAIL atg_su_pt: %0d errors", errors + b_err);
		$finish;
	end
endmodule

`default_nettype wire
