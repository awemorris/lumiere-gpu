/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_foot_tb: atg_tu_foot's ONE_TAP (one texel a lane) against the
 * four-slot unit, cycle by cycle, both in the XCKU5P's TU (LAT 5, no
 * bilinear, 3D, cube, BC, ETC2 or multisampling).  Random footprints of
 * one texel (no gather, no linear filter, texels of 1, 2 and 4 bytes):
 * every op, coordinate, offset, level size, address mode, tiling, row
 * multiple and base, with en random.  In every cycle slot 0's address
 * and border bit, fuv and fw must be equal and slots 1-3 of ONE_TAP
 * copies of its slot 0 (the cache looks up slot 0 alone for such a
 * footprint).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_foot_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg en = 1'b0;
	reg [1:0] op = 0;
	reg gather = 1'b0, cube = 1'b0, is3d = 1'b0, tiled = 1'b0, lin = 1'b0, ms = 1'b0,
		ms2 = 1'b0, blk = 1'b0, row = 1'b0, col = 1'b0, p0 = 1'b0;
	reg [1:0] smp = 0, ra = 0, gwi = 0;
	reg [2:0] psl = 0, mu = 0, mv = 0, mw = 0, face = 0;
	reg [31:0] x = 0, y = 0, z = 0, stride = 0, lbase = 0, plane = 0;
	reg [11:0] off = 0;
	reg [30:0] cu = 0, cv = 0, cw = 0;
	reg [15:0] wl = 1, hl = 1, dl = 1;
	wire [127:0] r_addr, n_addr;
	wire [3:0] r_bord, n_bord;
	wire [15:0] r_fuv, n_fuv;
	wire [7:0] r_fw, n_fw;

	atg_tu_foot #(.LAT(5), .ENABLE_BILINEAR(0), .ENABLE_3D_CUBE(0), .ENABLE_BC(0),
		.ENABLE_ETC2(0), .ENABLE_MSAA(0), .ONE_TAP(0)) ref_u (
		.clk(clk), .rst_n(rst_n), .row64(1'b0), .tbuf(1'b0), .is1d(1'b0), .texf_ext_oob(1'b0), .bw(4'd4), .bh(4'd4), .en(en), .op(op), .gather(gather), .cube(cube),
		.is3d(is3d), .tiled(tiled), .lin(lin), .ms(ms), .ms2(ms2), .smp(smp), .psl(psl),
		.ra(ra), .blk(blk), .row(row), .col(col), .gwi(gwi), .p0(p0), .x(x), .y(y), .z(z),
		.off(off), .cu(cu), .cv(cv), .cw(cw), .wl(wl), .hl(hl), .dl(dl), .mu(mu), .mv(mv),
		.mw(mw), .face(face), .stride(stride), .lbase(lbase), .plane(plane),
		.addr(r_addr), .bord(r_bord), .fuv(r_fuv), .fw(r_fw));
	atg_tu_foot #(.LAT(5), .ENABLE_BILINEAR(0), .ENABLE_3D_CUBE(0), .ENABLE_BC(0),
		.ENABLE_ETC2(0), .ENABLE_MSAA(0), .ONE_TAP(1)) dut (
		.clk(clk), .rst_n(rst_n), .row64(1'b0), .tbuf(1'b0), .is1d(1'b0), .texf_ext_oob(1'b0), .bw(4'd4), .bh(4'd4), .en(en), .op(op), .gather(gather), .cube(cube),
		.is3d(is3d), .tiled(tiled), .lin(lin), .ms(ms), .ms2(ms2), .smp(smp), .psl(psl),
		.ra(ra), .blk(blk), .row(row), .col(col), .gwi(gwi), .p0(p0), .x(x), .y(y), .z(z),
		.off(off), .cu(cu), .cv(cv), .cw(cw), .wl(wl), .hl(hl), .dl(dl), .mu(mu), .mv(mv),
		.mw(mw), .face(face), .stride(stride), .lbase(lbase), .plane(plane),
		.addr(n_addr), .bord(n_bord), .fuv(n_fuv), .fw(n_fw));

	integer seed, errs, cyc, k, nbord, ndiff;
	reg [31:0] r0;

	/* A level size: mostly small (the wrap modes' edges), sometimes large. */
	function [15:0] lsize;
		input [31:0] r;
		lsize = r[3:0] == 4'd0 ? {1'b0, r[18:4]} | 16'd1 : {12'd0, r[7:4]} | 16'd1;
	endfunction

	initial begin
		seed = 1;
		if ($value$plusargs("seed=%d", seed))
			seed = seed + 0;
		errs = 0;
		nbord = 0;
		ndiff = 0;
		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		for (cyc = 0; cyc < 40000; cyc = cyc + 1) begin
			@(posedge clk);
			r0 = $random(seed);
			en <= r0[3:0] != 4'd0;
			op <= r0[5:4];
			tiled <= r0[6];
			ms <= r0[7];
			ms2 <= r0[8];
			smp <= r0[10:9];
			psl <= r0[12:11] == 2'd3 ? 3'd2 : {1'b0, r0[12:11]};
			ra <= r0[14:13];
			row <= r0[15];
			col <= r0[16];
			gwi <= r0[18:17];
			p0 <= r0[19];
			mu <= r0[22:20] > 3'd4 ? 3'd0 : r0[22:20];
			mv <= r0[25:23] > 3'd4 ? 3'd1 : r0[25:23];
			mw <= r0[28:26] > 3'd4 ? 3'd2 : r0[28:26];
			face <= {1'b0, r0[30:29]};
			r0 = $random(seed);
			/* coordinates near the level (8 fraction bits) or anywhere */
			cu <= r0[0] ? {{13{r0[31]}}, r0[31:14]} : {$random(seed)};
			cv <= r0[1] ? {{13{r0[30]}}, r0[30:13]} : {$random(seed)};
			cw <= {$random(seed)};
			off <= r0[2] ? $random(seed) : 12'd0;
			x <= r0[3] ? {{24{r0[31]}}, r0[31:24]} : $random(seed);
			y <= r0[4] ? {{24{r0[30]}}, r0[30:23]} : $random(seed);
			z <= $random(seed);
			wl <= lsize($random(seed));
			hl <= lsize($random(seed));
			dl <= lsize($random(seed));
			stride <= $random(seed);
			lbase <= $random(seed);
			plane <= $random(seed);
		end
		repeat (10) @(posedge clk);
		$display("INFO atg_tu_foot: %0d border slots, %0d different slot-0 addresses", nbord,
			ndiff);
		if (errs == 0 && nbord > 100 && ndiff > 1000)
			$display("PASS atg_tu_foot");
		else
			$display("FAIL atg_tu_foot: %0d errors", errs);
		$finish;
	end

	reg [31:0] last_a0 = 0;
	always @(posedge clk) begin
		if (rst_n) begin
			if (n_addr[31:0] !== r_addr[31:0] || n_bord[0] !== r_bord[0] ||
			    n_fuv !== r_fuv || n_fw !== r_fw) begin
				if (errs < 10)
					$display("FAIL atg_tu_foot: slot 0 %h %b %h %h, four-slot unit %h %b %h %h",
						n_addr[31:0], n_bord[0], n_fuv, n_fw,
						r_addr[31:0], r_bord[0], r_fuv, r_fw);
				errs = errs + 1;
			end
			for (k = 1; k < 4; k = k + 1)
				if (n_addr[k*32 +: 32] !== n_addr[31:0] || n_bord[k] !== n_bord[0]) begin
					if (errs < 10)
						$display("FAIL atg_tu_foot: slot %0d: %h %b, slot 0 %h %b",
							k, n_addr[k*32 +: 32], n_bord[k], n_addr[31:0], n_bord[0]);
					errs = errs + 1;
				end
			if (r_bord[0])
				nbord = nbord + 1;
			if (r_addr[31:0] != last_a0)
				ndiff = ndiff + 1;
			last_a0 <= r_addr[31:0];
		end
	end
endmodule

`default_nettype wire
