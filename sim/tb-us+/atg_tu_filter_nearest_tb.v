/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_filter_nearest_tb: atg_tu_filter's NEAREST_ONLY (the 8-bit path
 * with nearest in one pass: atg_tu_fsum's and atg_tu_fpre's NEAREST)
 * against the full unit without bilinear, cycle by cycle.  The passes of
 * sim/vec/tu_filter.txt (tu-vectors) are taken as such a TU gives them:
 * one pass a quad (the H lines left out, tc_ctl[5:4] and the pass bits
 * 0), fw and fl 0 (no 3D or mip linear); both units get the same passes
 * with random gaps and the same random tr_ready, and tc_ready, idle and
 * every output must be equal in every cycle (the same latency).  The
 * quads the vectors give so already (no bilinear or a gather) are also
 * checked against the model's words.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_filter_nearest_tb;
	`include "atg_vk_to_ghci.vh"
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg tc_valid = 1'b0;
	reg [511:0] tc_texels = 0;
	reg [127:0] tc_wts = 0;
	reg [15:0] tc_tag = 0;
	reg [3:0] tc_mask = 0;
	reg [49:0] tc_ctl = 0;
	reg [127:0] tc_value = 0;
	reg tc_last = 1'b0;
	reg tr_ready = 1'b0;
	wire r_tc_ready, r_idle, r_tr_valid, r_tr_last;
	wire n_tc_ready, n_idle, n_tr_valid, n_tr_last;
	wire [15:0] r_tr_tag, n_tr_tag;
	wire [511:0] r_tr_data, n_tr_data;

	atg_tu_filter #(.ENABLE_BILINEAR(0)) ref_u (.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .tc_red_mode(2'd0),
		.tc_valid(tc_valid), .tc_ready(r_tc_ready), .tc_texels(tc_texels), .tc_wts(tc_wts),
		.tc_tag(tc_tag), .tc_mask(tc_mask), .tc_ctl(tc_ctl), .tc_value(tc_value),
		.tc_last(tc_last), .idle(r_idle), .tr_valid(r_tr_valid), .tr_ready(tr_ready),
		.tr_tag(r_tr_tag), .tr_data(r_tr_data), .tr_last(r_tr_last));
	atg_tu_filter #(.ENABLE_BILINEAR(0), .NEAREST_ONLY(1)) dut (.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .tc_red_mode(2'd0),
		.tc_valid(tc_valid), .tc_ready(n_tc_ready), .tc_texels(tc_texels), .tc_wts(tc_wts),
		.tc_tag(tc_tag), .tc_mask(tc_mask), .tc_ctl(tc_ctl), .tc_value(tc_value),
		.tc_last(tc_last), .idle(n_idle), .tr_valid(n_tr_valid), .tr_ready(tr_ready),
		.tr_tag(n_tr_tag), .tr_data(n_tr_data), .tr_last(n_tr_last));

	integer fd, code, seed, errs, nq, nr, nm, nmc, j, stall;
	reg [8*10-1:0] kind, gname;
	reg [511:0] tex, x_data;
	reg [127:0] wts, wts_s;
	reg [3:0] mask;
	reg [49:0] ctl, ctl_s;
	reg [127:0] val;
	reg [15:0] tag;
	reg last;
	/* The returns expected in order: the model's words when the vector
	 * is one pass of nearest or a gather already, else none. */
	reg [511:0] e_data [0:4095];
	reg e_chk [0:4095];
	reg done = 1'b0;

	initial begin
		seed = 1;
		if ($value$plusargs("seed=%d", seed))
			seed = seed + 0;
		errs = 0;
		nq = 0;
		nm = 0;
		nmc = 0;
		fd = $fopen("sim/vec/tu_filter.txt", "r");
		if (fd == 0) begin
			$display("FAIL atg_tu_filter_nearest: no sim/vec/tu_filter.txt");
			$finish;
		end
		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);
		while (!$feof(fd)) begin
			code = $fscanf(fd, "%s", kind);
			if (code != 1) begin
				/* end of file */
			end else if (kind == "H") begin
				/* A pass with more to follow: not in one pass. */
				code = $fscanf(fd, "%h %h %h %h %h\n", tex, wts, mask, ctl, val);
			end else if (kind == "F") begin
				code = $fscanf(fd, "%h %h %h %h %h %h %h %h\n", tex, wts, mask, ctl, val,
					tag, last, x_data);
				/* One pass: fw and fl 0, no more to follow, no accumulation,
				 * pass bits 0 (slice, level, row, column; split, quad). */
				for (j = 0; j < 4; j = j + 1)
					wts_s[j*32 +: 32] = {16'd0, wts[j*32 +: 16]};
				ctl_s = ctl;
				ctl_s[5:4] = 2'b00;
				ctl_s[18:17] = 2'b00;
				ctl_s[22:20] = 3'b000;
				ctl_s[49:48] = 2'b00;
				e_data[nq] = x_data;
				e_chk[nq] = (wts_s == wts) && (ctl_s == ctl) && (!ctl[0] || ctl[13]);
				if (e_chk[nq])
					nm = nm + 1;
				nq = nq + 1;
				while (($random(seed) & 3) == 0)
					@(posedge clk);
				tc_valid <= 1'b1;
				tc_texels <= tex;
				tc_wts <= wts_s;
				tc_mask <= mask;
				tc_ctl <= {ctl_s[49:35], vk_to_ghci(ctl_s[34:27]), ctl_s[26:0]};
				tc_value <= val;
				tc_tag <= tag;
				tc_last <= last;
				@(posedge clk);
				while (!r_tc_ready)
					@(posedge clk);
				tc_valid <= 1'b0;
				tc_texels <= {16{$random(seed)}};
				tc_wts <= {4{$random(seed)}};
				tc_value <= {4{$random(seed)}};
			end else if (kind == "P") begin
				code = $fscanf(fd, "%s\n", gname);
			end
		end
		$fclose(fd);
		j = 0;
		while (nr < nq && j < 2000) begin
			@(posedge clk);
			j = j + 1;
		end
		repeat (50)
			@(posedge clk);
		done = 1'b1;
		$display("INFO atg_tu_filter_nearest: %0d quads, %0d of them checked against the model",
			nq, nmc);
		if (errs == 0 && nq > 600 && nr == nq && nmc == nm && nm > 300)
			$display("PASS atg_tu_filter_nearest");
		else
			$display("FAIL atg_tu_filter_nearest: %0d errors, %0d quads, %0d returned",
				errs, nq, nr);
		$finish;
	end

	/* Every cycle: the two units' handshakes and outputs are equal. */
	initial begin
		nr = 0;
		stall = 0;
	end
	always @(posedge clk) begin
		if (rst_n && (n_tc_ready !== r_tc_ready || n_idle !== r_idle ||
		    n_tr_valid !== r_tr_valid)) begin
			if (errs < 10)
				$display("FAIL atg_tu_filter_nearest: tc_ready %b/%b idle %b/%b tr_valid %b/%b",
					n_tc_ready, r_tc_ready, n_idle, r_idle, n_tr_valid, r_tr_valid);
			errs = errs + 1;
		end
		if (r_tr_valid && (n_tr_data !== r_tr_data || n_tr_tag !== r_tr_tag ||
		    n_tr_last !== r_tr_last)) begin
			if (errs < 10)
				$display("FAIL atg_tu_filter_nearest: quad %0d: %h %h %b, full unit %h %h %b",
					nr, n_tr_data, n_tr_tag, n_tr_last, r_tr_data, r_tr_tag, r_tr_last);
			errs = errs + 1;
		end
		if (r_tr_valid && tr_ready) begin
			if (nr >= nq || done) begin
				$display("FAIL atg_tu_filter_nearest: a return with none expected");
				errs = errs + 1;
			end else if (e_chk[nr]) begin
				if (n_tr_data !== e_data[nr]) begin
					if (errs < 10)
						$display("FAIL atg_tu_filter_nearest: quad %0d: %h, model %h",
							nr, n_tr_data, e_data[nr]);
					errs = errs + 1;
				end
				nmc = nmc + 1;
			end
			nr = nr + 1;
		end
		if (stall > 0) begin
			stall = stall - 1;
			tr_ready <= 1'b0;
		end else if (($random(seed) & 63) == 0) begin
			stall = 40;
			tr_ready <= 1'b0;
		end else
			tr_ready <= ($random(seed) & 3) != 0;
	end

	initial begin
		#10000000;
		$display("FAIL atg_tu_filter_nearest: timeout");
		$finish;
	end
endmodule

`default_nettype wire
