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
	reg tc_valid_ot = 1'b0;
	reg [511:0] tc_texels_ot = 0;
	reg [127:0] tc_wts_ot = 0;
	reg [15:0] tc_tag_ot = 0;
	reg [3:0] tc_mask_ot = 0;
	reg [49:0] tc_ctl_ot = 0;
	reg [127:0] tc_value_ot = 0;
	reg tc_last_ot = 1'b0;
	wire r_ot_tc_ready, r_ot_idle, r_ot_tr_valid, r_ot_tr_last;
	wire n_ot_tc_ready, n_ot_idle, n_ot_tr_valid, n_ot_tr_last;
	wire [15:0] r_ot_tr_tag, n_ot_tr_tag;
	wire [511:0] r_ot_tr_data, n_ot_tr_data;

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
	atg_tu_filter #(.ENABLE_BILINEAR(0)) ref_ot (.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .tc_red_mode(2'd0),
		.tc_valid(tc_valid_ot), .tc_ready(r_ot_tc_ready), .tc_texels(tc_texels_ot), .tc_wts(tc_wts_ot),
		.tc_tag(tc_tag_ot), .tc_mask(tc_mask_ot), .tc_ctl(tc_ctl_ot), .tc_value(tc_value_ot),
		.tc_last(tc_last_ot), .idle(r_ot_idle), .tr_valid(r_ot_tr_valid), .tr_ready(tr_ready),
		.tr_tag(r_ot_tr_tag), .tr_data(r_ot_tr_data), .tr_last(r_ot_tr_last));
	atg_tu_filter #(.ENABLE_BILINEAR(0), .NEAREST_ONLY(1), .ONE_TAP(1)) dut_ot (.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .tc_red_mode(2'd0),
		.tc_valid(tc_valid_ot), .tc_ready(n_ot_tc_ready), .tc_texels(tc_texels_ot), .tc_wts(tc_wts_ot),
		.tc_tag(tc_tag_ot), .tc_mask(tc_mask_ot), .tc_ctl(tc_ctl_ot), .tc_value(tc_value_ot),
		.tc_last(tc_last_ot), .idle(n_ot_idle), .tr_valid(n_ot_tr_valid), .tr_ready(tr_ready),
		.tr_tag(n_ot_tr_tag), .tr_data(n_ot_tr_data), .tr_last(n_ot_tr_last));

	integer fd, code, seed, errs, nq, nr, nm, nmc, nq_ot, nr_ot, nm_ot, nmc_ot, j, stall;
	integer fd_ot, code_ot, seed_ot, j_ot;
	reg [8*10-1:0] kind, gname, kind_ot, gname_ot;
	reg [511:0] tex, x_data, tex_ot, x_data_ot;
	reg [127:0] wts, wts_s, wts_ot, wts_s_ot;
	reg [3:0] mask, mask_ot;
	reg [49:0] ctl, ctl_s, ctl_ot, ctl_s_ot;
	reg [127:0] val, val_ot;
	reg [15:0] tag, tag_ot;
	reg last, last_ot;
	/* The returns expected in order: the model's words when the vector
	 * is one pass of nearest or a gather already, else none. */
	reg [511:0] e_data [0:4095];
	reg e_chk [0:4095];
	reg [511:0] e_data_ot [0:4095];
	reg e_chk_ot [0:4095];
	reg done = 1'b0;
	reg done_ot = 1'b0;

	initial begin
		seed = 1;
		if ($value$plusargs("seed=%d", seed))
			seed = seed + 0;
		errs = 0;
		nq = 0;
		nm = 0;
		nmc = 0;
		nq_ot = 0;
		nm_ot = 0;
		nmc_ot = 0;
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

		while (!done_ot)
			@(posedge clk);

		$display("INFO atg_tu_filter_nearest: %0d quads (%0d model), one_tap %0d quads (%0d model)",
			nq, nmc, nq_ot, nmc_ot);
		if (errs == 0 && nq > 600 && nr == nq && nmc == nm && nm > 300 &&
		    nq_ot > 500 && nr_ot == nq_ot && nmc_ot == nm_ot && nm_ot > 250)
			$display("PASS atg_tu_filter_nearest");
		else
			$display("FAIL atg_tu_filter_nearest: %0d errors, %0d/%0d quads, one_tap %0d/%0d quads",
				errs, nq, nr, nq_ot, nr_ot);
		$finish;
	end

	/* Concurrent pass: ONE_TAP=1 + NEAREST_ONLY=1 on all non-gather vectors. */
	initial begin
		seed_ot = 17;
		if ($value$plusargs("seed=%d", seed_ot))
			seed_ot = seed_ot + 17;
		fd_ot = $fopen("sim/vec/tu_filter.txt", "r");
		if (fd_ot == 0) begin
			$display("FAIL atg_tu_filter_nearest: no sim/vec/tu_filter.txt");
			$finish;
		end
		wait (rst_n === 1'b1);
		@(posedge clk);
		while (!$feof(fd_ot)) begin
			code_ot = $fscanf(fd_ot, "%s", kind_ot);
			if (code_ot != 1) begin
				/* end of file */
			end else if (kind_ot == "H") begin
				code_ot = $fscanf(fd_ot, "%h %h %h %h %h\n", tex_ot, wts_ot, mask_ot, ctl_ot, val_ot);
			end else if (kind_ot == "F") begin
				code_ot = $fscanf(fd_ot, "%h %h %h %h %h %h %h %h\n", tex_ot, wts_ot, mask_ot, ctl_ot, val_ot,
					tag_ot, last_ot, x_data_ot);
				if (!ctl_ot[13]) begin
					for (j_ot = 0; j_ot < 4; j_ot = j_ot + 1)
						wts_s_ot[j_ot*32 +: 32] = {16'd0, wts_ot[j_ot*32 +: 16]};
					ctl_s_ot = ctl_ot;
					ctl_s_ot[5:4] = 2'b00;
					ctl_s_ot[18:17] = 2'b00;
					ctl_s_ot[22:20] = 3'b000;
					ctl_s_ot[49:48] = 2'b00;
					e_data_ot[nq_ot] = x_data_ot;
					e_chk_ot[nq_ot] = (wts_s_ot == wts_ot) && (ctl_s_ot == ctl_ot) && !ctl_ot[0];
					if (e_chk_ot[nq_ot])
						nm_ot = nm_ot + 1;
					nq_ot = nq_ot + 1;
					while (($random(seed_ot) & 3) == 0)
						@(posedge clk);
					tc_valid_ot <= 1'b1;
					tc_texels_ot <= tex_ot;
					tc_wts_ot <= wts_s_ot;
					tc_mask_ot <= mask_ot;
					tc_ctl_ot <= {ctl_s_ot[49:35], vk_to_ghci(ctl_s_ot[34:27]), ctl_s_ot[26:0]};
					tc_value_ot <= val_ot;
					tc_tag_ot <= tag_ot;
					tc_last_ot <= last_ot;
					@(posedge clk);
					while (!r_ot_tc_ready)
						@(posedge clk);
					tc_valid_ot <= 1'b0;
					tc_texels_ot <= {16{$random(seed_ot)}};
					tc_wts_ot <= {4{$random(seed_ot)}};
					tc_value_ot <= {4{$random(seed_ot)}};
				end
			end else if (kind_ot == "P") begin
				code_ot = $fscanf(fd_ot, "%s\n", gname_ot);
			end
		end
		$fclose(fd_ot);
		j_ot = 0;
		while (nr_ot < nq_ot && j_ot < 2000) begin
			@(posedge clk);
			j_ot = j_ot + 1;
		end
		repeat (50)
			@(posedge clk);
		done_ot = 1'b1;
	end

	/* Every cycle: the units' handshakes and outputs are equal. */
	initial begin
		nr = 0;
		nr_ot = 0;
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
		if (rst_n && (n_ot_tc_ready !== r_ot_tc_ready || n_ot_idle !== r_ot_idle ||
		    n_ot_tr_valid !== r_ot_tr_valid)) begin
			if (errs < 10)
				$display("FAIL atg_tu_filter_nearest(one_tap): tc_ready %b/%b idle %b/%b tr_valid %b/%b",
					n_ot_tc_ready, r_ot_tc_ready, n_ot_idle, r_ot_idle, n_ot_tr_valid, r_ot_tr_valid);
			errs = errs + 1;
		end
		if (r_ot_tr_valid && (n_ot_tr_data !== r_ot_tr_data || n_ot_tr_tag !== r_ot_tr_tag ||
		    n_ot_tr_last !== r_ot_tr_last)) begin
			if (errs < 10)
				$display("FAIL atg_tu_filter_nearest(one_tap): quad %0d: %h %h %b, full unit %h %h %b",
					nr_ot, n_ot_tr_data, n_ot_tr_tag, n_ot_tr_last, r_ot_tr_data, r_ot_tr_tag, r_ot_tr_last);
			errs = errs + 1;
		end
		if (r_ot_tr_valid && tr_ready) begin
			if (nr_ot >= nq_ot || done_ot) begin
				$display("FAIL atg_tu_filter_nearest(one_tap): a return with none expected");
				errs = errs + 1;
			end else if (e_chk_ot[nr_ot]) begin
				if (n_ot_tr_data !== e_data_ot[nr_ot]) begin
					if (errs < 10)
						$display("FAIL atg_tu_filter_nearest(one_tap): quad %0d: %h, model %h",
							nr_ot, n_ot_tr_data, e_data_ot[nr_ot]);
					errs = errs + 1;
				end
				nmc_ot = nmc_ot + 1;
			end
			nr_ot = nr_ot + 1;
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
