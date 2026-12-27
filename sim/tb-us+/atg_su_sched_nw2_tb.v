/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_sched_nw2_tb: the choice of the warp to fetch with two resident
 * warps (NPHYS 4, NWARPS 2, GTO 1: with two warps the choice is round-robin).
 * One 64-lane workgroup runs on both slots.  turn: both warps always ready
 * take turns, 8 cycles apart at least.  alone: with one warp waiting, the
 * other goes on.  random: random f_ready, warp_ready and feedback (issued,
 * replay, control) against a model: a stalled fetch does not change, one
 * candidate is taken, two candidates give the warp that did not fetch last,
 * and f_pc and f_addr are the model's.  end: the slots become free.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_sched_nw2_tb;
	localparam [31:0] BASE = 32'h0001_F000;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg st_we = 1'b0;
	reg [8:0] st_idx = 0;
	reg [31:0] st_wdata = 0;
	reg cs_kick = 1'b0;
	wire f_valid;
	reg f_ready = 1'b1;
	wire [1:0] f_warp;
	wire [15:0] f_pc;
	wire [31:0] f_addr;
	reg fb_valid = 0;
	reg [1:0] fb_warp = 0, fb_kind = 0;
	reg [1:0] wake = 0, warp_ready = 2'b11;
	reg wc_valid = 0;
	reg [1:0] wc_warp = 0, wc_op = 0;
	reg [15:0] wc_pc = 0;
	reg xr_valid = 0;
	reg [1:0] xr_warp = 0;
	wire busy;
	integer errors = 0, ec, cyc = 0;

	always #5 clk = !clk;
	always @(posedge clk)
		cyc <= cyc + 1;

	atg_su_sched #(.NPHYS(4), .NWARPS(2), .WARP_W(2), .NSU(1), .SU_INDEX(0),
		.FRAG_RESERVE(1), .GTO(1)) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .abort_drain_busy(1'b0),
		.lds_zero_scrub(), .lds_scrub_busy(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.vs_base_hi(), .fs_base_hi(), .cs_base_hi(),
		.cs_kick(cs_kick), .cs_mesh(1'b0), .cs_is_mesh_act(),
		.vl_req(1'b0), .vl_gnt(), .vl_slot(), .vl_avail(), .vl_go(1'b0), .vl_mask(32'd0),
		.fl_req(1'b0), .fl_gnt(), .fl_slot(), .fl_avail(), .fl_go(1'b0), .fl_mask(32'd0),
		.fl_info(96'd0),
		.f_valid(f_valid), .f_ready(f_ready), .f_warp(f_warp), .f_pc(f_pc),
		.f_addr(f_addr), .f_addr_cy(),
		.fb_valid(fb_valid), .fb_warp(fb_warp), .fb_kind(fb_kind),
		.wake(wake), .warp_ready(warp_ready),
		.wc_valid(wc_valid), .wc_warp(wc_warp), .wc_op(wc_op), .wc_pc(wc_pc),
		.q_warp(2'd0), .q_warp_rep(8'd0), .q_info(), .q_ext(),
		.init_valid(), .init_warp(), .init_mask(),
		.fl_init_valid(), .fl_init_warp(), .fl_init_mask(),
		.pt_ok(1'b1), .xr_valid(xr_valid), .xr_warp(xr_warp), .busy(busy)
	);

	task fail;
		input [8*32-1:0] what;
		begin
			if (errors < 20)
				$display("FAIL atg_su_sched_nw2.%0s (cycle %0d)", what, cyc);
			errors = errors + 1;
		end
	endtask

	task state;
		input [8:0] idx;
		input [31:0] v;
		begin
			@(negedge clk);
			st_we = 1'b1;
			st_idx = idx;
			st_wdata = v;
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	/* The model of the choice, sampled at the clock edge. */
	reg check = 1'b0;
	reg held = 1'b0;
	reg [1:0] held_w = 0;
	reg last = 1'b1;
	reg want;
	reg [15:0] pc [0:1];
	integer last_fetch [0:1];
	integer n_fetch [0:1];
	integer n_both [0:1];		/* two candidates, by the warp taken */
	integer n_one [0:1];		/* one candidate, by the warp taken */
	integer n_held = 0;		/* stalled with the other a candidate */
	integer n_same = 0;		/* the same warp twice */

	/* The front end: per warp, phase 0 idle, 1 feedback due, 2 replaying
	 * (wake due), 3 waiting for control (wc due). */
	integer phase [0:1];
	integer due [0:1];
	integer mode = 0;		/* 0: issued; 1: warp 1 waits; 2: random; 3: both wait */
	reg [1:0] kind;
	integer w, r, seed;

	always @(posedge clk) if (rst_n && check) begin
		if (held) begin
			if (!f_valid || f_warp !== held_w)
				fail("stalled fetch changed");
			if (dut.cand[~held_w[0]])
				n_held = n_held + 1;
		end else begin
			if (f_valid !== (|dut.cand))
				fail("valid");
			if (f_valid) begin
				want = (&dut.cand) ? !last : dut.cand[1];
				if (f_warp !== {1'b0, want})
					fail("choice");
				if (&dut.cand)
					n_both[want] = n_both[want] + 1;
				else
					n_one[want] = n_one[want] + 1;
			end
		end
		if (f_valid && (^f_warp !== 1'bx) && !f_warp[1]) begin
			if (f_pc !== pc[f_warp[0]])
				fail("pc");
			if (f_addr !== BASE + 8 * pc[f_warp[0]])
				fail("address");
		end
		held = f_valid && !f_ready;
		held_w = f_warp;
		if (f_valid && f_ready) begin
			w = f_warp[0];
			if (cyc - last_fetch[w] < 8)
				fail("spacing");
			if (phase[w] != 0)
				fail("fetch while waiting");
			if (last == w)
				n_same = n_same + 1;
			last = w;
			last_fetch[w] = cyc;
			n_fetch[w] = n_fetch[w] + 1;
			phase[w] = 1;
			due[w] = cyc + 3 + ((mode == 2) ? ($urandom(seed) & 7) : 0);
		end
	end

	always @(negedge clk) begin
		fb_valid = 1'b0;
		wc_valid = 1'b0;
		wake = 2'b00;
		if (mode == 2) begin
			f_ready = ($urandom(seed) & 3) != 0;
			warp_ready[0] = ($urandom(seed) & 7) != 0;
			warp_ready[1] = ($urandom(seed) & 7) != 0;
		end else if (mode != 4) begin
			f_ready = 1'b1;
			warp_ready = 2'b11;
		end
		for (r = 0; r < 2; r = r + 1) if (phase[r] != 0 && due[r] <= cyc) begin
			if (phase[r] == 1 && !fb_valid) begin
				kind = 2'd0;
				if (mode == 1 && r == 1 || mode == 3)
					kind = 2'd1;
				else if (mode == 2)
					case ($urandom(seed) & 7)
					0: kind = 2'd1;
					1, 2: kind = 2'd2;
					default: kind = 2'd0;
					endcase
				fb_valid = 1'b1;
				fb_warp = r;
				fb_kind = kind;
				phase[r] = (kind == 2'd0) ? 0 : (kind == 2'd2) ? 2 : 3;
				due[r] = cyc + 2 + ($urandom(seed) & 31);
				if (kind == 2'd0)
					pc[r] = pc[r] + 1;
			end else if (phase[r] == 2) begin
				wake[r] = 1'b1;
				phase[r] = 0;
			end else if (phase[r] == 3 && mode == 2 && !wc_valid) begin
				wc_valid = 1'b1;
				wc_warp = r;
				wc_op = 2'd0;
				wc_pc = $urandom(seed);
				pc[r] = wc_pc;
				phase[r] = 0;
			end
		end
	end

	integer k, n0, n1;
	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		for (k = 0; k < 2; k = k + 1) begin
			pc[k] = 0;
			last_fetch[k] = -100;
			n_fetch[k] = 0;
			n_both[k] = 0;
			n_one[k] = 0;
			phase[k] = 0;
			due[k] = 0;
		end
		repeat (2) @(negedge clk);
		rst_n = 1'b1;
		check = 1'b1;
		state(9'h194, BASE);
		state(9'h198, 32'd0);
		state(9'h199, 32'h010140);	/* 64 lanes: two warps */
		state(9'h1E9, 1);
		state(9'h1EA, 1);
		state(9'h1EB, 1);
		@(negedge clk);
		cs_kick = 1'b1;
		@(negedge clk);
		cs_kick = 1'b0;
		/* turn */
		ec = errors;
		repeat (40) @(negedge clk);
		n0 = n_fetch[0];
		n1 = n_fetch[1];
		k = n_same;
		repeat (200) @(negedge clk);
		if (n_fetch[0] - n0 < 15 || n_fetch[1] - n1 < 15 || n_same != k)
			fail("turn");
		if (errors == ec)
			$display("PASS atg_su_sched_nw2.turn");
		/* alone */
		ec = errors;
		mode = 1;
		repeat (30) @(negedge clk);
		n0 = n_fetch[0];
		n1 = n_fetch[1];
		repeat (100) @(negedge clk);
		if (n_fetch[0] - n0 < 7 || n_fetch[1] != n1)
			fail("alone");
		if (errors == ec)
			$display("PASS atg_su_sched_nw2.alone");
		/* random (the first control feedback resumes warp 1) */
		ec = errors;
		mode = 2;
		repeat (200000) @(negedge clk);
		if (n_both[0] < 100 || n_both[1] < 100 || n_one[0] < 100 || n_one[1] < 100 ||
		    n_held < 100 || n_same < 100)
			fail("random coverage");
		$display("two candidates %0d/%0d, one %0d/%0d, stalled %0d, same warp again %0d",
			n_both[0], n_both[1], n_one[0], n_one[1], n_held, n_same);
		if (errors == ec)
			$display("PASS atg_su_sched_nw2.random");
		/* end: park both, end them, and free the slots. */
		ec = errors;
		mode = 3;
		for (k = 0; k < 2000 && !(phase[0] == 3 && phase[1] == 3); k = k + 1)
			@(negedge clk);
		mode = 4;
		repeat (2) @(posedge clk);
		for (k = 0; k < 2; k = k + 1) begin
			@(negedge clk);
			#1;
			wc_valid = 1'b1;
			wc_warp = k;
			wc_op = 2'd1;
		end
		repeat (3) @(negedge clk);
		if (!busy)
			fail("end before the exports");
		for (k = 0; k < 2; k = k + 1) begin
			@(negedge clk);
			xr_valid = 1'b1;
			xr_warp = k;
		end
		@(negedge clk);
		xr_valid = 1'b0;
		repeat (4) @(negedge clk);
		if (busy || f_valid)
			fail("end busy");
		if (errors == ec)
			$display("PASS atg_su_sched_nw2.end");
		if (errors == 0)
			$display("PASS atg_su_sched_nw2");
		$finish;
	end

	initial begin
		#50000000;
		$display("FAIL atg_su_sched_nw2 timeout");
		$finish;
	end
endmodule

`default_nettype wire
