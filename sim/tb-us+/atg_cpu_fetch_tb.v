/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_fetch_tb: verifies atg_cpu_fetch connected to a 32K-word atg_cpu_mem.
 * Checks sustained 1 inst/cycle throughput, exact redirect bubble counts
 * (jal=2, branch/jalr=3), back-to-back redirects, redirects with stall and at
 * empty/full queue, stop/resume via fetch_en, DMA IMEM writes, and >1M random
 * instructions against a golden PC/instruction sequence.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_fetch_tb;
	localparam integer IMEM_WORDS = 32768;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg fetch_en = 1'b1;
	reg redir_valid = 1'b0;
	reg [31:0] redir_pc = 32'd0;
	reg d_ready = 1'b0;

	wire i_en;
	wire [31:0] i_addr;
	wire [31:0] i_rdata;
	wire d_valid;
	wire [31:0] d_inst;
	wire [31:0] d_pc;

	reg x_en = 1'b0;
	reg x_we = 1'b0;
	reg x_imem = 1'b0;
	reg [31:0] x_addr = 32'd0;
	reg [31:0] x_wdata = 32'd0;
	wire [31:0] x_rdata;

	always #5 clk = !clk;

	atg_cpu_mem #(
		.IMEM_WORDS(IMEM_WORDS),
		.DMEM_WORDS(64)
	) dut_mem (
		.clk(clk), .rst_n(rst_n),
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.d_en(1'b0), .d_we(4'd0), .d_addr(32'd0), .d_wdata(32'd0), .d_rdata(),
		.x_en(x_en), .x_we(x_we), .x_imem(x_imem), .x_addr(x_addr), .x_wdata(x_wdata),
		.x_rdata(x_rdata)
	);

	atg_cpu_fetch dut (
		.clk(clk), .rst_n(rst_n),
		.fetch_en(fetch_en),
		.redir_valid(redir_valid), .redir_pc(redir_pc),
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.d_valid(d_valid), .d_ready(d_ready), .d_inst(d_inst), .d_pc(d_pc), .d_pc4(), .d_pc_out(), .d_q_vld(), .d_q_flags()
	);

	reg [31:0] ref_imem [0:IMEM_WORDS-1];

	integer seed = 1;
	integer errors = 0;
	integer i, cyc, e0;

	function [31:0] word_pattern;
		input integer idx;
		begin
			word_pattern = 32'hA500_0000 ^ (idx * 32'h0101_0003) ^ ((idx & 32'h7FFF) << 16);
		end
	endfunction

	task tick;
		begin
			@(posedge clk);
			#1;
		end
	endtask

	task check_invariants;
		integer occ;
		reg exp_ien;
		begin
			occ = dut.redir_v_r ? 0 : (dut.cnt + dut.f2_v + dut.r_v);
			if (occ > 4) begin
				$display("FAIL invariant: occupancy %0d > 4 (cnt=%0d f2=%0d r=%0d)",
					occ, dut.cnt, dut.f2_v, dut.r_v);
				errors = errors + 1;
			end
			exp_ien = fetch_en && (occ <= 3);
			if (i_en !== exp_ien) begin
				$display("FAIL invariant: i_en=%b want=%b (fetch_en=%b occ=%0d)",
					i_en, exp_ien, fetch_en, occ);
				errors = errors + 1;
			end
			if (i_addr[1:0] !== 2'b00) begin
				$display("FAIL invariant: i_addr unaligned %h", i_addr);
				errors = errors + 1;
			end
		end
	endtask

	task reset_dut;
		begin
			rst_n = 1'b0;
			fetch_en = 1'b0;
			redir_valid = 1'b0;
			redir_pc = 32'd0;
			d_ready = 1'b0;
			repeat (3) tick;
			rst_n = 1'b1;
			#1;
		end
	endtask

	/* Wait until d_valid == 1 while sampling cycles elapsed. */
	task expect_d;
		input [31:0] want_pc;
		input [8*32-1:0] label;
		begin
			if (!d_valid) begin
				$display("FAIL %0s: d_valid=0 want pc=%h", label, want_pc);
				errors = errors + 1;
			end else if (d_pc !== want_pc || d_inst !== ref_imem[want_pc[16:2]]) begin
				$display("FAIL %0s: got pc=%h inst=%h want pc=%h inst=%h",
					label, d_pc, d_inst, want_pc, ref_imem[want_pc[16:2]]);
				errors = errors + 1;
			end
		end
	endtask

	/* Random test counters */
	integer rand_delivered = 0;
	integer cnt_redir = 0;
	integer cnt_redir_b2b = 0;
	integer cnt_redir_stall = 0;
	integer cnt_redir_full = 0;
	integer cnt_redir_empty = 0;
	integer cnt_stop_resume = 0;
	integer cnt_full_cycles = 0;
	integer cnt_byp_cycles = 0;

	initial begin
		if ($value$plusargs("seed=%d", seed))
			;

		/* Seed all 32K words of IMEM through DMA port B. */
		rst_n = 1'b1;
		fetch_en = 1'b0;
		x_imem = 1'b1;
		x_we = 1'b1;
		x_en = 1'b1;
		for (i = 0; i < IMEM_WORDS; i = i + 1) begin
			ref_imem[i] = word_pattern(i);
			x_addr = {i[14:0], 2'b00};
			x_wdata = ref_imem[i];
			tick;
		end
		x_en = 1'b0;
		x_we = 1'b0;
		x_imem = 1'b0;

		/* 1. Reset start & sustained 1 inst/cycle throughput (10,000 instructions). */
		e0 = errors;
		reset_dut;
		fetch_en = 1'b1;
		d_ready = 1'b1;
		#1;
		/* Cycle 0 after release: F1 issues pc=0 -> d_valid must be 0. */
		if (d_valid !== 1'b0) begin
			$display("FAIL reset: d_valid=%b on cycle 0", d_valid);
			errors = errors + 1;
		end
		tick; /* posedge 1: imem_q <= mem[0], f2_v=1 */
		if (d_valid !== 1'b0) begin
			$display("FAIL reset: d_valid=%b on cycle 1", d_valid);
			errors = errors + 1;
		end
		tick; /* posedge 2: i_rdata <= mem[0], r_v=1 -> d_valid=1 */
		for (i = 0; i < 10000; i = i + 1) begin
			check_invariants;
			expect_d(i * 4, "throughput");
			tick;
		end
		if (errors == e0)
			$display("PASS atg_cpu_fetch.throughput (10000 insts / 10000 cycles)");

		/* 2. Exact redirect bubble counts: JAL (2 bubbles) & BRANCH/JALR (3 bubbles). */
		e0 = errors;
		/* JAL in D at cycle C: consume current instruction AND assert redir_valid on cycle C. */
		redir_valid = 1'b1;
		redir_pc = 32'h0000_1234;
		#1;
		expect_d(10000 * 4, "jal_c0");
		tick; /* posedge C->C+1 */
		redir_valid = 1'b0;
		#1;
		if (d_valid !== 1'b0) begin
			$display("FAIL jal_c1: expected bubble 1, got d_valid=1 pc=%h", d_pc);
			errors = errors + 1;
		end
		tick; /* posedge C+1->C+2 */
		if (d_valid !== 1'b0) begin
			$display("FAIL jal_c2: expected bubble 2, got d_valid=1 pc=%h", d_pc);
			errors = errors + 1;
		end
		tick; /* posedge C+2->C+3 */
		expect_d(32'h0000_1234, "jal_c3_target");
		tick;
		expect_d(32'h0000_1238, "jal_c4_next");
		tick;
		expect_d(32'h0000_123C, "jal_c5_next2");

		/* BRANCH / JALR: branch in D on C, resolved in X on C+1 (squashing D's C+1 inst). */
		tick; /* C: branch (0x1240) accepted in D -> moves to X */
		expect_d(32'h0000_1240, "br_c0");
		tick; /* C+1: branch in X asserts redir_valid; D has fallthrough 0x1244 (squashed = bubble 1) */
		expect_d(32'h0000_1244, "br_c1_squashed");
		redir_valid = 1'b1;
		redir_pc = 32'h0000_4560;
		#1;
		tick; /* posedge C+1->C+2 */
		redir_valid = 1'b0;
		#1;
		if (d_valid !== 1'b0) begin
			$display("FAIL br_c2: expected bubble 2");
			errors = errors + 1;
		end
		tick; /* posedge C+2->C+3 */
		if (d_valid !== 1'b0) begin
			$display("FAIL br_c3: expected bubble 3");
			errors = errors + 1;
		end
		tick; /* posedge C+3->C+4 */
		expect_d(32'h0000_4560, "br_c4_target");
		tick;
		expect_d(32'h0000_4564, "br_c5_next");
		if (errors == e0)
			$display("PASS atg_cpu_fetch.bubbles (jal=2, branch/jalr=3)");

		/* 3. Back-to-back double redirect, redirect+stall, full/empty queue redirect, full-queue resume. */
		e0 = errors;
		/* Double redirect: C -> T1, C+1 -> T2 */
		redir_valid = 1'b1;
		redir_pc = 32'h0000_2000;
		#1;
		tick;
		redir_valid = 1'b1;
		redir_pc = 32'h0000_3000;
		#1;
		if (d_valid !== 1'b0) begin
			$display("FAIL b2b_c1: expected d_valid=0");
			errors = errors + 1;
		end
		tick;
		redir_valid = 1'b0;
		#1;
		if (d_valid !== 1'b0) begin
			$display("FAIL b2b_c2: expected d_valid=0");
			errors = errors + 1;
		end
		tick;
		if (d_valid !== 1'b0) begin
			$display("FAIL b2b_c3: expected d_valid=0");
			errors = errors + 1;
		end
		tick;
		expect_d(32'h0000_3000, "b2b_c4_t2");
		tick;
		expect_d(32'h0000_3004, "b2b_c5_t2p4");
		tick;

		/* Fill queue completely (d_ready = 0) and verify i_en drops to 0. */
		d_ready = 1'b0;
		for (cyc = 0; cyc < 10; cyc = cyc + 1) begin
			check_invariants;
			tick;
		end
		if (dut.cnt !== 3'd4 || dut.f2_v !== 1'b0 || dut.r_v !== 1'b0 || i_en !== 1'b0) begin
			$display("FAIL full_q: cnt=%0d f2=%0d r=%0d i_en=%b",
				dut.cnt, dut.f2_v, dut.r_v, i_en);
			errors = errors + 1;
		end

		/* Resume from full queue: 64 consecutive cycles with ZERO bubbles. */
		d_ready = 1'b1;
		#1;
		for (i = 0; i < 64; i = i + 1) begin
			check_invariants;
			expect_d(32'h0000_3008 + i * 4, "resume_full");
			tick;
		end

		/* Redirect while queue is FULL AND d_ready = 0 (simultaneous stall). */
		d_ready = 1'b0;
		repeat (8) tick;
		if (dut.cnt !== 3'd4) begin
			$display("FAIL redir_full_prep: cnt=%0d want 4", dut.cnt);
			errors = errors + 1;
		end
		redir_valid = 1'b1;
		redir_pc = 32'h0000_7800;
		#1;
		tick;
		redir_valid = 1'b0;
		#1;
		if (d_valid !== 1'b0) begin
			$display("FAIL redir_full_c1: expected bubble 1");
			errors = errors + 1;
		end
		tick;
		if (d_valid !== 1'b0) begin
			$display("FAIL redir_full_c2: expected bubble 2");
			errors = errors + 1;
		end
		tick;
		/* Hold d_ready=0 for 3 more cycles: target must appear on C+3 and stay held. */
		expect_d(32'h0000_7800, "redir_full_hold0");
		tick;
		expect_d(32'h0000_7800, "redir_full_hold1");
		tick;
		expect_d(32'h0000_7800, "redir_full_hold2");
		d_ready = 1'b1;
		#1;
		for (i = 0; i < 16; i = i + 1) begin
			expect_d(32'h0000_7800 + i * 4, "redir_full_drain");
			tick;
		end

		/* Redirect while queue is EMPTY (cnt == 0): drain via redirect with d_ready=1. */
		redir_valid = 1'b1;
		redir_pc = 32'h0000_4000;
		#1;
		tick;
		redir_valid = 1'b0;
		tick;
		tick;
		expect_d(32'h0000_4000, "redir_empty_prep_0");
		tick;
		if (dut.cnt !== 3'd0) begin
			$display("FAIL redir_empty_prep: cnt=%0d want 0", dut.cnt);
			errors = errors + 1;
		end
		redir_valid = 1'b1;
		redir_pc = 32'h0001_FFF8; /* wraps near top of 128 KiB IMEM */
		#1;
		tick;
		redir_valid = 1'b0;
		#1;
		tick;
		tick;
		expect_d(32'h0001_FFF8, "redir_empty_0");
		tick;
		expect_d(32'h0001_FFFC, "redir_empty_1");
		tick;
		/* Out-of-range PC bits preserved on d_pc while IMEM wraps. */
		expect_d(32'h0002_0000, "redir_empty_wrap");
		tick;

		/* Unaligned redirect PC preserves low 2 bits on d_pc while i_addr stays aligned. */
		redir_valid = 1'b1;
		redir_pc = 32'h0000_0102;
		#1;
		tick;
		redir_valid = 1'b0;
		tick;
		tick;
		check_invariants;
		expect_d(32'h0000_0102, "unaligned_pc0");
		tick;
		expect_d(32'h0000_0106, "unaligned_pc1");
		tick;

		/* Stop (fetch_en = 0) and resume (fetch_en = 1) + DMA write while stopped. */
		fetch_en = 1'b0;
		#1;
		if (i_en !== 1'b0) begin
			$display("FAIL stop: i_en=%b want 0", i_en);
			errors = errors + 1;
		end
		/* Drain any in-flight instructions. */
		begin : blk_drain
			reg [31:0] cur_pc;
			cur_pc = 32'h0000_010A;
			for (cyc = 0; cyc < 10; cyc = cyc + 1) begin
				if (d_valid) begin
					expect_d(cur_pc, "stop_drain");
					cur_pc = {cur_pc[31:2] + 30'd1, cur_pc[1:0]};
				end
				tick;
			end
			if (d_valid !== 1'b0 || i_en !== 1'b0) begin
				$display("FAIL stop_idle: d_valid=%b i_en=%b", d_valid, i_en);
				errors = errors + 1;
			end
			/* Update IMEM word via DMA port B while stopped. */
			ref_imem[15'h0400] = 32'hDEAD_BEEF;
			x_en = 1'b1; x_we = 1'b1; x_imem = 1'b1;
			x_addr = 32'h0000_1000; x_wdata = 32'hDEAD_BEEF;
			tick;
			x_en = 1'b0; x_we = 1'b0; x_imem = 1'b0;
			/* Resume without redirect: must continue seamlessly at cur_pc. */
			fetch_en = 1'b1;
			#1;
			tick;
			tick;
			expect_d(cur_pc, "stop_resume_seq");
			tick;
			/* Redirect to DMA-updated word. */
			redir_valid = 1'b1;
			redir_pc = 32'h0000_1000;
			#1;
			tick;
			redir_valid = 1'b0;
			tick;
			tick;
			expect_d(32'h0000_1000, "dma_updated_word");
		end
		if (errors == e0)
			$display("PASS atg_cpu_fetch.directed");

		/* 4. Randomized stress test: > 1,050,000 instructions delivered to D. */
		e0 = errors;
		reset_dut;
		begin : blk_rand
			reg [31:0] exp_pc;
			reg prev_redir;
			reg prev_fen;
			integer stall_burst;
			integer stop_burst;
			integer rnd;
			integer target_insts;
			reg [14:0] tgt_w;

			target_insts = 1050000;
			exp_pc = 32'd0;
			prev_redir = 1'b0;
			prev_fen = 1'b1;
			stall_burst = 0;
			stop_burst = 0;
			fetch_en = 1'b1;
			d_ready = 1'b1;
			redir_valid = 1'b0;
			#1;

			while (rand_delivered < target_insts && errors < 20) begin
				/* Decide stimulus for this cycle (before posedge). */
				rnd = $random(seed);

				/* Stall bursts so queue hits both 0 and 4 often. */
				if (stall_burst > 0) begin
					d_ready = 1'b0;
					stall_burst = stall_burst - 1;
				end else if ((rnd & 31) == 0) begin
					d_ready = 1'b0;
					stall_burst = (rnd >> 5) & 7;
				end else if ((rnd & 7) == 0) begin
					d_ready = 1'b0;
				end else begin
					d_ready = 1'b1;
				end

				/* Stop / resume bursts via fetch_en. */
				if (stop_burst > 0) begin
					fetch_en = 1'b0;
					stop_burst = stop_burst - 1;
				end else if (((rnd >> 8) & 127) == 0) begin
					fetch_en = 1'b0;
					stop_burst = 1 + ((rnd >> 15) & 7);
				end else begin
					fetch_en = 1'b1;
				end
				if (prev_fen != fetch_en)
					cnt_stop_resume = cnt_stop_resume + 1;

				/* Redirects: single, back-to-back, at full, at empty, with stall. */
				if (prev_redir && (((rnd >> 18) & 3) == 0)) begin
					redir_valid = 1'b1;
					cnt_redir_b2b = cnt_redir_b2b + 1;
				end else if (((rnd >> 20) & 31) == 0) begin
					redir_valid = 1'b1;
				end else begin
					redir_valid = 1'b0;
				end
				tgt_w = $random(seed);
				redir_pc = {15'd0, tgt_w, 2'b00};
				#1;

				check_invariants;

				if (dut.cnt == 3'd4)
					cnt_full_cycles = cnt_full_cycles + 1;
				if (!dut.redir_v_r && !dut.q_vld && dut.r_v && d_ready)
					cnt_byp_cycles = cnt_byp_cycles + 1;

				if (redir_valid) begin
					cnt_redir = cnt_redir + 1;
					if (!d_ready)
						cnt_redir_stall = cnt_redir_stall + 1;
					if (dut.cnt == 3'd4)
						cnt_redir_full = cnt_redir_full + 1;
					if (dut.cnt == 3'd0)
						cnt_redir_empty = cnt_redir_empty + 1;
				end

				/* Check delivered instruction before posedge. */
				if (d_valid && d_ready) begin
					if (d_pc !== exp_pc || d_inst !== ref_imem[exp_pc[16:2]]) begin
						$display("FAIL rand inst #%0d: got pc=%h inst=%h want pc=%h inst=%h",
							rand_delivered, d_pc, d_inst, exp_pc, ref_imem[exp_pc[16:2]]);
						errors = errors + 1;
					end
					rand_delivered = rand_delivered + 1;
				end

				/* Update golden next PC for after posedge. */
				if (redir_valid)
					exp_pc = redir_pc;
				else if (d_valid && d_ready)
					exp_pc = {exp_pc[31:2] + 30'd1, exp_pc[1:0]};

				prev_redir = redir_valid;
				prev_fen = fetch_en;
				tick;
			end
		end

		if (cnt_redir == 0 || cnt_redir_b2b == 0 || cnt_redir_stall == 0 ||
		    cnt_redir_full == 0 || cnt_redir_empty == 0 || cnt_stop_resume == 0 ||
		    cnt_full_cycles == 0 || cnt_byp_cycles == 0) begin
			$display("FAIL rand coverage zero: redir=%0d b2b=%0d stall=%0d full=%0d empty=%0d stop=%0d qfull=%0d byp=%0d",
				cnt_redir, cnt_redir_b2b, cnt_redir_stall, cnt_redir_full,
				cnt_redir_empty, cnt_stop_resume, cnt_full_cycles, cnt_byp_cycles);
			errors = errors + 1;
		end

		$display("info: rand_delivered=%0d redir=%0d b2b=%0d redir_stall=%0d redir_full=%0d redir_empty=%0d stop_resume=%0d full_cyc=%0d byp_cyc=%0d",
			rand_delivered, cnt_redir, cnt_redir_b2b, cnt_redir_stall,
			cnt_redir_full, cnt_redir_empty, cnt_stop_resume, cnt_full_cycles, cnt_byp_cycles);

		if (errors == e0)
			$display("PASS atg_cpu_fetch.random");
		if (errors == 0)
			$display("PASS atg_cpu_fetch");
		$finish;
	end
endmodule

`default_nettype wire
