/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_dec_tb: the decode vectors of mk/gsi1asm.py --dec-table
 * (sim/tb-us+/su/dec_table.hex: instruction, uop with NREGS 32 / PACKED 0 /
 * SUBGROUP 0, uop with NREGS 64 / PACKED 1 / SUBGROUP 1 / MS4 1) through
 * two decoders, plus the valid/ready register;
 * texszs: texsz.s (immediate 3) faults without MS4 and is TEXSZ 0x4B with it;
 * load_exec: lw.x, ld.64.x and texf.x through a third decoder with
 * GHCI_MINOR 1 (the table's two have GHCI_MINOR 0);
 * pipe: the two-stage decoder (PIPE_TAB 1) gives the uop, warp and pc of the
 * third decoder for every instruction before the back-pressure case.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_dec_tb;
`include "atg_su_uop.vh"
	localparam NV = 5624;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg d_valid = 1'b0;
	reg [1:0] d_warp = 2'd0;
	reg [15:0] d_pc = 16'd0;
	reg [63:0] d_instr = 64'd0;
	reg u_ready = 1'b1;
	wire d_ready_a, d_ready_b, u_valid_a, u_valid_b;
	wire [1:0] u_warp_a, u_warp_b;
	wire [15:0] u_pc_a, u_pc_b;
	wire [ATG_UOP_W-1:0] u_uop_a, u_uop_b;
	reg [295:0] vec [0:NV-1];
	integer errors = 0, e0 = 0;
	integer i, n_op, n_fault, n_legal;
	integer seed = 1;

	always #5 clk = !clk;

	atg_su_dec dut_a (
		.clk(clk), .rst_n(rst_n), .d_valid(d_valid), .d_ready(d_ready_a), .d_warp(d_warp),
		.d_pc(d_pc), .d_instr(d_instr), .d_nregs(7'd32), .u_valid(u_valid_a), .u_ready(u_ready),
		.u_warp(u_warp_a), .u_pc(u_pc_a), .u_uop(u_uop_a)
	);
	atg_su_dec #(.NREGS(64), .PACKED(1), .SUBGROUP(1), .MS4(1)) dut_b (
		.clk(clk), .rst_n(rst_n), .d_valid(d_valid), .d_ready(d_ready_b), .d_warp(d_warp),
		.d_pc(d_pc), .d_instr(d_instr), .d_nregs(7'd64), .u_valid(u_valid_b), .u_ready(u_ready),
		.u_warp(u_warp_b), .u_pc(u_pc_b), .u_uop(u_uop_b)
	);

	wire d_ready_c, u_valid_c;
	wire [1:0] u_warp_c;
	wire [15:0] u_pc_c;
	wire [ATG_UOP_W-1:0] u_uop_c;
	atg_su_dec #(.GHCI_MINOR(1)) dut_c (
		.clk(clk), .rst_n(rst_n), .d_valid(d_valid), .d_ready(d_ready_c), .d_warp(d_warp),
		.d_pc(d_pc), .d_instr(d_instr), .d_nregs(7'd32), .u_valid(u_valid_c), .u_ready(u_ready),
		.u_warp(u_warp_c), .u_pc(u_pc_c), .u_uop(u_uop_c)
	);

	wire d_ready_d, u_valid_d;
	wire [1:0] u_warp_d;
	wire [15:0] u_pc_d;
	wire [ATG_UOP_W-1:0] u_uop_d;
	atg_su_dec #(.GHCI_MINOR(1), .PIPE_TAB(1)) dut_d (
		.clk(clk), .rst_n(rst_n), .d_valid(d_valid), .d_ready(d_ready_d), .d_warp(d_warp),
		.d_pc(d_pc), .d_instr(d_instr), .d_nregs(7'd32), .u_valid(u_valid_d), .u_ready(u_ready),
		.u_warp(u_warp_d), .u_pc(u_pc_d), .u_uop(u_uop_d)
	);

	/* The outputs of dut_c, in order, for the comparison with dut_d. */
	reg [ATG_UOP_W+17:0] pipe_q [0:NV+255];
	integer pipe_wr = 0, pipe_rd = 0;
	reg pipe_on = 1'b1;
	always @(posedge clk)
		if (rst_n && pipe_on) begin
			if (u_valid_c) begin
				pipe_q[pipe_wr] = {u_warp_c, u_pc_c, u_uop_c};
				pipe_wr = pipe_wr + 1;
			end
			if (u_valid_d) begin
				if (pipe_rd >= pipe_wr || pipe_q[pipe_rd] !== {u_warp_d, u_pc_d, u_uop_d}) begin
					$display("FAIL atg_su_dec.pipe n=%0d d=%h want %h", pipe_rd,
						{u_warp_d, u_pc_d, u_uop_d}, pipe_q[pipe_rd]);
					errors = errors + 1;
				end
				pipe_rd = pipe_rd + 1;
			end
		end

	function [ATG_UOP_W-1:0] uop_bit;
		input integer n;
		uop_bit = {{(ATG_UOP_W-1){1'b0}}, 1'b1} << n;
	endfunction

	/* A GHCI 1.1 form x that loads or fetches in the helper and killed lanes
	 * too: dut_c (GHCI_MINOR 1) decodes it as it decodes the plain form p,
	 * with the uop bits `diff` set; dut_a (GHCI_MINOR 0) refuses it. */
	task load_exec;
		input [63:0] p, x;
		input [ATG_UOP_W-1:0] diff;
		reg [ATG_UOP_W-1:0] want;
		begin
			@(negedge clk);
			d_valid = 1'b1;
			d_instr = p;
			@(negedge clk);
			d_valid = 1'b0;
			want = u_uop_a | diff;
			if (u_uop_c !== u_uop_a || u_uop_a[ATG_UOP_ILL] || (u_uop_a & diff) != 0) begin
				$display("FAIL atg_su_dec.load_exec plain w=%h a=%h c=%h", p, u_uop_a, u_uop_c);
				errors = errors + 1;
			end
			@(negedge clk);
			d_valid = 1'b1;
			d_instr = x;
			@(negedge clk);
			d_valid = 1'b0;
			if (u_uop_c !== want || u_uop_a !== ({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL)) begin
				$display("FAIL atg_su_dec.load_exec w=%h a=%h c=%h want %h", x, u_uop_a, u_uop_c, want);
				errors = errors + 1;
			end
		end
	endtask

	/* An encoding next to them that stays illegal at GHCI 1.1. */
	task load_exec_bad;
		input [63:0] w;
		begin
			@(negedge clk);
			d_valid = 1'b1;
			d_instr = w;
			@(negedge clk);
			d_valid = 1'b0;
			if (u_uop_c !== ({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL)) begin
				$display("FAIL atg_su_dec.load_exec illegal w=%h c=%h", w, u_uop_c);
				errors = errors + 1;
			end
		end
	endtask

	/* One instruction through both decoders; compare the uops. */
	task one;
		input [63:0] w;
		input [ATG_UOP_W-1:0] want_a, want_b;
		input integer kind;
		begin
			@(negedge clk);
			d_valid = 1'b1;
			d_instr = w;
			d_pc = $random(seed);
			d_warp = $random(seed);
			@(negedge clk);
			d_valid = 1'b0;
			if (!u_valid_a || !u_valid_b || u_pc_a !== d_pc || u_warp_a !== d_warp) begin
				$display("FAIL atg_su_dec.handshake w=%h", w);
				errors = errors + 1;
			end
			if (u_uop_a !== want_a || u_uop_b !== want_b) begin
				$display("FAIL atg_su_dec.%s w=%h a=%h want %h b=%h want %h",
					kind == 0 ? "table" : "operands", w, u_uop_a, want_a, u_uop_b,
					want_b);
				errors = errors + 1;
			end
		end
	endtask

	initial begin
		$readmemh("sim/tb-us+/su/dec_table.hex", vec);
		repeat (2) @(negedge clk);
		rst_n = 1'b1;
		n_fault = 0;
		n_legal = 0;
		/* The table: every entry of gsi1asm.py's table with random fields. */
		n_op = 0;
		for (i = 0; i < NV - 2000; i = i + 1) begin
			one(vec[i][295:232], vec[i][116 +: ATG_UOP_W], vec[i][0 +: ATG_UOP_W], 0);
			n_op = n_op + 1;
			if (vec[i][116 + ATG_UOP_ILL])
				n_fault = n_fault + 1;
			else
				n_legal = n_legal + 1;
		end
		if (errors == 0)
			$display("PASS atg_su_dec.table");
		/* Random 64-bit words (7-bit operands, immediates, word1 fields). */
		for (i = NV - 2000; i < NV; i = i + 1)
			one(vec[i][295:232], vec[i][116 +: ATG_UOP_W], vec[i][0 +: ATG_UOP_W], 1);
		if (errors == 0)
			$display("PASS atg_su_dec.operands");
		/* lw.x, ld.64.x: the uop's sub[0]; texf.x: the TEX op's bit 4.  The
		 * uop's rs3 is word0[31:27] (unused here), so funct7[2] shows there
		 * too on a two-coordinate texf; a .3 form takes rs3 from rs1. */
		e0 = errors;
		load_exec(64'h0000000000432403, 64'h0002000000432403, uop_bit(ATG_UOP_SUB));	/* lw r8, 4(r6) */
		load_exec(64'h0000000000833503, 64'h0002000000833503, uop_bit(ATG_UOP_SUB));	/* ld.64 r10, 8(r6) */
		load_exec(64'h000400000083222b, 64'h000400000883222b,
			uop_bit(ATG_UOP_OP + ATG_TEX_FETCHX) | uop_bit(ATG_UOP_RS3));	/* texf r4, r6, r8, 2 */
		load_exec(64'h000400004083222b, 64'h000400004883222b,
			uop_bit(ATG_UOP_OP + ATG_TEX_FETCHX));	/* texf.3 r4, r6, r8, 2 */
		load_exec_bad(64'h0006000000432403);	/* lw, sub 3 */
		load_exec_bad(64'h000a000000432403);	/* lw.x with .acq */
		load_exec_bad(64'h0022000000833503);	/* ld.64.x, sub[4] */
		load_exec_bad(64'h000400001883222b);	/* texf, funct7 12 */
		load_exec_bad(64'h000400008883222b);	/* texf.x, funct7[6] */
		load_exec_bad(64'h000400400883222b);	/* texf.x with a sampler index */
		if (errors == e0)
			$display("PASS atg_su_dec.load_exec");
		/* Faults: compressed forms, registers >= NREGS, the optional sets. */
		one({32'd0, 32'h00000010}, ({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL),
			({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL), 2);
		/* add r1, r40, r2: rs1 = 40 is beyond NREGS 32 only. */
		if (1) begin
			@(negedge clk);
			d_valid = 1'b1;
			d_instr = {32'h00000004, 32'h002400b3};
			@(negedge clk);
			d_valid = 1'b0;
			if (!u_uop_a[ATG_UOP_ILL] || u_uop_b[ATG_UOP_ILL]) begin
				$display("FAIL atg_su_dec.fault nregs a=%h b=%h", u_uop_a, u_uop_b);
				errors = errors + 1;
			end
		end
		/* fadd2 r1, r2, r3 (PACKED), vote.any r1, r2 (SUBGROUP). */
		for (i = 0; i < 2; i = i + 1) begin
			@(negedge clk);
			d_valid = 1'b1;
			d_instr = i == 0 ? {32'd0, 32'h003100db} : {32'd0, 32'h000140fb};
			@(negedge clk);
			d_valid = 1'b0;
			if (!u_uop_a[ATG_UOP_ILL] || u_uop_b[ATG_UOP_ILL]) begin
				$display("FAIL atg_su_dec.fault option %0d a=%h b=%h", i, u_uop_a,
					u_uop_b);
				errors = errors + 1;
			end
		end
		/* Illegal in both: custom-3 funct3 110, and operand 63 as rs1, rs2,
		 * rs3 or rd. */
		one({32'd0, 32'h0000e07b}, ({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL),
			({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL), 2);
		one({32'h00000004, 32'h002f80b3}, ({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL),
			({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL), 2);
		one({32'h00000010, 32'h01f100b3}, ({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL),
			({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL), 2);
		one({32'h00000040, 32'hf83100c3}, ({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL),
			({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL), 2);
		one({32'h00000001, 32'h00208fb3}, ({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL),
			({{(ATG_UOP_W-1){1'b0}}, 1'b1} << ATG_UOP_ILL), 2);
		repeat (8) @(negedge clk);
		pipe_on = 1'b0;
		if (pipe_rd != pipe_wr || pipe_wr < NV) begin
			$display("FAIL atg_su_dec.pipe %0d of %0d", pipe_rd, pipe_wr);
			errors = errors + 1;
		end
		/* Back-pressure: u_ready 0 holds the register and d_ready falls. */
		@(negedge clk);
		u_ready = 1'b0;
		d_valid = 1'b1;
		d_instr = {32'd0, 32'h00000013};
		@(negedge clk);
		d_instr = {32'd0, 32'h00100093};
		@(negedge clk);
		if (d_ready_a || u_uop_a[ATG_UOP_IMM +: 32] !== 32'd0) begin
			$display("FAIL atg_su_dec.fault back-pressure");
			errors = errors + 1;
		end
		u_ready = 1'b1;
		@(negedge clk);
		d_valid = 1'b0;
		if (u_uop_a[ATG_UOP_IMM +: 32] !== 32'd1) begin
			$display("FAIL atg_su_dec.fault back-pressure release");
			errors = errors + 1;
		end
		if (errors == 0)
			$display("PASS atg_su_dec.fault");
		/* texsz.s r5, 3: an ISA fault without MS4, op 0x4B (no rs1) with it. */
		e0 = errors;
		@(negedge clk);
		d_valid = 1'b1;
		d_instr = {32'h00060000, 32'h003032ab};
		@(negedge clk);
		d_valid = 1'b0;
		if (!u_uop_a[ATG_UOP_ILL] || u_uop_b[ATG_UOP_ILL] || u_uop_b[ATG_UOP_OP +: 8] !== 8'h4B ||
		    u_uop_b[ATG_UOP_UNIT +: 4] !== ATG_UNIT_TEX || u_uop_b[ATG_UOP_USE1]) begin
			$display("FAIL atg_su_dec.texszs a=%h b=%h", u_uop_a, u_uop_b);
			errors = errors + 1;
		end
		if (errors == e0)
			$display("PASS atg_su_dec.texszs");
		$display("atg_su_dec: %0d table vectors (%0d legal, %0d faults)", n_op, n_legal,
			n_fault);
		if (errors == 0)
			$display("PASS atg_su_dec");
		$finish;
	end

	initial begin
		#2000000;
		$display("FAIL atg_su_dec timeout");
		$finish;
	end
endmodule

`default_nettype wire
