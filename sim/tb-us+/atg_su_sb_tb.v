/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_sb_tb: the scoreboard issue stage (NPHYS 8, NWARPS 4, 4 entries).
 * A model of atg_su_opd takes every issue and pulses x_end G cycles
 * later.  raw: a read of a pending lw rd replays until its release (wake);
 * waw: a write into a pending texl rd..rd+3 replays, so does a texl.3.c
 * whose rs1+3 is in it; full: four pending
 * loads fill a warp's entries, a fifth replays, another warp issues;
 * wait: wait/fence/end against the counters; fault: ILL pulses fault with
 * the pc and feedback 1; short: a reader of a short writer's rd is held
 * until the result is in the RF (SHORT_LAT + 1 - G cycles after x_end).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_sb_tb;
`include "atg_su_uop.vh"
	localparam LAT = 6;
	localparam G = 4;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg u_valid = 1'b0;
	reg [1:0] u_warp = 0;
	reg [15:0] u_pc = 0;
	reg [ATG_UOP_W-1:0] u_uop = 0;
	wire u_ready, i_valid, fb_valid, busy, fault;
	reg i_ready = 1'b1;
	wire [1:0] i_warp, fb_warp;
	wire [15:0] i_pc, fault_pc;
	wire [ATG_UOP_W-1:0] i_uop;
	wire [2:0] i_sbe;
	reg x_end = 1'b0;
	wire [1:0] fb_kind;
	wire [3:0] wake;
	reg rel_valid = 1'b0;
	reg [1:0] rel_warp = 0;
	reg [2:0] rel_sbe = 0, rel_cls = 0;
	reg wb_stall = 1'b0;
	integer errors = 0;
	integer cyc = 0;
	integer last_issue_cyc, last_xend_cyc;

	always #5 clk = !clk;

	atg_su_sb #(.NPHYS(8), .SHORT_LAT(LAT), .BYPASS(0)) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .u_valid(u_valid), .u_ready(u_ready), .u_warp(u_warp),
		.u_pc(u_pc), .u_uop(u_uop), .i_valid(i_valid), .i_ready(i_ready), .i_warp(i_warp),
		.i_pc(i_pc), .i_uop(i_uop), .i_sbe(i_sbe), .x_end(x_end), .fb_valid(fb_valid),
		.fb_warp(fb_warp), .fb_kind(fb_kind), .wake(wake), .rel_valid(rel_valid),
		.rel_warp(rel_warp), .rel_sbe(rel_sbe), .rel_cls(rel_cls), .wb_stall(wb_stall),
		.busy(busy), .fault(fault), .fault_pc(fault_pc)
	);

	/* The opd model: x_end G + 1 cycles after each issue, in order. */
	reg [31:0] xq [0:63];
	integer xh = 0, xt = 0;
	always @(posedge clk) begin
		cyc <= cyc + 1;
		if (i_valid && i_ready) begin
			xq[xt % 64] <= cyc + G + 1;
			xt <= xt + 1;
			last_issue_cyc <= cyc;
		end
	end
	always @(negedge clk) begin
		x_end = xh != xt && xq[xh % 64] <= cyc;
		if (x_end) begin
			xh = xh + 1;
			last_xend_cyc = cyc;
		end
	end

	function [ATG_UOP_W-1:0] mk;
		input [3:0] unit;
		input [7:0] op;
		input [2:0] cls;
		input [6:0] rd, rs1, rs2;
		input wrd, u1, u2;
		input [2:0] ndst;
		reg [ATG_UOP_W-1:0] u;
		begin
			u = 0;
			u[ATG_UOP_UNIT +: 4] = unit;
			u[ATG_UOP_OP +: 8] = op;
			u[ATG_UOP_CLS +: 3] = cls;
			u[ATG_UOP_RD +: 7] = rd;
			u[ATG_UOP_RS1 +: 7] = rs1;
			u[ATG_UOP_RS2 +: 7] = rs2;
			u[ATG_UOP_WRD] = wrd;
			u[ATG_UOP_USE1] = u1;
			u[ATG_UOP_USE2] = u2;
			u[ATG_UOP_NDST +: 3] = ndst;
			mk = u;
		end
	endfunction

	function [ATG_UOP_W-1:0] alu;	/* add rd, rs1, rs2 */
		input [6:0] rd, rs1, rs2;
		alu = mk(ATG_UNIT_ALU, 0, ATG_CLS_A, rd, rs1, rs2, 1, 1, 1, 1);
	endfunction
	function [ATG_UOP_W-1:0] lw;	/* lw rd, 0(rs1) */
		input [6:0] rd, rs1;
		lw = mk(ATG_UNIT_LSU, ATG_LSU_LW, ATG_CLS_M, rd, rs1, 0, 1, 1, 0, 1);
	endfunction
	function [ATG_UOP_W-1:0] sw;	/* sw rs2, 0(rs1) */
		input [6:0] rs1, rs2;
		sw = mk(ATG_UNIT_LSU, ATG_LSU_SW, ATG_CLS_M, 0, rs1, rs2, 0, 1, 1, 0);
	endfunction
	function [ATG_UOP_W-1:0] ctl;	/* wait / end */
		input [3:0] unit;
		input [7:0] op;
		input [11:0] imm;
		reg [ATG_UOP_W-1:0] u;
		begin
			u = mk(unit, op, ATG_CLS_A, 0, 0, 0, 0, 0, 0, 0);
			u[ATG_UOP_IMM +: 32] = {20'd0, imm};
			ctl = u;
		end
	endfunction

	/* Present one instruction; returns 0 issued, 1 issued/wc, 2 replay,
	 * 3 consumed without issue; sbe is the entry. */
	integer res;
	reg [2:0] sbe;
	reg was_issue;
	task send;
		input [1:0] w;
		input [15:0] pc;
		input [ATG_UOP_W-1:0] u;
		begin
			@(negedge clk);
			u_valid = 1'b1;
			u_warp = w;
			u_pc = pc;
			u_uop = u;
			#1;
			while (!u_ready) begin
				@(negedge clk);
				#1;
			end
			was_issue = i_valid;
			sbe = i_sbe;
			if (!fb_valid || fb_warp !== w)
				res = -1;
			else if (fb_kind == 2'd2)
				res = 2;
			else if (!i_valid)
				res = 3;
			else
				res = fb_kind;
			@(negedge clk);
			u_valid = 1'b0;
		end
	endtask

	task do_rel;
		input [1:0] w;
		input [2:0] e;
		input [2:0] c;
		begin
			@(negedge clk);
			rel_valid = 1'b1;
			rel_warp = w;
			rel_sbe = e;
			rel_cls = c;
			#1;
			if (wake !== (4'd1 << w)) begin
				$display("FAIL atg_su_sb wake %b", wake);
				errors = errors + 1;
			end
			@(negedge clk);
			rel_valid = 1'b0;
		end
	endtask

	task chk;
		input integer want;
		input [8*24-1:0] what;
		begin
			if (res != want) begin
				$display("FAIL atg_su_sb.%0s: result %0d want %0d", what, res, want);
				errors = errors + 1;
			end
		end
	endtask

	reg run_board = 1'b0;
	wire board_done;
	wire [31:0] board_errors;
	atg_su_sb_board_chk u_board (
		.clk(clk), .start(run_board), .done(board_done), .errors(board_errors)
	);

	reg [2:0] e_lw, e_tex;
	reg [2:0] ents [0:3];
	integer k, ec;
	initial begin
		repeat (2) @(negedge clk);
		rst_n = 1'b1;
		/* raw */
		ec = errors;
		send(0, 1, lw(5, 1));
		chk(0, "raw lw");
		e_lw = sbe;
		send(0, 2, alu(6, 5, 1));
		chk(2, "raw replay rs1");
		send(0, 2, alu(6, 1, 5));
		chk(2, "raw replay rs2");
		send(0, 2, alu(5, 1, 2));
		chk(2, "raw replay waw rd");
		send(1, 2, alu(6, 5, 1));
		chk(0, "raw other warp");
		do_rel(0, e_lw, ATG_CLS_M);
		send(0, 2, alu(6, 5, 1));
		chk(0, "raw after release");
		if (errors == ec)
			$display("PASS atg_su_sb.raw");
		/* waw: texl r8 (rd..rd+3) */
		ec = errors;
		u_uop = mk(ATG_UNIT_TEX, ATG_TEX_TEXL, ATG_CLS_T, 8, 0, 1, 1, 1, 1, 4);
		u_uop[ATG_UOP_PAIR] = 1'b1;
		send(2, 10, u_uop);
		chk(0, "waw texl");
		e_tex = sbe;
		send(2, 11, alu(11, 1, 2));
		chk(2, "waw r11");
		send(2, 11, alu(8, 1, 2));
		chk(2, "waw r8");
		send(2, 11, alu(12, 1, 2));
		chk(0, "waw r12");
		send(2, 12, alu(13, 10, 2));
		chk(2, "waw read r10");
		/* texl.3.c r20, r5: reads r5-r8 (rs1+3 = rs3 + 1 = r8): replays;
		 * texl.c r20, r5 reads r5-r7 only: issues. */
		u_uop = mk(ATG_UNIT_TEX, ATG_TEX_TEXL | 8'd4, ATG_CLS_T, 20, 5, 1, 1, 1, 1, 4);
		u_uop[ATG_UOP_PAIR] = 1'b1;
		u_uop[ATG_UOP_USE3] = 1'b1;
		u_uop[ATG_UOP_RS3 +: 7] = 7'd7;
		u_uop[ATG_UOP_THREE] = 1'b1;
		send(2, 12, u_uop);
		chk(2, "waw texl.3.c reads rs1+3");
		u_uop[ATG_UOP_THREE] = 1'b0;
		send(2, 12, u_uop);
		chk(0, "waw texl.c");
		do_rel(2, sbe, ATG_CLS_T);
		/* A texture over r6..r9 overlaps too. */
		u_uop = mk(ATG_UNIT_TEX, ATG_TEX_TEXL, ATG_CLS_T, 6, 0, 1, 1, 1, 1, 4);
		send(2, 13, u_uop);
		chk(2, "waw texl over texl");
		do_rel(2, e_tex, ATG_CLS_T);
		send(2, 11, alu(11, 1, 2));
		chk(0, "waw after release");
		if (errors == ec)
			$display("PASS atg_su_sb.waw");
		/* full */
		ec = errors;
		for (k = 0; k < 4; k = k + 1) begin
			send(1, 20 + k, lw(20 + k, 1));
			chk(0, "full lw");
			ents[k] = sbe;
		end
		if (ents[0] == ents[1] || ents[1] == ents[2] || ents[2] == ents[3] || ents[0] == ents[3])
			begin
			$display("FAIL atg_su_sb.full entries %0d %0d %0d %0d", ents[0], ents[1], ents[2],
				ents[3]);
			errors = errors + 1;
		end
		send(1, 24, lw(30, 1));
		chk(2, "full fifth");
		send(1, 24, sw(1, 2));
		chk(0, "full store without entry");
		if (sbe !== 3'b111) begin
			$display("FAIL atg_su_sb.full store took an entry");
			errors = errors + 1;
		end
		send(3, 24, lw(30, 1));
		chk(0, "full other warp");
		do_rel(3, sbe, ATG_CLS_M);
		do_rel(1, ents[2], ATG_CLS_M);
		send(1, 24, lw(30, 1));
		chk(0, "full after release");
		if (sbe !== ents[2]) begin
			$display("FAIL atg_su_sb.full reused entry %0d want %0d", sbe, ents[2]);
			errors = errors + 1;
		end
		for (k = 0; k < 4; k = k + 1)
			do_rel(1, k, ATG_CLS_M);
		do_rel(1, 3'b111, ATG_CLS_M);	/* the store */
		if (errors == ec)
			$display("PASS atg_su_sb.full");
		/* wait / fence / end on warp 3: two stores outstanding (cm = 2). */
		ec = errors;
		send(3, 30, sw(1, 2));
		send(3, 31, sw(1, 2));
		send(3, 32, ctl(ATG_UNIT_CTL, ATG_CTL_WAIT, 12'hFF1));
		chk(2, "wait cm 1");
		send(3, 32, ctl(ATG_UNIT_CTL, ATG_CTL_WAIT, 12'hFF2));
		chk(3, "wait cm 2 satisfied");
		send(3, 33, ctl(ATG_UNIT_LSU, ATG_LSU_FENCE, 12'h001));
		chk(2, "fence");
		send(3, 33, ctl(ATG_UNIT_EXEC, ATG_EXEC_END, 12'h000));
		chk(2, "end");
		do_rel(3, 3'b111, ATG_CLS_M);
		send(3, 32, ctl(ATG_UNIT_CTL, ATG_CTL_WAIT, 12'hFF1));
		chk(3, "wait after release");
		send(3, 33, ctl(ATG_UNIT_EXEC, ATG_EXEC_END, 12'h000));
		chk(2, "end cm 1");
		do_rel(3, 3'b111, ATG_CLS_M);
		send(3, 33, ctl(ATG_UNIT_LSU, ATG_LSU_FENCE, 12'h001));
		chk(0, "fence after");
		send(3, 34, ctl(ATG_UNIT_EXEC, ATG_EXEC_END, 12'h000));
		chk(1, "end issues, wait for wc");
		if (errors == ec)
			$display("PASS atg_su_sb.wait");
		/* fault */
		ec = errors;
		@(negedge clk);
		u_valid = 1'b1;
		u_warp = 2;
		u_pc = 16'h1234;
		u_uop = 104'd1 << ATG_UOP_ILL;
		#1;
		if (!u_ready || !fault || fault_pc !== 16'h1234 || i_valid || fb_kind !== 2'd1) begin
			$display("FAIL atg_su_sb.fault");
			errors = errors + 1;
		end
		@(negedge clk);
		u_valid = 1'b0;
		#1;
		if (fault) begin
			$display("FAIL atg_su_sb.fault pulse");
			errors = errors + 1;
		end
		if (errors == ec)
			$display("PASS atg_su_sb.fault");
		/* short interlock: add r20; add r21, r20 waits until r20 is written. */
		ec = errors;
		repeat (10) @(negedge clk);
		send(0, 40, alu(20, 1, 2));
		k = last_issue_cyc;
		send(0, 41, alu(21, 20, 2));
		chk(0, "short reader");
		/* Reader issue cycle must be >= writer x_end + LAT + 1 - G. */
		if (last_issue_cyc < k + G + 1 + LAT + 1 - G) begin
			$display("FAIL atg_su_sb.short: writer %0d reader %0d", k, last_issue_cyc);
			errors = errors + 1;
		end
		send(0, 42, alu(22, 1, 2));
		k = last_issue_cyc;
		send(0, 43, alu(23, 3, 4));
		if (last_issue_cyc != k + 2) begin
			$display("FAIL atg_su_sb.short: independent waited %0d", last_issue_cyc - k);
			errors = errors + 1;
		end
		if (errors == ec)
			$display("PASS atg_su_sb.short");
		repeat (20) @(negedge clk);
		if (busy) begin
			$display("FAIL atg_su_sb busy at the end");
			errors = errors + 1;
		end
		run_board = 1'b1;
		wait (board_done);
		errors = errors + board_errors;
		if (errors == 0)
			$display("PASS atg_su_sb");
		$finish;
	end

	initial begin
		#2000000;
		$display("FAIL atg_su_sb timeout");
		$finish;
	end
endmodule

/* Board-configuration test (NPHYS=4, NWARPS=2, WARP_W=1, NREGS=32, SHORT_LAT=18, FAST_REL=0). */
module atg_su_sb_board_chk (
	input wire clk,
	input wire start,
	output reg done,
	output reg [31:0] errors
);
`include "atg_su_uop.vh"
	localparam integer LAT = 18;
	localparam integer G   = 8;

	reg rst_n = 1'b0;
	reg sess_abort = 1'b0;
	reg u_valid = 1'b0;
	reg u_warp = 1'b0;
	reg [15:0] u_pc = 16'd0;
	reg [ATG_UOP_W-1:0] u_uop = {ATG_UOP_W{1'b0}};
	wire u_ready, i_valid, fb_valid, busy, fault;
	reg i_ready = 1'b1;
	wire i_warp, fb_warp, fault_warp;
	wire [15:0] i_pc, fault_pc;
	wire [ATG_UOP_W-1:0] i_uop;
	wire [2:0] i_sbe;
	reg x_end = 1'b0;
	wire [1:0] fb_kind;
	wire [1:0] wake, warp_ready;
	reg rel_valid = 1'b0;
	reg rel_warp = 1'b0;
	reg [2:0] rel_sbe = 3'd0, rel_cls = 3'd0;
	reg wb_stall = 1'b0;

	integer cyc = 0;
	integer last_issue_cyc = 0, last_xend_cyc = 0;

	atg_su_sb #(
		.NPHYS(4), .NWARPS(2), .WARP_W(1), .NREGS(32),
		.SB_ENTRIES(4), .SBE_W(2), .UOP_W(ATG_UOP_W),
		.SHORT_LAT(LAT), .BYPASS(0), .FAST_REL(0)
	) dut_board (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.u_valid(u_valid), .u_ready(u_ready), .u_warp(u_warp),
		.u_pc(u_pc), .u_uop(u_uop),
		.i_valid(i_valid), .i_ready(i_ready), .i_warp(i_warp),
		.i_pc(i_pc), .i_uop(i_uop), .i_sbe(i_sbe), .x_end(x_end),
		.fb_valid(fb_valid), .fb_warp(fb_warp), .fb_kind(fb_kind),
		.wake(wake), .rel_valid(rel_valid), .rel_warp(rel_warp),
		.rel_sbe(rel_sbe), .rel_cls(rel_cls), .wb_stall(wb_stall),
		.busy(busy), .fault(fault), .fault_pc(fault_pc), .fault_warp(fault_warp),
		.warp_ready(warp_ready)
	);

	reg [31:0] xq [0:63];
	integer xh = 0, xt = 0;
	always @(posedge clk) begin
		if (!rst_n || sess_abort) begin
			xh <= 0;
			xt <= 0;
		end else begin
			cyc <= cyc + 1;
			if (i_valid && i_ready) begin
				xq[xt % 64] <= cyc + G + 1;
				xt <= xt + 1;
				last_issue_cyc <= cyc;
			end
		end
	end
	always @(negedge clk) begin
		if (!rst_n || sess_abort) begin
			x_end = 1'b0;
		end else begin
			x_end = (xh != xt) && (xq[xh % 64] <= cyc);
			if (x_end) begin
				xh = xh + 1;
				last_xend_cyc = cyc;
			end
		end
	end

	function [ATG_UOP_W-1:0] mk;
		input [3:0] unit;
		input [7:0] op;
		input [2:0] cls;
		input [6:0] rd, rs1, rs2;
		input wrd, u1, u2;
		input [2:0] ndst;
		reg [ATG_UOP_W-1:0] u;
		begin
			u = 0;
			u[ATG_UOP_UNIT +: 4] = unit;
			u[ATG_UOP_OP +: 8] = op;
			u[ATG_UOP_CLS +: 3] = cls;
			u[ATG_UOP_RD +: 7] = rd;
			u[ATG_UOP_RS1 +: 7] = rs1;
			u[ATG_UOP_RS2 +: 7] = rs2;
			u[ATG_UOP_WRD] = wrd;
			u[ATG_UOP_USE1] = u1;
			u[ATG_UOP_USE2] = u2;
			u[ATG_UOP_NDST +: 3] = ndst;
			mk = u;
		end
	endfunction

	function [ATG_UOP_W-1:0] alu;
		input [6:0] rd, rs1, rs2;
		alu = mk(ATG_UNIT_ALU, 0, ATG_CLS_A, rd, rs1, rs2, 1, 1, 1, 1);
	endfunction
	function [ATG_UOP_W-1:0] lw;
		input [6:0] rd, rs1;
		lw = mk(ATG_UNIT_LSU, ATG_LSU_LW, ATG_CLS_M, rd, rs1, 0, 1, 1, 0, 1);
	endfunction
	function [ATG_UOP_W-1:0] sw;
		input [6:0] rs1, rs2;
		sw = mk(ATG_UNIT_LSU, ATG_LSU_SW, ATG_CLS_M, 0, rs1, rs2, 0, 1, 1, 0);
	endfunction
	function [ATG_UOP_W-1:0] sd64;
		input [6:0] rs1, rs2;
		sd64 = mk(ATG_UNIT_LSU, ATG_LSU_SD64, ATG_CLS_M, 0, rs1, rs2, 0, 1, 1, 0);
	endfunction
	function [ATG_UOP_W-1:0] ld64;
		input [6:0] rd, rs1;
		ld64 = mk(ATG_UNIT_LSU, ATG_LSU_LD64, ATG_CLS_M, rd, rs1, 0, 1, 1, 0, 2);
	endfunction

	integer res;
	reg [2:0] sbe;
	task send;
		input w;
		input [15:0] pc;
		input [ATG_UOP_W-1:0] u;
		begin
			@(negedge clk);
			u_valid = 1'b1;
			u_warp = w;
			u_pc = pc;
			u_uop = u;
			#1;
			while (!u_ready) begin
				@(negedge clk);
				#1;
			end
			sbe = i_sbe;
			if (!fb_valid || fb_warp !== w)
				res = -1;
			else if (fb_kind == 2'd2)
				res = 2;
			else if (!i_valid)
				res = 3;
			else
				res = fb_kind;
			@(negedge clk);
			u_valid = 1'b0;
		end
	endtask

	task do_rel;
		input w;
		input [2:0] e;
		input [2:0] c;
		begin
			@(negedge clk);
			rel_valid = 1'b1;
			rel_warp = w;
			rel_sbe = e;
			rel_cls = c;
			#1;
			if (wake[w] !== 1'b1) begin
				$display("FAIL atg_su_sb.board wake %b w=%0d", wake, w);
				errors = errors + 1;
			end
			@(negedge clk);
			rel_valid = 1'b0;
		end
	endtask

	task chk;
		input integer want;
		input [8*24-1:0] what;
		begin
			if (res != want) begin
				$display("FAIL atg_su_sb.board.%0s: result %0d want %0d", what, res, want);
				errors = errors + 1;
			end
		end
	endtask

	reg [ATG_UOP_W-1:0] tmp_u;
	reg [2:0] e0, e1, ents [0:3];
	integer k, t_w, t_x;
	initial begin
		done = 1'b0;
		errors = 32'd0;
		wait (start);
		repeat (3) @(negedge clk);
		rst_n = 1'b1;

		/* Long RAW/WAW across all 8 sources + wide2/wide4 + special regs */
		send(0, 1, lw(7'd15, 7'd1)); chk(0, "lw r15"); e0 = sbe;
		send(0, 2, alu(7'd6, 7'd15, 7'd1)); chk(2, "raw rs1");
		send(0, 3, alu(7'd6, 7'd1, 7'd15)); chk(2, "raw rs2");
		send(0, 4, sd64(7'd1, 7'd14)); chk(2, "raw src8 rs2+1");
		send(0, 5, sd64(7'd1, 7'd13)); chk(0, "no raw src8");
		do_rel(0, 3'b111, ATG_CLS_M);
		/* tex_rmode src6 (r_tex) and src7 (r_samp) */
		tmp_u = mk(ATG_UNIT_TEX, 8'd0, ATG_CLS_T, 7'd20, 7'd1, 7'd2, 1, 1, 1, 4);
		tmp_u[ATG_UOP_SUB + 4] = 1'b1;
		tmp_u[ATG_UOP_SUB +: 4] = 4'd15;
		tmp_u[ATG_UOP_TEX_HI +: 2] = 2'd0;
		tmp_u[ATG_UOP_SAMP_SLOT +: 6] = 6'd3;
		send(0, 6, tmp_u); chk(2, "raw src6 r_tex");
		tmp_u[ATG_UOP_SUB +: 4] = 4'd2;
		tmp_u[ATG_UOP_SAMP_SLOT +: 6] = 6'd15;
		send(0, 7, tmp_u); chk(2, "raw src7 r_samp");
		tmp_u[ATG_UOP_SAMP_SLOT +: 6] = 6'd3;
		send(0, 8, tmp_u); chk(0, "tex_rmode ok"); e1 = sbe;
		/* wide4 r20..r23 hazard checks */
		send(0, 9, alu(7'd23, 7'd1, 7'd2)); chk(2, "waw r23");
		send(0, 10, ld64(7'd19, 7'd1)); chk(2, "waw wide2 overlap");
		send(0, 11, alu(7'd63, 7'd64, 7'd65)); chk(0, "special no hz");
		send(1, 12, alu(7'd20, 7'd15, 7'd23)); chk(0, "other warp ok");
		/* texl.3.c src5 (rs3+1 = r22) and pair src4 (rs1+1 = r21) */
		tmp_u = mk(ATG_UNIT_TEX, ATG_TEX_TEXL | 8'd4, ATG_CLS_T, 7'd4, 7'd1, 7'd2, 1, 1, 1, 4);
		tmp_u[ATG_UOP_USE3] = 1'b1; tmp_u[ATG_UOP_RS3 +: 7] = 7'd21; tmp_u[ATG_UOP_THREE] = 1'b1;
		send(0, 13, tmp_u); chk(2, "raw src5 rs3+1");
		tmp_u[ATG_UOP_THREE] = 1'b0; tmp_u[ATG_UOP_PAIR] = 1'b1; tmp_u[ATG_UOP_RS1 +: 7] = 7'd20;
		send(0, 14, tmp_u); chk(2, "raw src4 rs1+1");
		do_rel(0, e0, ATG_CLS_M);
		do_rel(0, e1, ATG_CLS_T);
		send(0, 15, alu(7'd23, 7'd15, 7'd22)); chk(0, "after rel ok");

		/* Full entries & reuse on warp 1 */
		for (k = 0; k < 4; k = k + 1) begin
			send(1, 20 + k, ld64(7'd0 + 2 * k, 7'd30)); chk(0, "full ld64");
			ents[k] = sbe;
		end
		send(1, 24, lw(7'd28, 7'd30)); chk(2, "full 5th");
		do_rel(1, ents[1], ATG_CLS_M);
		send(1, 25, lw(7'd28, 7'd30)); chk(0, "reuse slot");
		if (sbe !== ents[1]) begin
			$display("FAIL atg_su_sb.board reuse %0d want %0d", sbe, ents[1]);
			errors = errors + 1;
		end
		for (k = 0; k < 4; k = k + 1)
			do_rel(1, k[2:0], ATG_CLS_M);

		/* Short interlock exact timing: reader window (sm=0..9) + long-writer tail (sm=10..18) */
		repeat (25) @(negedge clk);
		send(0, 40, alu(7'd31, 7'd1, 7'd2)); chk(0, "short w r31");
		t_w = last_issue_cyc;
		/* Independent on warp 1 issues immediately */
		send(1, 41, alu(7'd31, 7'd1, 7'd2)); chk(0, "short w1 indep");
		/* Reader on warp 0 must wait until reader window finishes */
		send(0, 42, alu(7'd5, 7'd31, 7'd2)); chk(0, "short reader");
		if (last_issue_cyc < t_w + G + 1 + LAT + 1 - G) begin
			$display("FAIL atg_su_sb.board short reader too early: %0d vs %0d", last_issue_cyc, t_w);
			errors = errors + 1;
		end

		/* Back-to-back double write to r10 + long writer tail WAW */
		repeat (25) @(negedge clk);
		send(0, 50, alu(7'd10, 7'd1, 7'd2)); chk(0, "short dbl 1");
		send(0, 51, alu(7'd10, 7'd3, 7'd4)); chk(0, "short dbl 2");
		t_w = last_issue_cyc;
		send(0, 52, ld64(7'd9, 7'd1)); chk(0, "long tail waw");
		t_x = last_xend_cyc;
		if (last_issue_cyc < t_w + G + 1 + LAT) begin
			$display("FAIL atg_su_sb.board long tail too early: %0d vs %0d (xend %0d)", last_issue_cyc, t_w, t_x);
			errors = errors + 1;
		end
		do_rel(0, sbe, ATG_CLS_M);

		/* sess_abort + ILL fault */
		tmp_u = {ATG_UOP_W{1'b0}};
		tmp_u[ATG_UOP_ILL] = 1'b1;
		send(1, 16'hBEEF, tmp_u); chk(3, "ill consumed");
		@(negedge clk);
		sess_abort = 1'b1;
		@(negedge clk);
		sess_abort = 1'b0;
		repeat (4) @(negedge clk);
		if (busy) begin
			$display("FAIL atg_su_sb.board busy after abort");
			errors = errors + 1;
		end

		/* Randomized stress loop (exercises pipeline rel/wake, full f queue, all 8 sources, wait/fence/end) */
		begin : g_fuzz
			integer fseed, fi, fkind, fw, f_e_v [0:7], f_e_c [0:7], slot_i;
			reg [4:0] frd, frs1, frs2, frs3, ftx, fsmp;
			fseed = 32'h13579BDF;
			for (slot_i = 0; slot_i < 8; slot_i = slot_i + 1) begin
				f_e_v[slot_i] = 0;
				f_e_c[slot_i] = 0;
			end
			for (fi = 0; fi < 400; fi = fi + 1) begin
				fw   = $unsigned($random(fseed)) & 1;
				fkind = $unsigned($random(fseed)) % 12;
				frd  = $unsigned($random(fseed)) % 28;
				frs1 = $unsigned($random(fseed)) % 31;
				frs2 = $unsigned($random(fseed)) % 31;
				frs3 = $unsigned($random(fseed)) % 31;
				ftx  = $unsigned($random(fseed)) % 32;
				fsmp = $unsigned($random(fseed)) % 32;
				case (fkind)
				0, 1, 2: tmp_u = alu({2'd0, frd}, {2'd0, frs1}, {2'd0, frs2});
				3: tmp_u = mk(ATG_UNIT_FPU, 8'd0, ATG_CLS_F, {2'd0, frd}, {2'd0, frs1}, {2'd0, frs2}, 1, 1, 1, 1);
				4: tmp_u = lw({2'd0, frd}, {2'd0, frs1});
				5: tmp_u = ld64({2'd0, frd}, {2'd0, frs1});
				6: tmp_u = sd64({2'd0, frs1}, {2'd0, frs2});
				7: begin
					tmp_u = mk(ATG_UNIT_TEX, ATG_TEX_TEXL | 8'd4, ATG_CLS_T, {2'd0, frd}, {2'd0, frs1}, {2'd0, frs2}, 1, 1, 1, 4);
					tmp_u[ATG_UOP_PAIR] = 1'b1; tmp_u[ATG_UOP_USE3] = 1'b1;
					tmp_u[ATG_UOP_RS3 +: 7] = {2'd0, frs3}; tmp_u[ATG_UOP_THREE] = 1'b1;
				end
				8: begin
					tmp_u = mk(ATG_UNIT_TEX, 8'd0, ATG_CLS_T, {2'd0, frd}, {2'd0, frs1}, {2'd0, frs2}, 1, 1, 1, 4);
					tmp_u[ATG_UOP_SUB + 4] = 1'b1;
					tmp_u[ATG_UOP_SUB +: 4] = ftx[3:0]; tmp_u[ATG_UOP_TEX_HI +: 2] = {1'b0, ftx[4]};
					tmp_u[ATG_UOP_SAMP_SLOT +: 6] = {1'b0, fsmp};
				end
				9: tmp_u = mk(ATG_UNIT_XU, 8'd0, ATG_CLS_X, {2'd0, frd}, {2'd0, frs1}, 7'd0, 1, 1, 0, 1);
				10: begin
					tmp_u = mk(ATG_UNIT_CTL, ATG_CTL_WAIT, ATG_CLS_A, 0, 0, 0, 0, 0, 0, 0);
					tmp_u[ATG_UOP_IMM +: 32] = {20'd0, 12'h012};
				end
				default: tmp_u = sw({2'd0, frs1}, {2'd0, frs2});
				endcase
				@(negedge clk);
				u_valid = 1'b1;
				u_warp  = fw[0];
				u_pc    = fi[15:0];
				u_uop   = tmp_u;
				wb_stall = (($unsigned($random(fseed)) & 7) == 0);
				i_ready  = (($unsigned($random(fseed)) & 7) != 0);
				#1;
				while (!u_ready) begin
					/* Randomly release an active long entry during pipeline/wait cycles */
					slot_i = $unsigned($random(fseed)) & 7;
					if (f_e_v[slot_i] && (($unsigned($random(fseed)) & 3) == 0)) begin
						rel_valid = 1'b1;
						rel_warp  = slot_i[2];
						rel_sbe   = {1'b0, slot_i[1:0]};
						rel_cls   = f_e_c[slot_i][2:0];
						f_e_v[slot_i] = 0;
					end else begin
						rel_valid = 1'b0;
					end
					@(negedge clk);
					wb_stall = (($unsigned($random(fseed)) & 7) == 0);
					i_ready  = (($unsigned($random(fseed)) & 7) != 0);
					#1;
				end
				rel_valid = 1'b0;
				if (i_valid && i_ready && (i_sbe != 3'b111)) begin
					f_e_v[fw * 4 + i_sbe[1:0]] = 1;
					f_e_c[fw * 4 + i_sbe[1:0]] = tmp_u[ATG_UOP_CLS +: 3];
				end else if (i_valid && i_ready && (tmp_u[ATG_UOP_CLS +: 3] == ATG_CLS_M)) begin
					/* Release store immediately next cycle so counter stays bounded */
					@(negedge clk);
					u_valid = 1'b0;
					rel_valid = 1'b1; rel_warp = fw[0]; rel_sbe = 3'b111; rel_cls = ATG_CLS_M;
					@(negedge clk);
					rel_valid = 1'b0;
				end
				@(negedge clk);
				u_valid = 1'b0;
				wb_stall = 1'b0;
				i_ready  = 1'b1;
			end
			for (slot_i = 0; slot_i < 8; slot_i = slot_i + 1) begin
				if (f_e_v[slot_i])
					do_rel(slot_i[2], {1'b0, slot_i[1:0]}, f_e_c[slot_i][2:0]);
			end
			repeat (30) @(negedge clk);
		end

		if (errors == 0)
			$display("PASS atg_su_sb.board");
		done = 1'b1;
	end
endmodule

`default_nettype wire
