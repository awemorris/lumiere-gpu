/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_exec_tb: EXEC, KILLED and warp control (NPHYS 8, 4 groups).  The
 * TB drives the groups of each instruction as atg_su_opd does (x_mask
 * from q_exec).  branch: the six branches on random Booleans and random
 * EXEC (also EXEC = 0) against a reference, target pc + offset or pc + 1;
 * exec: exec.set/and/or and kill update the masks, exec.save writes each
 * lane's EXEC bit as a Boolean to all lanes SHORT_LAT cycles later;
 * endbar: end and bar give wc_op 1 and 2.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_exec_tb;
`include "atg_su_uop.vh"
	localparam NPHYS = 8;
	localparam G = 4;
	localparam DW = NPHYS * 32;
	localparam LAT = 6;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg x_valid = 0, x_last = 0;
	reg [1:0] x_warp = 0, x_grp = 0;
	reg [15:0] x_pc = 0;
	reg [ATG_UOP_W-1:0] x_uop = 0;
	reg [DW-1:0] x_a = 0;
	reg [2*NPHYS-1:0] x_mask = 0;
	wire x_ready, s_valid, wc_valid;
	wire [1:0] s_warp, s_grp, wc_warp, wc_op;
	wire [6:0] s_rd;
	wire [DW-1:0] s_data;
	wire [NPHYS-1:0] s_lanes;
	wire [15:0] wc_pc;
	reg [1:0] q_warp = 0;
	wire [31:0] q_exec, q_killed;
	reg init_valid = 0;
	reg [1:0] init_warp = 0;
	reg [31:0] init_mask = 0;
	integer seed = 1;
	integer errors = 0, ec, i, g, l;

	always #5 clk = !clk;

	atg_su_exec #(.NPHYS(NPHYS), .SHORT_LAT(LAT)) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .x_valid(x_valid), .x_warp(x_warp), .x_grp(x_grp),
		.x_last(x_last), .x_sbe(3'd7), .x_pc(x_pc), .x_uop(x_uop), .x_a(x_a),
		.x_b({DW{1'b0}}), .x_c({DW{1'b0}}), .x_mask(x_mask), .x_info(32'd0),
		.x_ready(x_ready), .s_valid(s_valid), .s_warp(s_warp), .s_grp(s_grp), .s_rd(s_rd),
		.s_data(s_data), .s_lanes(s_lanes), .wc_valid(wc_valid), .wc_warp(wc_warp),
		.wc_op(wc_op), .wc_pc(wc_pc), .q_warp(q_warp), .q_exec(q_exec),
		.q_killed(q_killed), .exec_last_grp(), .exec_pend(), .init_valid(init_valid), .init_warp(init_warp),
		.init_mask(init_mask), .fl_init_valid(1'b0), .fl_init_warp(2'd0), .fl_init_mask(32'd0)
	);

	/* Board shape: NPHYS 4, NWARPS 2, WARP_W 2, GRP_W 3, SHORT_LAT 9. */
	localparam NPHYS_B = 4;
	localparam G_B = 8;
	localparam DW_B = NPHYS_B * 32;
	localparam LAT_B = 9;
	reg bx_valid = 0, bx_last = 0;
	reg [1:0] bx_warp = 0;
	reg [2:0] bx_grp = 0;
	reg [15:0] bx_pc = 0;
	reg [ATG_UOP_W-1:0] bx_uop = 0;
	reg [DW_B-1:0] bx_a = 0;
	reg [2*NPHYS_B-1:0] bx_mask = 0;
	wire bx_ready, bs_valid, bwc_valid;
	wire [7:0] bs_valid_rep;
	wire [1:0] bs_warp, bwc_warp, bwc_op;
	wire [2:0] bs_grp;
	wire [6:0] bs_rd;
	wire [DW_B-1:0] bs_data;
	wire [NPHYS_B-1:0] bs_lanes;
	wire [15:0] bwc_pc;
	reg [1:0] bq_warp = 0;
	wire [31:0] bq_exec, bq_killed;
	reg binit_valid = 0;
	reg [1:0] binit_warp = 0;
	reg [31:0] binit_mask = 0;

	atg_su_exec #(.NPHYS(NPHYS_B), .NWARPS(2), .WARP_W(2), .GRP_W(3), .SHORT_LAT(LAT_B)) dut_board (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .x_valid(bx_valid), .x_warp(bx_warp), .x_grp(bx_grp),
		.x_last(bx_last), .x_sbe(3'd7), .x_pc(bx_pc), .x_uop(bx_uop), .x_a(bx_a),
		.x_b({DW_B{1'b0}}), .x_c({DW_B{1'b0}}), .x_mask(bx_mask), .x_info(32'd0),
		.x_ready(bx_ready), .s_valid(bs_valid), .s_valid_rep(bs_valid_rep), .s_warp(bs_warp),
		.s_grp(bs_grp), .s_rd(bs_rd), .s_data(bs_data), .s_lanes(bs_lanes),
		.wc_valid(bwc_valid), .wc_warp(bwc_warp), .wc_op(bwc_op), .wc_pc(bwc_pc),
		.q_warp(bq_warp), .q_exec(bq_exec), .q_killed(bq_killed),
		.exec_last_grp(), .exec_pend(), .init_valid(binit_valid), .init_warp(binit_warp),
		.init_mask(binit_mask), .fl_init_valid(1'b0), .fl_init_warp(2'd0), .fl_init_mask(32'd0)
	);

	task binit;
		input [1:0] w;
		input [31:0] m;
		begin
			@(negedge clk);
			binit_valid = 1'b1;
			binit_warp = w;
			binit_mask = m;
			@(negedge clk);
			binit_valid = 1'b0;
		end
	endtask

	integer bg, bl, bg_c, bl_c;
	task brun;
		input [1:0] w;
		input [7:0] op_i;
		input [31:0] bv;
		input [15:0] pc_i;
		input [31:0] imm_i;
		begin
			bq_warp = w;
			for (bg = 0; bg < G_B; bg = bg + 1) begin
				@(negedge clk);
				bx_valid = 1'b1;
				bx_warp = w;
				bx_grp = bg[2:0];
				bx_last = (bg == G_B - 1);
				bx_pc = pc_i;
				bx_uop = 0;
				bx_uop[ATG_UOP_UNIT +: 4] = ATG_UNIT_EXEC;
				bx_uop[ATG_UOP_OP +: 8] = op_i;
				bx_uop[ATG_UOP_IMM +: 32] = imm_i;
				bx_uop[ATG_UOP_RD +: 7] = 7'd11;
				bx_uop[ATG_UOP_WRD] = (op_i == ATG_EXEC_SAVE);
				#1;
				bx_mask = {NPHYS_B{1'b0}} | (bq_exec >> (bg * NPHYS_B));
				for (bl = 0; bl < NPHYS_B; bl = bl + 1)
					bx_a[bl*32 +: 32] = bv[bg * NPHYS_B + bl] ? $random(seed) | 1 : 32'd0;
			end
			@(negedge clk);
			bx_valid = 1'b0;
		end
	endtask

	task fail;
		input [8*40-1:0] what;
		begin
			$display("FAIL atg_su_exec.%0s", what);
			errors = errors + 1;
		end
	endtask

	task init;
		input [1:0] w;
		input [31:0] m;
		begin
			@(negedge clk);
			init_valid = 1'b1;
			init_warp = w;
			init_mask = m;
			@(negedge clk);
			init_valid = 1'b0;
		end
	endtask

	/* Run one instruction of warp w with rs1 = the Booleans in b (per lane). */
	task run;
		input [1:0] w;
		input [7:0] op;
		input [31:0] b;
		input [15:0] pc;
		input [31:0] imm;
		begin
			q_warp = w;
			for (g = 0; g < G; g = g + 1) begin
				@(negedge clk);
				x_valid = 1'b1;
				x_warp = w;
				x_grp = g;
				x_last = g == G - 1;
				x_pc = pc;
				x_uop = 0;
				x_uop[ATG_UOP_UNIT +: 4] = ATG_UNIT_EXEC;
				x_uop[ATG_UOP_OP +: 8] = op;
				x_uop[ATG_UOP_IMM +: 32] = imm;
				x_uop[ATG_UOP_RD +: 7] = 7'd9;
				x_uop[ATG_UOP_WRD] = op == ATG_EXEC_SAVE;
				#1;
				x_mask = {NPHYS{1'b0}} | (q_exec >> (g * NPHYS));
				for (l = 0; l < NPHYS; l = l + 1)
					x_a[l*32 +: 32] = b[g * NPHYS + l] ? $random(seed) | 1 : 32'd0;
			end
			@(negedge clk);
			x_valid = 1'b0;
		end
	endtask

	reg [31:0] e, b;
	reg [7:0] op;
	reg tk;
	reg [15:0] want_pc;
	initial begin
		repeat (2) @(negedge clk);
		rst_n = 1'b1;
		/* branch */
		ec = errors;
		for (i = 0; i < 300; i = i + 1) begin
			e = ($random(seed) & 7) == 0 ? 32'd0 : $random(seed);
			b = ($random(seed) & 3) == 0 ? e : ($random(seed) & 3) == 0 ? 32'd0 : $random(seed);
			op = $unsigned($random(seed)) % 6;
			init(i % 4, e);
			case (op)
			ATG_EXEC_BANY: tk = (b & e) != 0;
			ATG_EXEC_BNONE: tk = (b & e) == 0;
			ATG_EXEC_BALL: tk = (~b & e) == 0;
			ATG_EXEC_J: tk = 1;
			ATG_EXEC_BEXNZ: tk = e != 0;
			default: tk = e == 0;
			endcase
			want_pc = tk ? 16'd100 - 16'd7 : 16'd101;
			run(i % 4, op, b, 16'd100, -32'sd7);
			repeat (2) @(negedge clk);
			#1;
			if (!wc_valid || wc_warp !== i % 4 || wc_op !== 2'd0 || wc_pc !== want_pc)
				fail("branch");
			@(negedge clk);
			#1;
			if (wc_valid)
				fail("branch pulse");
		end
		if (errors == ec)
			$display("PASS atg_su_exec.branch");
		/* exec */
		ec = errors;
		init(1, 32'hFFFF0000);
		run(1, ATG_EXEC_AND, 32'h0F0F0F0F, 0, 0);
		q_warp = 1;
		repeat (2) @(negedge clk);
		#1;
		if (q_exec !== 32'h0F0F0000)
			fail("exec.and");
		run(1, ATG_EXEC_OR, 32'h000000F0, 0, 0);
		repeat (2) @(negedge clk);
		#1;
		if (q_exec !== 32'h0F0F00F0)
			fail("exec.or");
		run(1, ATG_EXEC_KILL, 32'hFFFF00FF, 0, 0);
		repeat (2) @(negedge clk);
		#1;
		if (q_killed !== 32'h0F0F00F0)
			fail("kill");
		run(1, ATG_EXEC_KILL, 32'h00000100, 0, 0);
		repeat (2) @(negedge clk);
		#1;
		if (q_killed !== 32'h0F0F00F0)
			fail("kill outside EXEC");
		/* exec.save: groups come back SHORT_LAT cycles after each x_valid. */
		fork
			run(1, ATG_EXEC_SAVE, 0, 0, 0);
			begin
				repeat (LAT + 1) @(negedge clk);
				for (g = 0; g < G; g = g + 1) begin
					#1;
					if (!s_valid || s_grp !== g || s_rd !== 7'd9 || s_lanes !== 8'hFF)
						fail("exec.save result");
					for (l = 0; l < NPHYS; l = l + 1)
						if (s_data[l*32 +: 32] !== (q_exec[g * NPHYS + l] ? 32'hFFFFFFFF : 0))
							fail("exec.save data");
					@(negedge clk);
				end
			end
		join
		run(1, ATG_EXEC_SET, 32'h12345678, 0, 0);
		repeat (2) @(negedge clk);
		#1;
		if (q_exec !== 32'h12345678 || q_killed !== 32'h0F0F00F0)
			fail("exec.set");
		init(1, 32'hFFFFFFFF);
		#1;
		if (q_killed !== 0)
			fail("init clears KILLED");
		if (errors == ec)
			$display("PASS atg_su_exec.exec");
		/* endbar */
		ec = errors;
		run(2, ATG_EXEC_BAR, 0, 16'd40, 0);
		repeat (2) @(negedge clk);
		#1;
		if (!wc_valid || wc_op !== 2'd2 || wc_pc !== 16'd41 || wc_warp !== 2'd2)
			fail("bar");
		run(3, ATG_EXEC_END, 0, 16'd50, 0);
		repeat (2) @(negedge clk);
		#1;
		if (!wc_valid || wc_op !== 2'd1 || wc_warp !== 2'd3)
			fail("end");
		if (errors == ec)
			$display("PASS atg_su_exec.endbar");
		/* board shape: NPHYS=4, NWARPS=2, GRP_W=3, SHORT_LAT=9 */
		ec = errors;
		for (i = 0; i < 60; i = i + 1) begin
			e = ($random(seed) & 7) == 0 ? 32'd0 : $random(seed);
			b = ($random(seed) & 3) == 0 ? e : ($random(seed) & 3) == 0 ? 32'd0 : $random(seed);
			op = $unsigned($random(seed)) % 6;
			binit({1'b0, i[0]}, e);
			case (op)
			ATG_EXEC_BANY: tk = (b & e) != 0;
			ATG_EXEC_BNONE: tk = (b & e) == 0;
			ATG_EXEC_BALL: tk = (~b & e) == 0;
			ATG_EXEC_J: tk = 1;
			ATG_EXEC_BEXNZ: tk = e != 0;
			default: tk = e == 0;
			endcase
			want_pc = tk ? 16'd200 - 16'd5 : 16'd201;
			brun({1'b0, i[0]}, op, b, 16'd200, -32'sd5);
			repeat (2) @(negedge clk);
			#1;
			if (!bwc_valid || bwc_warp !== {1'b0, i[0]} || bwc_op !== 2'd0 || bwc_pc !== want_pc)
				fail("board.branch");
		end
		binit(2'd1, 32'hA5A5_5A5A);
		brun(2'd1, ATG_EXEC_AND, 32'h0F0F_FFFF, 0, 0);
		bq_warp = 2'd1;
		repeat (2) @(negedge clk);
		#1;
		if (bq_exec !== 32'h0505_5A5A) fail("board.and");
		brun(2'd1, ATG_EXEC_KILL, 32'hFF00_00FF, 0, 0);
		repeat (2) @(negedge clk);
		#1;
		if (bq_killed !== 32'h0500_005A) fail("board.kill");
		fork
			brun(2'd1, ATG_EXEC_SAVE, 0, 0, 0);
			begin
				repeat (LAT_B + 1) @(negedge clk);
				for (bg_c = 0; bg_c < G_B; bg_c = bg_c + 1) begin
					#1;
					if (!bs_valid || bs_valid_rep !== 8'hFF || bs_grp !== bg_c[2:0] ||
					    bs_rd !== 7'd11 || bs_lanes !== 4'hF)
						fail("board.save result");
					for (bl_c = 0; bl_c < NPHYS_B; bl_c = bl_c + 1)
						if (bs_data[bl_c*32 +: 32] !== (bq_exec[bg_c * NPHYS_B + bl_c] ? 32'hFFFFFFFF : 0))
							fail("board.save data");
					@(negedge clk);
				end
			end
		join
		if (errors == ec)
			$display("PASS atg_su_exec.board");
		if (errors == 0)
			$display("PASS atg_su_exec");
		$finish;
	end

	initial begin
		#2000000;
		$display("FAIL atg_su_exec timeout");
		$finish;
	end
endmodule

`default_nettype wire
