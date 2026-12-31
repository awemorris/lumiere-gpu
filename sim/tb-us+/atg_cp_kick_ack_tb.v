/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_kick_ack_tb: Verifies kick / desc_bind ack handshake across
 * forward (F) and return (R) pipeline stage counts {0, 1, 2, 8}:
 *   - 0 busy drop between kick entry and unit completion
 *   - 0 lost kicks, 0 double kicks
 *   - Back-to-back 2 kicks: pend stays asserted until both acks return
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_kick_ack_case #(
	parameter integer F_STAGES = 0,
	parameter integer R_STAGES = 0,
	parameter integer USE_FIX = 1
) (
	input wire clk,
	input wire rst_n,
	input wire kick_in,
	output reg [7:0] unit_kicks,
	output wire cp_busy,
	output wire unit_busy_out
);
	/* Forward pipeline (F_STAGES) */
	wire kick_at_unit;
	generate
	if (F_STAGES == 0) begin : g_f0
		assign kick_at_unit = kick_in;
	end else if (F_STAGES == 1) begin : g_f1
		reg fwd_r;
		always @(posedge clk or negedge rst_n)
			if (!rst_n) fwd_r <= 1'b0; else fwd_r <= kick_in;
		assign kick_at_unit = fwd_r;
	end else begin : g_fn
		reg [F_STAGES-1:0] fwd_sr;
		always @(posedge clk or negedge rst_n)
			if (!rst_n) fwd_sr <= {F_STAGES{1'b0}}; else fwd_sr <= {fwd_sr[F_STAGES-2:0], kick_in};
		assign kick_at_unit = fwd_sr[F_STAGES-1];
	end
	endgenerate

	/* Unit model: busy for 3 cycles starting 1 cycle after kick_at_unit */
	reg [1:0] u_cnt;
	wire unit_busy = (u_cnt != 2'd0);
	reg ack_at_unit;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			u_cnt <= 2'd0;
			unit_kicks <= 8'd0;
			ack_at_unit <= 1'b0;
		end else begin
			ack_at_unit <= USE_FIX ? kick_at_unit : kick_in;
			if (kick_at_unit) begin
				u_cnt <= 2'd3;
				unit_kicks <= unit_kicks + 8'd1;
			end else if (u_cnt != 2'd0) begin
				u_cnt <= u_cnt - 2'd1;
			end
		end
	end
	assign unit_busy_out = unit_busy;

	/* Return pipeline (R_STAGES) carrying {ack, busy} in the same bundle */
	wire ack_cp, busy_cp;
	generate
	if (R_STAGES == 0) begin : g_r0
		assign ack_cp  = ack_at_unit;
		assign busy_cp = unit_busy;
	end else if (R_STAGES == 1) begin : g_r1
		reg ret_ack_r, ret_busy_r;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin ret_ack_r <= 1'b0; ret_busy_r <= 1'b0; end
			else begin ret_ack_r <= ack_at_unit; ret_busy_r <= unit_busy; end
		end
		assign ack_cp  = ret_ack_r;
		assign busy_cp = ret_busy_r;
	end else begin : g_rn
		reg [R_STAGES-1:0] ret_ack_sr, ret_busy_sr;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				ret_ack_sr  <= {R_STAGES{1'b0}};
				ret_busy_sr <= {R_STAGES{1'b0}};
			end else begin
				ret_ack_sr  <= {ret_ack_sr[R_STAGES-2:0], ack_at_unit};
				ret_busy_sr <= {ret_busy_sr[R_STAGES-2:0], unit_busy};
			end
		end
		assign ack_cp  = ret_ack_sr[R_STAGES-1];
		assign busy_cp = ret_busy_sr[R_STAGES-1];
	end
	endgenerate

	/* Sender pend tracking: 1-bit (broken) vs 2-bit counter (fixed) */
	reg [1:0] pend_cnt;
	reg       pend_1b;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pend_cnt <= 2'd0;
			pend_1b  <= 1'b0;
		end else begin
			if (kick_in && !ack_cp)
				pend_cnt <= pend_cnt + 2'd1;
			else if (!kick_in && ack_cp && (pend_cnt != 2'd0))
				pend_cnt <= pend_cnt - 2'd1;

			if (kick_in)
				pend_1b <= 1'b1;
			else if (ack_cp)
				pend_1b <= 1'b0;
		end
	end
	assign cp_busy = busy_cp || (USE_FIX ? (pend_cnt != 2'd0) : pend_1b);
endmodule

module atg_cp_kick_ack_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	localparam integer NCASE = 16;
	reg kick_drv = 1'b0;
	wire [7:0] u_kicks_fix [0:NCASE-1];
	wire [7:0] u_kicks_bug [0:NCASE-1];
	wire [NCASE-1:0] cp_busy_fix, cp_busy_bug;
	wire [NCASE-1:0] u_busy_fix, u_busy_bug;

	function integer stage_val;
		input integer idx;
		case (idx)
		0: stage_val = 0;
		1: stage_val = 1;
		2: stage_val = 2;
		default: stage_val = 8;
		endcase
	endfunction

	genvar gi, gj;
	generate
	for (gi = 0; gi < 4; gi = gi + 1) begin : g_f
		for (gj = 0; gj < 4; gj = gj + 1) begin : g_r
			localparam integer CID = gi * 4 + gj;
			localparam integer FS = (gi == 0) ? 0 : ((gi == 1) ? 1 : ((gi == 2) ? 2 : 8));
			localparam integer RS = (gj == 0) ? 0 : ((gj == 1) ? 1 : ((gj == 2) ? 2 : 8));
			atg_cp_kick_ack_case #(.F_STAGES(FS), .R_STAGES(RS), .USE_FIX(1)) u_fix (
				.clk(clk), .rst_n(rst_n), .kick_in(kick_drv),
				.unit_kicks(u_kicks_fix[CID]), .cp_busy(cp_busy_fix[CID]), .unit_busy_out(u_busy_fix[CID])
			);
			atg_cp_kick_ack_case #(.F_STAGES(FS), .R_STAGES(RS), .USE_FIX(0)) u_bug (
				.clk(clk), .rst_n(rst_n), .kick_in(kick_drv),
				.unit_kicks(u_kicks_bug[CID]), .cp_busy(cp_busy_bug[CID]), .unit_busy_out(u_busy_bug[CID])
			);
		end
	end
	endgenerate

	integer i, c, errors, bug_drops;
	reg [NCASE-1:0] seen_busy_drop_fix, seen_busy_drop_bug;
	reg prev_busy_fix [0:NCASE-1];
	reg prev_busy_bug [0:NCASE-1];

	task run_kick_seq;
		input integer gap; /* 0 = single kick; >0 = 2nd kick after gap cycles */
		integer cy;
		begin
			seen_busy_drop_fix = {NCASE{1'b0}};
			seen_busy_drop_bug = {NCASE{1'b0}};
			for (i = 0; i < NCASE; i = i + 1) begin
				prev_busy_fix[i] = 1'b0;
				prev_busy_bug[i] = 1'b0;
			end
			for (cy = 0; cy < 32; cy = cy + 1) begin
				@(negedge clk);
				kick_drv = (cy == 0) || (gap > 0 && cy == gap);
				@(posedge clk);
				#1;
				for (i = 0; i < NCASE; i = i + 1) begin
					if (cy > 0 && !cp_busy_fix[i] && u_busy_fix[i])
						seen_busy_drop_fix[i] = 1'b1;
					if (cy > 0 && !cp_busy_bug[i] && u_busy_bug[i])
						seen_busy_drop_bug[i] = 1'b1;
					/* Check no 0-gap after kick while unit is still starting or running */
					if (cy >= 1 && cy <= 2 && !cp_busy_fix[i])
						seen_busy_drop_fix[i] = 1'b1;
					if (cy >= 1 && cy <= 2 && !cp_busy_bug[i])
						seen_busy_drop_bug[i] = 1'b1;
					prev_busy_fix[i] = cp_busy_fix[i];
					prev_busy_bug[i] = cp_busy_bug[i];
				end
			end
		end
	endtask

	initial begin
		errors = 0;
		bug_drops = 0;
		rst_n = 1'b0;
		repeat (4) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		/* 1. Single kick across all 16 (F, R) combinations */
		run_kick_seq(0);
		for (i = 0; i < NCASE; i = i + 1) begin
			if (seen_busy_drop_fix[i]) begin
				$display("FAIL fix single kick drop case %0d", i);
				errors = errors + 1;
			end
			if (u_kicks_fix[i] !== 8'd1) begin
				$display("FAIL fix single kick count case %0d: %0d", i, u_kicks_fix[i]);
				errors = errors + 1;
			end
			if (seen_busy_drop_bug[i])
				bug_drops = bug_drops + 1;
		end
		$display("INFO buggy baseline drops on single kick: %0d / %0d cases (expected > 0)", bug_drops, NCASE);
		if (bug_drops == 0) begin
			$display("FAIL expected buggy baseline to drop busy");
			errors = errors + 1;
		end

		/* 2. Back-to-back 2 kicks (gap=2) across all 16 (F, R) combinations */
		run_kick_seq(2);
		for (i = 0; i < NCASE; i = i + 1) begin
			if (seen_busy_drop_fix[i]) begin
				$display("FAIL fix b2b kick drop case %0d", i);
				errors = errors + 1;
			end
			if (u_kicks_fix[i] !== 8'd3) begin
				$display("FAIL fix b2b kick count case %0d: %0d", i, u_kicks_fix[i]);
				errors = errors + 1;
			end
		end

		if (errors == 0)
			$display("PASS atg_cp_kick_ack");
		else
			$display("FAIL atg_cp_kick_ack (%0d errors)", errors);
		$finish;
	end
endmodule
