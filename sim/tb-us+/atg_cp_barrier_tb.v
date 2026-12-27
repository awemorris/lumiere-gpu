/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_barrier_tb: verifies CMD_BARRIER (0x31) payload word 2 latching
 * (pre_r, bar_inv_r, bar_inval_desc_r, bar_flush_l2_r) across all valid
 * flags[7:0] and src_stage_mask bits (0..8, 10, 0x5FF), plus fault on
 * reserved src_stage_mask bit 9 (0x200).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_barrier_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg n_valid = 1'b0;
	wire n_ready;
	reg [31:0] n_data = 32'd0;
	reg [8:0] busy_in = 9'd0;
	wire [3:0] seq_st;
	wire busy, cmd_active, fault, desc_inval;
	wire [3:0] inv, fault_kind;
	wire [31:0] fault_addr;
	wire [7:0] fault_tag;
	wire [9:0] caps_r_idx;
	wire [31:0] caps_r_data;

	atg_cp_caps u_caps (
		.clk(clk), .rst_n(rst_n),
		.fmt_idx(8'd0),
		.r_idx(caps_r_idx),
		.r_data(caps_r_data)
	);

	atg_cp_seq #(.UNITS(8'hFF), .HAS_VSYNC(1), .HAS_DISP(1)) dut (
		.clk(clk), .rst_n(rst_n), .cli_fault_pending(1'b0),
		.fw_side(7'd0), .u_fw(), .u_side(), .u_req(), .u_ok(1'b1), .u_active(1'b1),
		.caps_r_idx(caps_r_idx), .caps_r_data(caps_r_data), .caps_fw_stall(1'b0),
		.n_valid(n_valid), .n_ready(n_ready), .n_data(n_data),
		.fw_valid(1'b0), .fw_ready(), .fw_data(32'd0),
		.fw_active(1'b0), .halt(1'b0), .seq_abort(1'b0),
		.uop_we(), .uop_idx(), .uop_wdata(),
		.kick(), .kick_code(), .inv(inv), .busy_in(busy_in),
		.vsync(1'b0), .l2_flush_done(1'b1), .l2_idle(1'b1),
		.f_valid(), .f_ready(1'b1), .f_op(), .f_addr(), .f_value(),
		.f_aux(), .f_irq(), .f_mem(), .f_flush(), .f_busy(1'b0),
		.occ_count(40'd0), .occ_clear(),
		.busy(busy), .cmd_active(cmd_active), .seq_st(seq_st),
		.fault(fault), .fault_kind(fault_kind), .fault_addr(fault_addr), .fault_tag(fault_tag),
		.desc_inval(desc_inval),
		.bound_session(),
		.bound_sess_closed(1'b0),
		.disp_pkt_clr(), .disp_pay_we(), .disp_pay_idx(), .disp_pay_data(), .disp_hdr(),
		.disp_enq_valid(), .disp_enq_ready(1'b1), .disp_pkt_invalid(1'b0), .disp_pkt_absent(1'b0)
	);

	reg fault_seen = 1'b0;
	reg [3:0] inv_seen = 4'd0;
	reg desc_inval_seen = 1'b0;
	integer busy_cnt = 0;

	always @(posedge clk) begin
		if (!rst_n) begin
			fault_seen <= 1'b0;
			inv_seen <= 4'd0;
			desc_inval_seen <= 1'b0;
			busy_in <= 9'd0;
		end else begin
			if (fault)
				fault_seen <= 1'b1;
			inv_seen <= inv_seen | inv;
			if (desc_inval)
				desc_inval_seen <= 1'b1;
			if (busy_cnt > 0) begin
				busy_in <= 9'h1FF;
				busy_cnt <= busy_cnt - 1;
			end else begin
				busy_in <= 9'd0;
			end
		end
	end

	function [8:0] calc_pre_r(input [31:0] sm, input flg0);
		calc_pre_r = {1'b0, flg0 ? 8'hFF : {1'b0,
			(sm[1] | sm[2] | sm[3] | sm[6] | sm[7] | sm[8] | sm[10]),
			(sm[1] | sm[2] | sm[3] | sm[5] | sm[6] | sm[7] | sm[8] | sm[10]),
			sm[4],
			(sm[2] | sm[10]),
			sm[0],
			sm[5],
			(|sm[10:0])}};
	endfunction

	task send_word(input [31:0] w);
		integer to;
		begin
			@(negedge clk);
			n_valid = 1'b1;
			n_data = w;
			to = 0;
			@(posedge clk);
			while (!n_ready && to < 200) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!n_ready) begin
				$display("FAIL atg_cp_barrier: timeout waiting for n_ready on word %h", w);
				$fatal(1);
			end
			@(negedge clk);
			n_valid = 1'b0;
		end
	endtask

	task run_barrier(input [31:0] sm, input [31:0] flg, input integer bcyc);
		integer to;
		reg [8:0] exp_pre;
		reg [3:0] exp_inv;
		reg exp_desc, exp_l2;
		begin
			exp_pre  = calc_pre_r(sm, flg[0]);
			exp_inv  = {flg[1], 1'b0, flg[2], flg[4] | flg[3]};
			exp_desc = flg[5];
			exp_l2   = flg[6] || flg[7];

			@(negedge clk);
			fault_seen = 1'b0;
			inv_seen = 4'd0;
			desc_inval_seen = 1'b0;
			busy_cnt = bcyc;

			send_word({16'd0, 8'd4, 8'h31});
			send_word(sm);
			send_word(32'h0000_0002);
			send_word(flg);

			/* Wait until Q_BARRIER (10) or idle (0) and check latched registers */
			to = 0;
			while ((seq_st != 4'd10) && (seq_st != 4'd0) && !fault_seen && to < 100) begin
				@(posedge clk);
				to = to + 1;
			end
			if (fault_seen) begin
				$display("FAIL atg_cp_barrier: unexpected fault on sm=%h flg=%h", sm, flg);
				$fatal(1);
			end
			if (dut.pre_r !== exp_pre) begin
				$display("FAIL atg_cp_barrier: pre_r=%h exp=%h (sm=%h flg=%h)", dut.pre_r, exp_pre, sm, flg);
				$fatal(1);
			end
			if (dut.bar_inv_r !== exp_inv) begin
				$display("FAIL atg_cp_barrier: bar_inv_r=%h exp=%h (sm=%h flg=%h)", dut.bar_inv_r, exp_inv, sm, flg);
				$fatal(1);
			end
			if (dut.bar_inval_desc_r !== exp_desc) begin
				$display("FAIL atg_cp_barrier: bar_inval_desc_r=%b exp=%b (sm=%h flg=%h)", dut.bar_inval_desc_r, exp_desc, sm, flg);
				$fatal(1);
			end
			if (dut.bar_flush_l2_r !== exp_l2) begin
				$display("FAIL atg_cp_barrier: bar_flush_l2_r=%b exp=%b (sm=%h flg=%h)", dut.bar_flush_l2_r, exp_l2, sm, flg);
				$fatal(1);
			end

			/* Wait for completion back to idle (seq_st == 0) */
			to = 0;
			while ((seq_st != 4'd0 || busy) && to < 200) begin
				@(posedge clk);
				to = to + 1;
			end
			repeat (2) @(posedge clk);
			if (seq_st != 4'd0 || busy || fault_seen) begin
				$display("FAIL atg_cp_barrier: did not finish (st=%0d busy=%b fault=%b sm=%h flg=%h)",
					seq_st, busy, fault_seen, sm, flg);
				$fatal(1);
			end
			if (inv_seen !== exp_inv) begin
				$display("FAIL atg_cp_barrier: inv_seen=%h exp=%h (sm=%h flg=%h)", inv_seen, exp_inv, sm, flg);
				$fatal(1);
			end
			if (desc_inval_seen !== exp_desc) begin
				$display("FAIL atg_cp_barrier: desc_inval_seen=%b exp=%b (sm=%h flg=%h)", desc_inval_seen, exp_desc, sm, flg);
				$fatal(1);
			end
		end
	endtask

	reg [31:0] sm_list [0:11];
	reg [31:0] flg_list [0:11];
	integer i, to_f;

	initial begin
		/* Valid src_stage_mask values (bits 0..8, 10, 0x5FF; reserved bit 9 excluded) */
		sm_list[0]  = 32'h0000_0000;
		sm_list[1]  = 32'h0000_0001;
		sm_list[2]  = 32'h0000_0002;
		sm_list[3]  = 32'h0000_0004;
		sm_list[4]  = 32'h0000_0008;
		sm_list[5]  = 32'h0000_0010;
		sm_list[6]  = 32'h0000_0020;
		sm_list[7]  = 32'h0000_0040;
		sm_list[8]  = 32'h0000_0080;
		sm_list[9]  = 32'h0000_0100;
		sm_list[10] = 32'h0000_0400;
		sm_list[11] = 32'h0000_05FF;

		/* All CMD_BARRIER flags bits 0..7 + combinations */
		flg_list[0]  = 32'h0000_0000;
		flg_list[1]  = 32'h0000_0001;
		flg_list[2]  = 32'h0000_0002;
		flg_list[3]  = 32'h0000_0004;
		flg_list[4]  = 32'h0000_0008;
		flg_list[5]  = 32'h0000_0010;
		flg_list[6]  = 32'h0000_0020;
		flg_list[7]  = 32'h0000_0040;
		flg_list[8]  = 32'h0000_0080;
		flg_list[9]  = 32'h0000_00FF;
		flg_list[10] = 32'h0000_005A;
		flg_list[11] = 32'h0000_00A5;

		#35 rst_n = 1'b1;
		repeat (3) @(posedge clk);

		for (i = 0; i < 12; i = i + 1) begin
			run_barrier(sm_list[i], flg_list[i], 12);
		end

		/* Reserved src_stage_mask bit 9 (0x200) must fault and enter Q_DEAD (7) */
		@(negedge clk);
		fault_seen = 1'b0;
		send_word({16'd0, 8'd4, 8'h31});
		send_word(32'h0000_0200);
		to_f = 0;
		while ((!fault_seen || seq_st != 4'd7) && to_f < 100) begin
			@(posedge clk);
			to_f = to_f + 1;
		end
		if (!fault_seen || seq_st != 4'd7) begin
			$display("FAIL atg_cp_barrier: reserved bit 9 (0x200) fault=%b st=%0d (exp fault=1 st=7)",
				fault_seen, seq_st);
			$fatal(1);
		end

		$display("PASS atg_cp_barrier");
		$finish;
	end
endmodule

`default_nettype wire
