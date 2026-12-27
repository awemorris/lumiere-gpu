/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Unit test for CP LOAD_CONST ordering against VF, RX, and SU busy bits.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_lc_order_tb;
`include "ghci_regs.vh"
`include "atg1_regs.vh"

	reg clk = 1'b0;
	always #5 clk = ~clk;

	reg rst_n = 1'b0;
	reg n_valid = 1'b0;
	wire n_ready;
	reg [31:0] n_data = 32'd0;
	reg [8:0] busy_in = 9'd0;

	wire uop_we;
	wire [11:0] uop_we_state_rep;
	wire [9:0] uop_idx;
	wire [31:0] uop_wdata;
	wire kick;
	wire [2:0] kick_code;
	wire cs_mesh;
	wire [3:0] inv;
	wire f_valid, f_irq, f_mem, f_flush, f_64, occ_clear;
	wire [1:0] f_op;
	wire [63:0] f_addr;
	wire [31:0] f_value, f_aux;
	wire seq_busy, cmd_active;
	wire [3:0] seq_st;
	wire fault;
	wire [6:0] fault_rep;
	wire [3:0] fault_kind;
	wire [31:0] fault_addr;
	wire [7:0] fault_tag;
	wire u_fw;
	wire [6:0] u_side;
	wire [1:0] u_req;
	wire [15:0] bound_session;
	wire sess_open_pulse, sess_close_pulse, bsess_pulse;
	wire [15:0] sess_op_id;
	wire disp_pkt_clr, disp_pay_we, disp_enq_valid;
	wire [3:0] disp_pay_idx;
	wire [31:0] disp_pay_data, disp_hdr;
	wire desc_bind_valid, desc_bind_cs, desc_bind_kind, desc_inval;
	wire [2:0] desc_bind_set;
	wire [63:0] desc_bind_va;
	wire [15:0] desc_bind_size;

	atg_cp_seq #(
		.UNITS(8'h7F), .HAS_VSYNC(0), .HAS_DISP(1), .HAS_CURSOR(0), .HAS_I2C(0),
		.HAS_HW_WALKER(0), .HAS_PROT(0), .HAS_MESH(0), .HAS_SECONDARY_RING(0),
		.HAS_CPU(0), .HAS_INDIRECT_DRAW(0), .GHCI_ONLY(1)
	) dut_ghci (
		.clk(clk), .rst_n(rst_n),
		.n_valid(n_valid), .n_ready(n_ready), .n_data(n_data),
		.fw_valid(1'b0), .fw_ready(), .fw_data(32'd0), .fw_active(1'b0), .fw_side(7'd0),
		.halt(1'b0), .seq_abort(1'b0),
		.uop_we(uop_we), .uop_we_state_rep(uop_we_state_rep), .uop_idx(uop_idx), .uop_wdata(uop_wdata),
		.kick(kick), .kick_code(kick_code), .cs_mesh(cs_mesh), .inv(inv),
		.busy_in(busy_in), .vsync(1'b0), .l2_flush_done(1'b1), .l2_idle(1'b1),
		.f_valid(f_valid), .f_ready(1'b1), .f_op(f_op), .f_addr(f_addr),
		.f_value(f_value), .f_aux(f_aux), .f_irq(f_irq), .f_mem(f_mem), .f_flush(f_flush), .f_64(f_64),
		.f_busy(1'b0), .occ_count(40'd0), .occ_clear(occ_clear),
		.busy(seq_busy), .cmd_active(cmd_active), .seq_st(seq_st),
		.fault(fault), .fault_rep(fault_rep), .fault_kind(fault_kind), .fault_addr(fault_addr), .fault_tag(fault_tag),
		.u_fw(u_fw), .u_side(u_side), .u_req(u_req), .u_ok(1'b1), .u_active(1'b1),
		.caps_r_idx(), .caps_r_data(32'd0), .caps_fw_stall(1'b0),
		.bound_session(bound_session), .sess_open_pulse(sess_open_pulse), .sess_close_pulse(sess_close_pulse),
		.sess_op_id(sess_op_id), .bsess_pulse(bsess_pulse), .bound_sess_closed(1'b0),
		.disp_pkt_clr(disp_pkt_clr), .disp_pay_we(disp_pay_we), .disp_pay_idx(disp_pay_idx),
		.disp_pay_data(disp_pay_data), .disp_hdr(disp_hdr), .disp_enq_valid(disp_enq_valid),
		.disp_enq_ready(1'b1), .disp_pkt_invalid(1'b0),
		.desc_bind_valid(desc_bind_valid), .desc_bind_cs(desc_bind_cs), .desc_bind_kind(desc_bind_kind),
		.desc_bind_set(desc_bind_set), .desc_bind_va(desc_bind_va), .desc_bind_size(desc_bind_size),
		.desc_inval(desc_inval), .disp_pkt_absent(1'b0),
		.cli_fault_pending(1'b0)
	);

	/* Second instance for legacy OP_LOAD_CONST (non-GHCI) */
	reg leg_valid = 1'b0;
	wire leg_ready;
	reg [31:0] leg_data = 32'd0;
	wire leg_uop_we;
	wire [11:0] leg_uop_we_rep;
	wire [9:0] leg_uop_idx;
	wire [31:0] leg_uop_wdata;
	wire leg_kick, leg_cs_mesh, leg_f_valid, leg_f_irq, leg_f_mem, leg_f_flush, leg_f_64, leg_occ_clear;
	wire [2:0] leg_kick_code;
	wire [3:0] leg_inv, leg_seq_st, leg_fault_kind;
	wire [1:0] leg_f_op, leg_u_req;
	wire [63:0] leg_f_addr;
	wire [31:0] leg_f_value, leg_f_aux, leg_fault_addr, leg_disp_pay_data, leg_disp_hdr;
	wire leg_busy, leg_cmd_active, leg_fault, leg_u_fw;
	wire [6:0] leg_fault_rep, leg_u_side;
	wire [7:0] leg_fault_tag;
	wire [15:0] leg_bound_session, leg_sess_op_id, leg_desc_bind_size;
	wire leg_sess_open, leg_sess_close, leg_bsess;
	wire leg_disp_clr, leg_disp_we, leg_disp_enq;
	wire [3:0] leg_disp_idx;
	wire leg_desc_v, leg_desc_cs, leg_desc_kind, leg_desc_inval;
	wire [2:0] leg_desc_set;
	wire [63:0] leg_desc_va;

	atg_cp_seq #(
		.UNITS(8'h7F), .HAS_VSYNC(0), .HAS_DISP(1), .HAS_CURSOR(0), .HAS_I2C(0),
		.HAS_HW_WALKER(0), .HAS_PROT(0), .HAS_MESH(0), .HAS_SECONDARY_RING(0),
		.HAS_CPU(0), .HAS_INDIRECT_DRAW(0), .GHCI_ONLY(0)
	) dut_leg (
		.clk(clk), .rst_n(rst_n),
		.n_valid(leg_valid), .n_ready(leg_ready), .n_data(leg_data),
		.fw_valid(1'b0), .fw_ready(), .fw_data(32'd0), .fw_active(1'b0), .fw_side(7'd0),
		.halt(1'b0), .seq_abort(1'b0),
		.uop_we(leg_uop_we), .uop_we_state_rep(leg_uop_we_rep), .uop_idx(leg_uop_idx), .uop_wdata(leg_uop_wdata),
		.kick(leg_kick), .kick_code(leg_kick_code), .cs_mesh(leg_cs_mesh), .inv(leg_inv),
		.busy_in(busy_in), .vsync(1'b0), .l2_flush_done(1'b1), .l2_idle(1'b1),
		.f_valid(leg_f_valid), .f_ready(1'b1), .f_op(leg_f_op), .f_addr(leg_f_addr),
		.f_value(leg_f_value), .f_aux(leg_f_aux), .f_irq(leg_f_irq), .f_mem(leg_f_mem), .f_flush(leg_f_flush), .f_64(leg_f_64),
		.f_busy(1'b0), .occ_count(40'd0), .occ_clear(leg_occ_clear),
		.busy(leg_busy), .cmd_active(leg_cmd_active), .seq_st(leg_seq_st),
		.fault(leg_fault), .fault_rep(leg_fault_rep), .fault_kind(leg_fault_kind), .fault_addr(leg_fault_addr), .fault_tag(leg_fault_tag),
		.u_fw(leg_u_fw), .u_side(leg_u_side), .u_req(leg_u_req), .u_ok(1'b1), .u_active(1'b1),
		.caps_r_idx(), .caps_r_data(32'd0), .caps_fw_stall(1'b0),
		.bound_session(leg_bound_session), .sess_open_pulse(leg_sess_open), .sess_close_pulse(leg_sess_close),
		.sess_op_id(leg_sess_op_id), .bsess_pulse(leg_bsess), .bound_sess_closed(1'b0),
		.disp_pkt_clr(leg_disp_clr), .disp_pay_we(leg_disp_we), .disp_pay_idx(leg_disp_idx),
		.disp_pay_data(leg_disp_pay_data), .disp_hdr(leg_disp_hdr), .disp_enq_valid(leg_disp_enq),
		.disp_enq_ready(1'b1), .disp_pkt_invalid(1'b0),
		.desc_bind_valid(leg_desc_v), .desc_bind_cs(leg_desc_cs), .desc_bind_kind(leg_desc_kind),
		.desc_bind_set(leg_desc_set), .desc_bind_va(leg_desc_va), .desc_bind_size(leg_desc_bind_size),
		.desc_inval(leg_desc_inval), .disp_pkt_absent(1'b0),
		.cli_fault_pending(1'b0)
	);

	integer fail_cnt = 0;
	integer lc_we_while_busy = 0;
	integer lc_data_writes = 0;
	integer leg_we_while_busy = 0;
	integer leg_writes = 0;

	always @(posedge clk) begin
		if (rst_n) begin
			if (uop_we && (uop_idx == {1'b0, GHCI_S_LC_OFFSET} || uop_idx == {1'b0, GHCI_S_LC_DATA})) begin
				if (busy_in[2] || busy_in[3] || busy_in[6]) begin
					$display("FAIL atg_cp_lc_order: GHCI LC write idx=0x%03x while busy VF=%0b RX=%0b SU=%0b",
						uop_idx, busy_in[2], busy_in[3], busy_in[6]);
					lc_we_while_busy = lc_we_while_busy + 1;
				end
				if (uop_idx == {1'b0, GHCI_S_LC_DATA})
					lc_data_writes = lc_data_writes + 1;
			end
			if (leg_uop_we && (leg_uop_idx == {1'b0, GHCI_S_LC_REGION})) begin
				if (busy_in[2] || busy_in[3] || busy_in[6]) begin
					$display("FAIL atg_cp_lc_order: legacy LC write idx=0x%03x while busy VF=%0b RX=%0b SU=%0b",
						leg_uop_idx, busy_in[2], busy_in[3], busy_in[6]);
					leg_we_while_busy = leg_we_while_busy + 1;
				end
				leg_writes = leg_writes + 1;
			end
			if (fault) begin
				$display("FAIL atg_cp_lc_order: unexpected GHCI fault kind=%0d", fault_kind);
				fail_cnt = fail_cnt + 1;
			end
			if (leg_fault) begin
				$display("FAIL atg_cp_lc_order: unexpected legacy fault kind=%0d", leg_fault_kind);
				fail_cnt = fail_cnt + 1;
			end
		end
	end

	task send_ghci_lc;
		input [8:0] init_busy;
		input integer hold_cyc;
		input [8:0] mid_busy;
		integer i, t;
		reg [31:0] pkt [0:5];
		begin
			pkt[0] = 32'h0000_062D; /* CMD_LOAD_CONST, 6 dwords (hdr + off + cnt + 3 data) */
			pkt[1] = 32'd36;
			pkt[2] = 32'd3;
			pkt[3] = 32'h3F80_0000;
			pkt[4] = 32'h3F00_0000;
			pkt[5] = 32'h3E80_0000;
			lc_data_writes = 0;
			busy_in = init_busy;
			@(posedge clk);
			for (i = 0; i < 6; i = i + 1) begin
				@(negedge clk);
				n_valid = 1'b1;
				n_data = pkt[i];
				t = 0;
				@(posedge clk);
				while (!n_ready && t < 60) begin
					if (i == 1 && t == (hold_cyc / 2))
						busy_in = mid_busy;
					if (i == 1 && t == hold_cyc)
						busy_in = 9'd0;
					t = t + 1;
					@(posedge clk);
				end
				if (!n_ready) begin
					$display("FAIL atg_cp_lc_order: GHCI timeout at word %0d", i);
					fail_cnt = fail_cnt + 1;
				end
			end
			@(negedge clk);
			n_valid = 1'b0;
			busy_in = 9'd0;
			repeat (12) @(posedge clk);
			if (lc_data_writes != 3) begin
				$display("FAIL atg_cp_lc_order: expected 3 LC data writes, got %0d", lc_data_writes);
				fail_cnt = fail_cnt + 1;
			end
		end
	endtask

	task send_leg_lc;
		input [8:0] init_busy;
		input integer hold_cyc;
		integer i, t;
		reg [31:0] pkt [0:3];
		begin
			pkt[0] = 32'h07A5_0003; /* OP_LOAD_CONST, 3 payload dwords */
			pkt[1] = 32'd0;
			pkt[2] = 32'h0000_1000;
			pkt[3] = 32'd4;
			leg_writes = 0;
			busy_in = init_busy;
			@(posedge clk);
			for (i = 0; i < 4; i = i + 1) begin
				@(negedge clk);
				leg_valid = 1'b1;
				leg_data = pkt[i];
				t = 0;
				@(posedge clk);
				while (!leg_ready && t < 60) begin
					if (i == 1 && t == hold_cyc)
						busy_in = 9'd0;
					t = t + 1;
					@(posedge clk);
				end
				if (!leg_ready) begin
					$display("FAIL atg_cp_lc_order: legacy timeout at word %0d", i);
					fail_cnt = fail_cnt + 1;
				end
			end
			@(negedge clk);
			leg_valid = 1'b0;
			busy_in = 9'd0;
			repeat (12) @(posedge clk);
			if (leg_writes != 1) begin
				$display("FAIL atg_cp_lc_order: expected 1 legacy region write, got %0d", leg_writes);
				fail_cnt = fail_cnt + 1;
			end
		end
	endtask

	initial begin
		rst_n = 1'b0;
		repeat (4) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		/* Case 1: VF busy only */
		send_ghci_lc(9'b0_0000_0100, 8, 9'b0_0000_0100);
		/* Case 2: RX busy only */
		send_ghci_lc(9'b0_0000_1000, 8, 9'b0_0000_1000);
		/* Case 3: VF+RX busy, then SU becomes busy before VF+RX clear */
		send_ghci_lc(9'b0_0000_1100, 12, 9'b0_0100_1100);
		/* Case 4: Legacy OP_LOAD_CONST with VF+RX busy */
		send_leg_lc(9'b0_0000_1100, 8);

		if (lc_we_while_busy != 0 || leg_we_while_busy != 0 || fail_cnt != 0) begin
			$display("FAIL atg_cp_lc_order: ghci_busy_we=%0d leg_busy_we=%0d errs=%0d",
				lc_we_while_busy, leg_we_while_busy, fail_cnt);
			$fatal(1);
		end
		$display("PASS atg_cp_lc_order");
		$finish;
	end
endmodule
`default_nettype wire
