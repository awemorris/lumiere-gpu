/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_fault_reg_tb: the fault report of one shader unit (fault,
 * fault_kind, fault_addr, fault_stage, fault_wr) as the CP gets it.  The
 * four sources (scoreboard, LSU, LDS, EXPORT) are forced inside atg_su and
 * the five values are expected from the SU's priority (scoreboard, LDS,
 * EXPORT, LSU), LAT cycles after the source (+lat=N, 1 unless given).
 *
 *   each: every source alone, the LSU's kinds with both address sources.
 *   mix: every combination of the four, then random sources each cycle.
 *   abort: random sources with sess_abort at random cycles: while it is
 *     high, and for what was raised under it, no fault is reported; the SU
 *     is idle at the end.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_fault_reg_tb;
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	localparam NPHYS = 4;
	localparam NWARPS = 2;
	localparam GRP_W = 3;

	reg clk = 1'b0;
	always #5 clk = ~clk;
	reg rst_n = 1'b0;
	reg sess_abort = 1'b0;
	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	wire busy, fault;
	wire [7:0] fault_kind;
	wire [63:0] fault_addr;
	wire [3:0] fault_stage;
	wire fault_wr;

	atg_su #(.NPHYS(NPHYS), .NWARPS(NWARPS), .NREGS(32), .GRP_W(GRP_W), .SB_ENTRIES(4), .SBE_W(2),
		.FRAG_RESERVE(1), .GHCI_MINOR(1)) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort), .d_rsp_nocache(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.scrub(1'b0), .scrub_busy(),
		.cs_kick(1'b0), .cs_mesh(1'b0), .lc_kick(1'b0), .inv(4'd0),
		.vl_req(1'b0), .vl_gnt(), .vl_slot(), .vl_ptbase(), .vl_avail(),
		.vl_we(1'b0), .vl_reg(6'd0), .vl_lane(5'd0), .vl_data(32'd0), .vl_go(1'b0),
		.vl_mask(32'd0), .vl_go_ptbase(8'd0),
		.fl_req(1'b0), .fl_gnt(), .fl_slot(), .fl_avail(), .fl_we(1'b0), .fl_reg(6'd0),
		.fl_lane(5'd0), .fl_data(32'd0), .fl_pw_we(1'b0), .fl_pw_addr(12'd0),
		.fl_pw_data(32'd0), .fl_go(1'b0), .fl_mask(32'd0), .fl_info(96'd0),
		.pt_rd(1'b0), .pt_idx(8'd0), .pt_word(7'd0), .pt_rdata(),
		.pt_free(1'b0), .pt_free_idx(8'd0), .pt_done(),
		.pt_exp_valid(), .pt_exp_ready(1'b1), .pt_exp_end(), .pt_exp_blk(),
		.pt_exp_grp(), .pt_exp_word(), .pt_exp_mask(), .pt_exp_data(),
		.tx_valid(), .tx_ready(1'b1), .tx_op(), .tx_slot(), .tx_samp_slot(), .tx_vs(),
		.tx_mask(), .tx_coord(), .tx_off(), .tx_tag(), .tx_last(),
		.tr_valid(1'b0), .tr_ready(), .tr_tag(16'd0), .tr_data(512'd0), .tr_last(1'b0),
		.ex_valid(), .ex_ready(1'b1), .ex_seq(), .ex_xy(),
		.ex_mask(), .ex_color(), .ex_color1(), .ex_has_src1(),
		.ex_depth(), .ex_last(), .ex_next(16'd0), .ex_aux(),
		.mesh_valid(), .mesh_ready(1'b1), .mesh_tri(), .mesh_last(), .mesh_id(),
		.d_req_valid(), .d_req_ready(1'b1), .d_req_write(),
		.d_req_line(), .d_req_be(), .d_req_wdata(),
		.d_req_tag(), .d_rsp_valid(1'b0), .d_rsp_write(1'b0),
		.d_rsp_tag(8'd0), .d_rsp_rdata(256'd0), .d_rsp_error(1'b0),
		.i_req_valid(), .i_req_ready(1'b1), .i_req_write(),
		.i_req_line(), .i_req_be(), .i_req_wdata(),
		.i_req_tag(), .i_rsp_valid(1'b0), .i_rsp_write(1'b0),
		.i_rsp_tag(8'd0), .i_rsp_rdata(256'd0), .i_rsp_error(1'b0),
		.at_valid(), .at_ready(1'b0), .at_op(), .at_addr(),
		.at_a(), .at_b(), .at_rsp_valid(1'b0), .at_old(32'd0),
		.at_error(1'b0),
		.busy(busy), .fault(fault), .fault_kind(fault_kind), .fault_addr(fault_addr),
		.fault_stage(fault_stage), .fault_wr(fault_wr), .fsm()
	);
	/* The forced sources (a force takes a whole register). */
	reg f_sb = 1'b0, f_lsu = 1'b0, f_lds = 1'b0, f_exp = 1'b0;
	reg [15:0] f_sb_pc = 16'd0, f_x_pc = 16'd0, f_exp_pc = 16'd0;
	reg [0:0] f_sb_warp = 1'b0, f_lsu_warp = 1'b0, f_lds_warp = 1'b0, f_exp_warp = 1'b0;
	reg [7:0] f_lsu_kind = 8'd0;
	reg [63:0] f_lsu_addr = 64'd0;
	reg f_lsu_wr = 1'b0;

	/* warp_stage and lsu_pc_r of the two warps (written once, no warp runs). */
	localparam [1:0] STAGE0 = 2'd1, STAGE1 = 2'd2;
	localparam [15:0] LSU_PC0 = 16'h1230, LSU_PC1 = 16'h4560;

	integer lat;
	integer errors = 0;
	integer seed = 11;
	integer t = 0;
	integer faults = 0;

	reg h_v [0:1], h_abort [0:1], h_wr [0:1];
	reg [7:0] h_kind [0:1];
	reg [63:0] h_addr [0:1];
	reg [3:0] h_stage [0:1];

	task bad;
		input [8*16-1:0] what;
		input [63:0] got;
		input [63:0] want;
		begin
			if (errors < 12)
				$display("FAIL atg_su_fault_reg: cycle %0d: %0s is %0h, want %0h", t, what, got, want);
			errors = errors + 1;
		end
	endtask

	/* One cycle: the sources and the abort are set at the falling edge, then checked. */
	task cycle;
		reg [0:0] w;
		reg v;
		begin
			#1;
			h_abort[0] = sess_abort;
			h_v[0] = !sess_abort && (f_sb || f_lsu || f_lds || f_exp);
			w = f_sb ? f_sb_warp : f_lds ? f_lds_warp : f_exp ? f_exp_warp : f_lsu_warp;
			h_kind[0] = (f_sb || f_lds || f_exp) ? 8'h01 : f_lsu_kind;
			h_addr[0] = f_sb ? {48'd0, f_sb_pc} : f_lds ? {48'd0, f_x_pc} : f_exp ? {48'd0, f_exp_pc} :
				(f_lsu_kind == 8'd9 || f_lsu_kind == 8'd10) ? f_lsu_addr :
				{48'd0, f_lsu_warp ? LSU_PC1 : LSU_PC0};
			h_stage[0] = {2'd0, w ? STAGE1 : STAGE0};
			h_wr[0] = (f_sb || f_lds || f_exp) ? 1'b0 : f_lsu_wr;
			v = h_v[lat] && !sess_abort;
			if (fault !== v) bad("fault", fault, v);
			if (v) begin
				faults = faults + 1;
				if (fault_kind !== h_kind[lat]) bad("fault_kind", fault_kind, h_kind[lat]);
				if (fault_addr !== h_addr[lat]) bad("fault_addr", fault_addr, h_addr[lat]);
				if (fault_stage !== h_stage[lat]) bad("fault_stage", fault_stage, h_stage[lat]);
				if (fault_wr !== h_wr[lat]) bad("fault_wr", fault_wr, h_wr[lat]);
			end
			h_v[1] = h_v[0]; h_abort[1] = h_abort[0]; h_kind[1] = h_kind[0];
			h_addr[1] = h_addr[0]; h_stage[1] = h_stage[0]; h_wr[1] = h_wr[0];
			t = t + 1;
			@(negedge clk);
		end
	endtask

	/* New values of every source; src: {exp, lds, lsu, sb}. */
	task drive;
		input [3:0] src;
		begin
			{f_exp, f_lds, f_lsu, f_sb} = src;
			f_sb_pc = $random(seed);
			f_x_pc = $random(seed);
			f_exp_pc = $random(seed);
			f_sb_warp = $random(seed);
			f_lsu_warp = $random(seed);
			f_lds_warp = $random(seed);
			f_exp_warp = $random(seed);
			case ({$random(seed)} % 4)
			0: f_lsu_kind = 8'd9;
			1: f_lsu_kind = 8'd10;
			2: f_lsu_kind = 8'd1;
			default: f_lsu_kind = 8'd4;
			endcase
			f_lsu_addr = {$random(seed), $random(seed)};
			f_lsu_wr = $random(seed);
		end
	endtask

	integer i, j;
	initial begin
		if (!$value$plusargs("lat=%d", lat))
			lat = 1;
		h_v[1] = 1'b0; h_abort[1] = 1'b0;
		repeat (4) @(negedge clk);
		rst_n = 1'b1;
		repeat (8) @(negedge clk);
		dut.warp_stage[0] = STAGE0;
		dut.warp_stage[1] = STAGE1;
		dut.lsu_pc_r[0] = LSU_PC0;
		dut.lsu_pc_r[1] = LSU_PC1;
		force dut.sb_fault = f_sb;
		force dut.sb_fault_pc = f_sb_pc;
		force dut.sb_fault_warp = f_sb_warp;
		force dut.lsu_fault = f_lsu;
		force dut.lsu_fault_warp = f_lsu_warp;
		force dut.lsu_fault_kind = f_lsu_kind;
		force dut.lsu_fault_addr = f_lsu_addr;
		force dut.lsu_fault_wr = f_lsu_wr;
		force dut.lds_fault = f_lds;
		force dut.x_pc = f_x_pc;
		force dut.x_warp_lds = f_lds_warp;
		force dut.exp_fault = f_exp;
		force dut.exp_fault_warp = f_exp_warp;
		force dut.exp_fault_pc = f_exp_pc;
		repeat (2) @(negedge clk);

		/* ---- each */
		for (i = 0; i < 4; i = i + 1) begin
			for (j = 0; j < 8; j = j + 1) begin
				drive(4'd1 << i);
				cycle;
				drive(4'd0);
				cycle;
				cycle;
			end
		end

		/* ---- mix */
		for (i = 0; i < 16; i = i + 1) begin
			drive(i[3:0]);
			cycle;
			drive(4'd0);
			cycle;
		end
		for (i = 0; i < 600; i = i + 1) begin
			drive(({$random(seed)} % 2) ? $random(seed) : 4'd0);
			cycle;
		end

		/* ---- abort */
		if (lat != 0) begin
			for (i = 0; i < 1200; i = i + 1) begin
				drive(({$random(seed)} % 3) ? $random(seed) : 4'd0);
				sess_abort = ({$random(seed)} % 4) == 0;
				cycle;
			end
			/* A source in the cycle before the abort, and one under it only. */
			for (i = 0; i < 4; i = i + 1) begin
				sess_abort = 1'b0;
				drive(4'd1 << i);
				cycle;
				sess_abort = 1'b1;
				drive(4'd0);
				cycle;
				sess_abort = 1'b0;
				cycle;
				sess_abort = 1'b1;
				drive(4'd1 << i);
				cycle;
				sess_abort = 1'b0;
				drive(4'd0);
				cycle;
				cycle;
			end
		end
		sess_abort = 1'b0;
		drive(4'd0);
		for (i = 0; i < 400; i = i + 1)
			cycle;
		if (busy !== 1'b0) begin
			$display("FAIL atg_su_fault_reg: the SU stays busy");
			errors = errors + 1;
		end

		$display("atg_su_fault_reg: %0d cycles, %0d fault cycles checked", t, faults);
		if (errors == 0)
			$display("PASS atg_su_fault_reg");
		else
			$display("FAIL atg_su_fault_reg: %0d errors", errors);
		$finish;
	end

	initial begin
		#2000000;
		$display("FAIL atg_su_fault_reg: timeout");
		$finish;
	end
endmodule
`default_nettype wire
