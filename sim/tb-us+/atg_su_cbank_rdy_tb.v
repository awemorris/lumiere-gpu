/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Unit test for cbank x_valid/x_ready handshake under b_we_r and lc_kick.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_cbank_rdy_tb;
`include "atg_su_uop.vh"
`include "ghci_regs.vh"
`include "atg1_regs.vh"

	localparam NPHYS = 4;
	localparam NWARPS = 2;
	localparam WARP_W = 1;
	localparam GRP_W = 3;
	localparam SBE_W = 2;
	localparam UOP_W = ATG_UOP_W;
	localparam DW = NPHYS * 32;

	reg clk = 1'b0;
	always #5 clk = ~clk;

	reg rst_n = 1'b0;
	reg x_valid = 1'b0;
	reg [WARP_W-1:0] x_warp = 1'b0;
	reg [GRP_W-1:0] x_grp = 3'd0;
	reg x_last = 1'b1;
	reg [SBE_W:0] x_sbe = 3'd0;
	reg [UOP_W-1:0] x_uop = {UOP_W{1'b0}};
	reg [2*NPHYS-1:0] x_mask = 8'h0F;
	wire x_ready;

	wire l_valid;
	reg l_ready = 1'b1;
	wire [WARP_W-1:0] l_warp;
	wire [GRP_W-1:0] l_grp;
	wire [6:0] l_rd;
	wire [DW-1:0] l_data;
	wire [NPHYS-1:0] l_lanes;
	wire l_wr, l_last;
	wire [SBE_W:0] l_sbe;
	wire [2:0] l_cls;

	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg lc_kick = 1'b0;
	wire busy;

	wire req_valid, req_write;
	wire [31-6:0] req_line;
	wire [63:0] req_be;
	wire [511:0] req_wdata;
	wire [7:0] req_tag;
	reg rsp_valid = 1'b0;
	reg [7:0] rsp_tag = 8'd0;
	reg [511:0] rsp_rdata = 512'd0;

	atg_su_cbank #(
		.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W),
		.SBE_W(SBE_W), .UOP_W(UOP_W), .ADDR_W(32), .LINE_BYTES(64), .LINE_SHIFT(6)
	) dut (
		.clk(clk), .rst_n(rst_n),
		.x_valid(x_valid), .x_warp(x_warp), .warp_stage(4'b0101), .x_grp(x_grp),
		.x_last(x_last), .x_sbe(x_sbe), .x_pc(16'd0), .x_uop(x_uop),
		.x_a({DW{1'b0}}), .x_b({DW{1'b0}}), .x_c({DW{1'b0}}), .x_mask(x_mask), .x_info(32'd0),
		.x_ready(x_ready),
		.l_valid(l_valid), .l_ready(l_ready), .l_warp(l_warp), .l_grp(l_grp),
		.l_rd(l_rd), .l_data(l_data), .l_lanes(l_lanes), .l_wr(l_wr),
		.l_last(l_last), .l_sbe(l_sbe), .l_cls(l_cls),
		.cr_en(1'b0), .cr_idx(15'd0), .cr_data(),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.lc_kick(lc_kick), .inv(1'b0), .busy(busy),
		.req_valid(req_valid), .req_ready(1'b1), .req_write(req_write), .req_line(req_line),
		.req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(1'b0), .rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata), .rsp_error(1'b0),
		.scrub(1'b0), .scrub_busy()
	);

	function [UOP_W-1:0] mk_lwc;
		input [6:0] rd;
		input [31:0] imm;
		reg [UOP_W-1:0] u;
		begin
			u = {UOP_W{1'b0}};
			u[ATG_UOP_UNIT +: 4] = ATG_UNIT_CBANK;
			u[ATG_UOP_OP +: 8] = ATG_CBANK_LWC;
			u[ATG_UOP_RD +: 7] = rd;
			u[ATG_UOP_IMM +: 32] = imm;
			u[ATG_UOP_CLS +: 3] = ATG_CLS_M;
			u[ATG_UOP_NDST +: 3] = 3'd1;
			u[ATG_UOP_WRD] = 1'b1;
			mk_lwc = u;
		end
	endfunction

	integer beats = 0;
	reg [31:0] last_lane0 = 32'd0;
	integer fail_cnt = 0;

	/* Simple 1-cycle memory response for lc_kick line fill */
	always @(posedge clk) begin
		if (!rst_n) begin
			rsp_valid <= 1'b0;
			rsp_tag <= 8'd0;
			rsp_rdata <= 512'd0;
		end else begin
			rsp_valid <= req_valid;
			rsp_tag <= req_tag;
			if (req_valid)
				rsp_rdata <= {16{32'hCAFE_BEEF}};
		end
	end

	always @(posedge clk) begin
		if (rst_n && l_valid && l_ready) begin
			beats = beats + 1;
			last_lane0 = l_data[31:0];
		end
	end

	task write_st;
		input [8:0] idx;
		input [31:0] val;
		begin
			@(negedge clk);
			st_we = 1'b1;
			st_idx = idx;
			st_wdata = val;
			@(posedge clk);
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	integer t;

	initial begin
		rst_n = 1'b0;
		repeat (4) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		/* Seed c36 = 0x11223344 */
		write_st(GHCI_S_LC_OFFSET, 32'd36);
		write_st(GHCI_S_LC_DATA, 32'h1122_3344);
		repeat (4) @(posedge clk);

		/* Case 1: Present lwc on exact cycle b_we_r == 1 (x_ready == 0) */
		beats = 0;
		@(negedge clk);
		st_we = 1'b1;
		st_idx = GHCI_S_LC_DATA;
		st_wdata = 32'h5566_7788; /* writes c37, sets b_we_r=1 next cycle */
		@(posedge clk);
		@(negedge clk);
		st_we = 1'b0;
		/* Now b_we_r == 1 -> x_ready == 0; drive lwc and hold until accepted */
		x_valid = 1'b1;
		x_uop = mk_lwc(7'd5, 32'd36);
		x_mask = 8'h0F;
		x_grp = 3'd1;
		if (x_ready !== 1'b0) begin
			$display("FAIL atg_su_cbank_rdy: Case 1 expected x_ready=0 when b_we_r=1");
			fail_cnt = fail_cnt + 1;
		end
		t = 0;
		@(posedge clk);
		while (!x_ready && t < 30) begin
			t = t + 1;
			@(posedge clk);
		end
		@(negedge clk);
		x_valid = 1'b0;
		repeat (20) @(posedge clk);
		if (beats != 1 || last_lane0 != 32'h1122_3344) begin
			$display("FAIL atg_su_cbank_rdy: Case 1 beats=%0d (exp 1) data=0x%08x (exp 0x11223344)",
				beats, last_lane0);
			fail_cnt = fail_cnt + 1;
		end

		/* Case 2: Present lwc on exact cycle lc_kick == 1 (x_ready == 0) */
		write_st(GHCI_S_LC_REGION, 32'd0);
		write_st(GHCI_S_LC_ADDR, 32'h0000_0100);
		write_st(GHCI_S_LC_WORDS, 32'd4);
		repeat (2) @(posedge clk);
		beats = 0;
		@(negedge clk);
		lc_kick = 1'b1;
		x_valid = 1'b1;
		x_uop = mk_lwc(7'd6, 32'd0);
		x_mask = 8'h0F;
		x_grp = 3'd2;
		#1;
		if (x_ready !== 1'b0) begin
			$display("FAIL atg_su_cbank_rdy: Case 2 expected x_ready=0 when lc_kick=1");
			fail_cnt = fail_cnt + 1;
		end
		@(posedge clk);
		@(negedge clk);
		lc_kick = 1'b0;
		t = 0;
		@(posedge clk);
		while (!x_ready && t < 80) begin
			t = t + 1;
			@(posedge clk);
		end
		@(negedge clk);
		x_valid = 1'b0;
		repeat (20) @(posedge clk);
		if (beats != 1 || last_lane0 != 32'hCAFE_BEEF) begin
			$display("FAIL atg_su_cbank_rdy: Case 2 beats=%0d (exp 1) data=0x%08x (exp 0xCAFEBEEF)",
				beats, last_lane0);
			fail_cnt = fail_cnt + 1;
		end

		/* Case 3: Present zero-mask lwc on exact cycle b_we_r == 1 */
		beats = 0;
		@(negedge clk);
		st_we = 1'b1;
		st_idx = GHCI_S_LC_DATA;
		st_wdata = 32'h99AA_BBCC;
		@(posedge clk);
		@(negedge clk);
		st_we = 1'b0;
		x_valid = 1'b1;
		x_uop = mk_lwc(7'd7, 32'd36);
		x_mask = 8'h00;
		x_grp = 3'd3;
		t = 0;
		@(posedge clk);
		while (!x_ready && t < 30) begin
			t = t + 1;
			@(posedge clk);
		end
		@(negedge clk);
		x_valid = 1'b0;
		repeat (20) @(posedge clk);
		if (beats != 1) begin
			$display("FAIL atg_su_cbank_rdy: Case 3 zero-mask beats=%0d (exp 1)", beats);
			fail_cnt = fail_cnt + 1;
		end

		if (fail_cnt != 0) begin
			$display("FAIL atg_su_cbank_rdy: errs=%0d", fail_cnt);
			$fatal(1);
		end
		$display("PASS atg_su_cbank_rdy");
		$finish;
	end
endmodule
`default_nettype wire
