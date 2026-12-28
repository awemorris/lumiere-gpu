/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_cbank_pipe_tb: unit test for pipelined lwc in atg_su_cbank (NPHYS=4):
 *   - 4 cycles/group throughput across 8-group and 24-group back-to-back streams
 *   - strict FIFO ordering for zero-mask groups mixed with non-zero groups
 *   - backpressure under alternating, long, and random l_ready stalls (3-entry OUT_Q)
 *   - LOAD_CONST deferral until in-flight lwc drains (pipe_empty)
 *   - inv zeroing and busy coverage through OUT_Q drain
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_cbank_pipe_tb;
`include "atg_su_uop.vh"
`include "ghci_regs.vh"
`include "atg1_regs.vh"

	localparam NPHYS = 4;
	localparam NWARPS = 4;
	localparam WARP_W = 2;
	localparam GRP_W = 3;
	localparam SBE_W = 2;
	localparam UOP_W = ATG_UOP_W;
	localparam DW = NPHYS * 32;
	localparam LINE_BYTES = 32;
	localparam LINE_SHIFT = 5;

	reg clk = 1'b0;
	always #5 clk = ~clk;
	reg rst_n = 1'b0;

	reg x_valid = 1'b0, x_last = 1'b0;
	reg [WARP_W-1:0] x_warp = 0;
	reg [GRP_W-1:0] x_grp = 0;
	reg [SBE_W:0] x_sbe = 0;
	reg [UOP_W-1:0] x_uop = 0;
	reg [DW-1:0] x_a = 0;
	reg [2*NPHYS-1:0] x_mask = 0;
	wire x_ready;

	wire l_valid, l_wr, l_last;
	reg l_ready = 1'b1;
	wire [WARP_W-1:0] l_warp;
	wire [GRP_W-1:0] l_grp;
	wire [6:0] l_rd;
	wire [DW-1:0] l_data;
	wire [NPHYS-1:0] l_lanes;
	wire [SBE_W:0] l_sbe;
	wire [2:0] l_cls;

	reg st_we = 1'b0, lc_kick = 1'b0, inv = 1'b0;
	reg [8:0] st_idx = 0;
	reg [31:0] st_wdata = 0;
	wire busy;

	wire req_valid, req_ready, req_write, rsp_valid, rsp_write, rsp_error;
	wire [31-LINE_SHIFT:0] req_line;
	wire [LINE_BYTES-1:0] req_be;
	wire [LINE_BYTES*8-1:0] req_wdata, rsp_rdata;
	wire [7:0] req_tag, rsp_tag;

	atg_su_cbank #(
		.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W),
		.SBE_W(SBE_W), .UOP_W(UOP_W), .ADDR_W(32), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)
	) dut (
		.clk(clk), .rst_n(rst_n),
		.x_valid(x_valid), .x_warp(x_warp), .warp_stage(8'hE4), .x_grp(x_grp),
		.x_last(x_last), .x_sbe(x_sbe), .x_pc(16'd0), .x_uop(x_uop),
		.x_a(x_a), .x_b({DW{1'b0}}), .x_c({DW{1'b0}}), .x_mask(x_mask), .x_info(32'd0),
		.x_ready(x_ready),
		.l_valid(l_valid), .l_ready(l_ready), .l_warp(l_warp), .l_grp(l_grp), .l_rd(l_rd),
		.l_data(l_data), .l_lanes(l_lanes), .l_wr(l_wr), .l_last(l_last),
		.l_sbe(l_sbe), .l_cls(l_cls),
		.cr_en(1'b0), .cr_idx(15'd0), .cr_data(),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.lc_kick(lc_kick), .inv(inv), .busy(busy),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write), .req_line(req_line),
		.req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error),
		.scrub(1'b0), .scrub_busy()
	);

	amb_mem #(.MEM_WORDS(2048)) mem (
		.clk(clk), .rst_n(rst_n),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write), .req_line(req_line),
		.req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error)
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

	reg [31:0] cref [0:511];
	reg bank_valid;

	localparam MAX_Q = 64;
	reg [WARP_W-1:0] q_w [0:MAX_Q-1];
	reg [GRP_W-1:0]  q_g [0:MAX_Q-1];
	reg              q_l [0:MAX_Q-1];
	reg [SBE_W:0]    q_sbe [0:MAX_Q-1];
	reg [6:0]        q_rd [0:MAX_Q-1];
	reg [31:0]       q_imm [0:MAX_Q-1];
	reg [DW-1:0]     q_a [0:MAX_Q-1];
	reg [NPHYS-1:0]  q_mask [0:MAX_Q-1];
	integer q_len;
	integer errs = 0;

	task write_state;
		input [8:0] idx;
		input [31:0] val;
		begin
			@(negedge clk);
			st_we = 1'b1; st_idx = idx; st_wdata = val;
			@(posedge clk);
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	task load_const;
		input [31:0] addr;
		input [31:0] words;
		integer c, k;
		begin
			write_state(GHCI_S_LC_REGION, 32'd0);
			write_state(GHCI_S_LC_ADDR, addr);
			write_state(GHCI_S_LC_WORDS, words);
			@(negedge clk); lc_kick = 1'b1;
			@(posedge clk);
			@(negedge clk); lc_kick = 1'b0;
			c = 0;
			while (busy) begin
				@(posedge clk);
				c = c + 1;
				if (c > 20000) begin
					$display("FAIL atg_su_cbank_pipe: load timeout");
					$fatal(1);
				end
			end
			for (k = 0; k < 512; k = k + 1)
				if (k < words)
					cref[k] = mem.peek(addr + 4 * k);
			bank_valid = (words != 0);
			repeat (2) @(posedge clk);
		end
	endtask

	task run_and_check;
		input integer stall_mode;
		input integer max_cyc_expect;
		input integer seed_in;
		integer ni, no, cyc, sd, ln;
		reg [31:0] exp_w;
		begin
			ni = 0; no = 0; cyc = 0; sd = seed_in;
			while (no < q_len) begin
				@(negedge clk);
				case (stall_mode)
				0: l_ready = 1'b1;
				1: l_ready = cyc[0];
				2: l_ready = (cyc % 16) >= 12;
				default: l_ready = ($random(sd) & 1) ? 1'b1 : 1'b0;
				endcase
				if (ni < q_len) begin
					x_valid = 1'b1; x_warp = q_w[ni]; x_grp = q_g[ni]; x_last = q_l[ni];
					x_sbe = q_sbe[ni]; x_uop = mk_lwc(q_rd[ni], q_imm[ni]);
					x_a = q_a[ni]; x_mask = {4'd0, q_mask[ni]};
				end else begin
					x_valid = 1'b0;
				end
				#1;
				if (x_valid && x_ready) ni = ni + 1;
				if (l_valid && l_ready) begin
					if (l_warp !== q_w[no] || l_grp !== q_g[no] || l_rd !== q_rd[no] ||
					    l_lanes !== q_mask[no] || l_last !== q_l[no] || l_sbe !== q_sbe[no] ||
					    l_cls !== ATG_CLS_M || !l_wr) begin
						$display("FAIL atg_su_cbank_pipe: meta mismatch at beat %0d", no);
						errs = errs + 1;
					end
					for (ln = 0; ln < NPHYS; ln = ln + 1) begin
						exp_w = (bank_valid && q_mask[no][ln]) ?
							cref[(q_a[no][ln*32 +: 32] + q_imm[no]) & 32'h1FF] : 32'd0;
						if (l_data[ln*32 +: 32] !== exp_w) begin
							$display("FAIL atg_su_cbank_pipe: beat %0d lane %0d got %h want %h",
								no, ln, l_data[ln*32 +: 32], exp_w);
							errs = errs + 1;
						end
					end
					no = no + 1;
				end
				@(posedge clk);
				cyc = cyc + 1;
				if (cyc > 20000) begin
					$display("FAIL atg_su_cbank_pipe: timeout no=%0d/%0d", no, q_len);
					$fatal(1);
				end
			end
			@(negedge clk);
			x_valid = 1'b0; l_ready = 1'b1;
			@(posedge clk);
			if (max_cyc_expect > 0 && cyc > max_cyc_expect) begin
				$display("FAIL atg_su_cbank_pipe: cyc=%0d > max=%0d", cyc, max_cyc_expect);
				errs = errs + 1;
			end
		end
	endtask

	integer i, l, sd, cnt;

	initial begin
		sd = 101;
		bank_valid = 1'b0;
		for (i = 0; i < 2048; i = i + 1)
			mem.poke(4 * i, $random(sd));
		for (i = 0; i < 512; i = i + 1)
			cref[i] = 32'd0;
		repeat (4) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		load_const(32'd0, 32'd512);

		/* 1. Single 8-group instruction: <= 37 cycles (36 cycles expected) */
		q_len = 8;
		for (i = 0; i < 8; i = i + 1) begin
			q_w[i] = 2'd0; q_g[i] = i[2:0]; q_l[i] = (i == 7);
			q_sbe[i] = 3'd1; q_rd[i] = 7'd8; q_imm[i] = 32'd12; q_mask[i] = 4'hF;
			for (l = 0; l < NPHYS; l = l + 1) q_a[i][l*32 +: 32] = i * 4 + l;
		end
		run_and_check(0, 37, 1);

		/* 2. Back-to-back 24 groups (3 instructions): <= 101 cycles (100 expected = 4 cyc/grp) */
		q_len = 24;
		for (i = 0; i < 24; i = i + 1) begin
			q_w[i] = i[4:3]; q_g[i] = i[2:0]; q_l[i] = (i % 8 == 7);
			q_sbe[i] = i[2:0]; q_rd[i] = 7'd2 + i[4:0]; q_imm[i] = i * 3; q_mask[i] = 4'hF;
			for (l = 0; l < NPHYS; l = l + 1) q_a[i][l*32 +: 32] = $random(sd);
		end
		run_and_check(0, 101, 2);

		/* 3. Mixed zero-mask & partial-mask under no-stall, alt1, long, rand50 */
		q_len = 32;
		for (i = 0; i < 32; i = i + 1) begin
			q_w[i] = i[1:0]; q_g[i] = i[2:0]; q_l[i] = (i % 8 == 7);
			q_sbe[i] = i[2:0]; q_rd[i] = 7'd4 + i[4:0]; q_imm[i] = $random(sd);
			if (i == 0 || i == 3 || i == 4 || i == 5 || i == 17)
				q_mask[i] = 4'h0;
			else
				q_mask[i] = ($random(sd) & 4'hF);
			for (l = 0; l < NPHYS; l = l + 1) q_a[i][l*32 +: 32] = $random(sd);
		end
		run_and_check(0, 0, 3);
		run_and_check(1, 0, 4);
		run_and_check(2, 0, 5);
		run_and_check(3, 0, 6);

		/* 4. LOAD_CONST deferral until in-flight lwc drains */
		write_state(GHCI_S_LC_REGION, 32'd0);
		write_state(GHCI_S_LC_ADDR, 32'd2048);
		write_state(GHCI_S_LC_WORDS, 32'd32);
		repeat (2) @(posedge clk);
		@(negedge clk);
		l_ready = 1'b0; x_valid = 1'b1; x_warp = 2'd1; x_grp = 3'd0; x_last = 1'b1;
		x_sbe = 3'd2; x_uop = mk_lwc(7'd9, 32'd0); x_mask = 8'h0F;
		for (l = 0; l < NPHYS; l = l + 1) x_a[l*32 +: 32] = l;
		@(posedge clk);
		@(negedge clk); x_valid = 1'b0; lc_kick = 1'b1;
		@(posedge clk);
		@(negedge clk); lc_kick = 1'b0;
		for (i = 0; i < 10; i = i + 1) begin
			@(posedge clk);
			if (req_valid) begin
				$display("FAIL atg_su_cbank_pipe: DMA started before lwc drained");
				errs = errs + 1;
			end
		end
		if (!busy || !l_valid) begin
			$display("FAIL atg_su_cbank_pipe: expected busy=1 l_valid=1");
			errs = errs + 1;
		end
		for (l = 0; l < NPHYS; l = l + 1)
			if (l_data[l*32 +: 32] !== cref[l]) begin
				$display("FAIL atg_su_cbank_pipe: pre-load data mismatch lane %0d", l);
				errs = errs + 1;
			end
		@(negedge clk); l_ready = 1'b1;
		cnt = 0;
		@(posedge clk);
		while (busy) begin
			@(posedge clk);
			cnt = cnt + 1;
			if (cnt > 20000) begin
				$display("FAIL atg_su_cbank_pipe: post-kick load timeout");
				$fatal(1);
			end
		end
		for (i = 0; i < 32; i = i + 1)
			cref[i] = mem.peek(2048 + 4 * i);

		/* 5. inv clears valid */
		@(negedge clk); inv = 1'b1;
		@(posedge clk);
		@(negedge clk); inv = 1'b0;
		bank_valid = 1'b0;
		q_len = 8;
		run_and_check(0, 37, 7);

		if (errs != 0) begin
			$display("FAIL atg_su_cbank_pipe errs=%0d", errs);
			$fatal(1);
		end
		$display("PASS atg_su_cbank_pipe");
		$finish;
	end
endmodule

`default_nettype wire
