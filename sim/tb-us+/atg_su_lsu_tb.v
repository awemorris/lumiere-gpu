/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_lsu_tb: atg_su_lsu (NPHYS 8, 32-byte lines) with amb_mem on its
 * D$ port (no cache: every request reaches the model) and a behavioural
 * atomic unit on at_* that applies the operation to the same memory.
 *   coalesce: random lane addresses in a few lines: one request per
 *             distinct line, every lane gets its word;
 *   store:    byte enables of the side-effect lanes reach memory (of the
 *             EXEC lanes for sw.x, sub 1, at random), the beat (l_wr 0)
 *             comes after the last write response;
 *   atom:     every op of the 11 against a model, old values returned;
 *   loadx:    lw.x and ld.64.x load every EXEC lane, lw and ld.64 give the
 *             helper and killed lanes 0; a misaligned address in such a
 *             lane faults for the .x forms and sw.x only;
 *   empty:    an empty lane mask gives a beat without any request.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_lsu_tb;
`include "atg_su_uop.vh"

	localparam NPHYS = 8;
	localparam NWARPS = 4;
	localparam DW = NPHYS * 32;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg x_valid = 1'b0, x_last = 1'b0;
	reg [1:0] x_warp = 0, x_grp = 0;
	reg [2:0] x_sbe = 0;
	reg [ATG_UOP_W-1:0] x_uop = 0;
	reg [DW-1:0] x_a = 0, x_b = 0, x_c = 0;
	reg [2*NPHYS-1:0] x_mask = 0;
	reg l_ready = 1'b0;
	wire x_ready, l_valid, l_wr, l_last;
	wire [1:0] l_warp, l_grp;
	wire [6:0] l_rd;
	wire [DW-1:0] l_data;
	wire [NPHYS-1:0] l_lanes;
	wire [2:0] l_sbe, l_cls;
	wire dc_req_valid, dc_req_ready, dc_req_write, dc_rsp_valid, dc_rsp_write, dc_rsp_error;
	wire [26:0] dc_req_line;
	wire [31:0] dc_req_be;
	wire [255:0] dc_req_wdata, dc_rsp_rdata;
	wire [7:0] dc_req_tag, dc_rsp_tag;
	wire at_valid, dc_inv;
	wire lsu_fault;
	wire [7:0] lsu_fault_kind;
	reg at_ready = 1'b0, at_rsp_valid = 1'b0, at_error = 1'b0;
	wire [3:0] at_op;
	wire [29:0] at_addr;
	wire [31:0] at_a, at_b;
	reg [31:0] at_old = 0;

	/* Board-shape test instance (NPHYS=4, NWARPS=2, WARP_W=2, GRP_W=3, ADDR_W=30, LINE_BYTES=64, 8b/16b=0) */
	localparam NPHYS_B = 4;
	localparam DW_B = NPHYS_B * 32;
	reg bx_valid = 1'b0;
	reg [ATG_UOP_W-1:0] bx_uop = 0;
	reg [DW_B-1:0] bx_a = 0, bx_b = 0, bx_c = 0;
	reg [2*NPHYS_B-1:0] bx_mask = 0;
	wire bx_ready, bl_valid, bl_wr, bl_last;
	wire [1:0] bl_warp;
	wire [2:0] bl_grp;
	wire [6:0] bl_rd;
	wire [DW_B-1:0] bl_data;
	wire [NPHYS_B-1:0] bl_lanes;
	wire bdc_req_valid, bdc_req_ready, bdc_req_write, bdc_rsp_valid, bdc_rsp_write, bdc_rsp_error;
	wire [23:0] bdc_req_line;
	wire [63:0] bdc_req_be;
	wire [511:0] bdc_req_wdata, bdc_rsp_rdata;
	wire [7:0] bdc_req_tag, bdc_rsp_tag;
	wire bat_valid, bdc_inv;
	wire [3:0] bat_op;
	wire [27:0] bat_addr;
	wire [31:0] bat_a, bat_b;
	reg bat_rsp = 1'b0;
	reg [31:0] bat_old = 32'd0;

	atg_su_lsu #(
		.NPHYS(NPHYS_B), .NWARPS(2), .WARP_W(2), .GRP_W(3), .ADDR_W(30),
		.LINE_BYTES(64), .LINE_SHIFT(6), .ENABLE_STORAGE_8BIT(0), .ENABLE_STORAGE_16BIT(0)
	) dut_board (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.x_valid(bx_valid), .x_warp(2'd1), .warp_stage(4'd0), .x_grp(3'd5),
		.x_last(1'b1), .x_sbe(3'd2), .x_pc(16'd0), .x_uop(bx_uop),
		.x_a(bx_a), .x_b(bx_b), .x_c(bx_c), .x_mask(bx_mask),
		.x_info(32'd0), .x_ready(bx_ready),
		.l_valid(bl_valid), .l_ready(1'b1), .l_warp(bl_warp), .l_grp(bl_grp), .l_rd(bl_rd),
		.l_data(bl_data), .l_lanes(bl_lanes), .l_wr(bl_wr), .l_last(bl_last),
		.l_sbe(), .l_cls(),
		.dc_req_valid(bdc_req_valid), .dc_req_ready(bdc_req_ready), .dc_req_write(bdc_req_write),
		.dc_req_line(bdc_req_line), .dc_req_be(bdc_req_be), .dc_req_wdata(bdc_req_wdata),
		.dc_req_tag(bdc_req_tag), .dc_rsp_valid(bdc_rsp_valid), .dc_rsp_write(bdc_rsp_write),
		.dc_rsp_tag(bdc_rsp_tag), .dc_rsp_rdata(bdc_rsp_rdata), .dc_rsp_error(bdc_rsp_error),
		.at_valid(bat_valid), .at_stage(), .at_ready(1'b1), .at_op(bat_op), .at_addr(bat_addr),
		.at_a(bat_a), .at_b(bat_b), .at_rsp_valid(bat_rsp), .at_old(bat_old),
		.at_error(1'b0), .dc_inv(bdc_inv)
	);
	amb_mem #(.ADDR_W(30), .LINE_BYTES(64), .LINE_SHIFT(6), .MEM_WORDS(1024), .SEED(7)) mem_board (
		.clk(clk), .rst_n(rst_n), .req_valid(bdc_req_valid), .req_ready(bdc_req_ready),
		.req_write(bdc_req_write), .req_line(bdc_req_line), .req_be(bdc_req_be),
		.req_wdata(bdc_req_wdata), .req_tag(bdc_req_tag), .rsp_valid(bdc_rsp_valid),
		.rsp_write(bdc_rsp_write), .rsp_tag(bdc_rsp_tag), .rsp_rdata(bdc_rsp_rdata),
		.rsp_error(bdc_rsp_error)
	);
	reg [31:0] b_old_tmp;
	always @(posedge clk) begin
		bat_rsp <= 1'b0;
		if (bat_valid) begin
			b_old_tmp = mem_board.peek({2'b00, bat_addr, 2'b00});
			mem_board.poke({2'b00, bat_addr, 2'b00}, atom_ref(bat_op, b_old_tmp, bat_a, bat_b));
			bat_old <= b_old_tmp;
			bat_rsp <= 1'b1;
		end
	end

	task bsend;
		input [7:0] bop;
		input [4:0] bsub;
		input [31:0] bimm;
		begin
			@(negedge clk);
			bx_uop = 0;
			bx_uop[ATG_UOP_UNIT +: 4] = ATG_UNIT_LSU;
			bx_uop[ATG_UOP_OP +: 8] = bop;
			bx_uop[ATG_UOP_SUB +: 5] = bsub;
			bx_uop[ATG_UOP_IMM +: 32] = bimm;
			bx_uop[ATG_UOP_CLS +: 3] = ATG_CLS_M;
			bx_uop[ATG_UOP_RD +: 7] = 7'd8;
			bx_uop[ATG_UOP_WRD] = (bop != ATG_LSU_SW) && (bop != ATG_LSU_SD64);
			bx_valid = 1'b1;
			@(posedge clk);
			while (!bx_ready) @(posedge clk);
			@(negedge clk);
			bx_valid = 1'b0;
		end
	endtask

	/* 40-bit address atomic test instance (ADDR_W=40, NPHYS=4) */
	reg a40_x_valid = 1'b0;
	reg [ATG_UOP_W-1:0] a40_x_uop = 0;
	reg [127:0] a40_x_a = 0, a40_x_b = 0, a40_x_c = 0;
	reg [7:0] a40_x_mask = 0;
	wire a40_x_ready, a40_l_valid, a40_at_valid;
	wire [37:0] a40_at_addr;
	wire [3:0] a40_at_op;
	wire [31:0] a40_at_a, a40_at_b;
	reg a40_at_rsp = 1'b0;

	atg_su_lsu #(.NPHYS(4), .NWARPS(2), .WARP_W(1), .GRP_W(3), .ADDR_W(40), .LINE_BYTES(64), .LINE_SHIFT(6)) dut_a40 (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.x_valid(a40_x_valid), .x_warp(1'b0), .warp_stage(4'd0), .x_grp(3'd0),
		.x_last(1'b1), .x_sbe(3'd0), .x_pc(16'd0), .x_uop(a40_x_uop),
		.x_a(a40_x_a), .x_b(a40_x_b), .x_c(a40_x_c), .x_mask(a40_x_mask),
		.x_info(32'd0), .x_ready(a40_x_ready),
		.l_valid(a40_l_valid), .l_ready(1'b1),
		.dc_req_ready(1'b1), .dc_rsp_valid(1'b0), .dc_rsp_write(1'b0),
		.dc_rsp_tag(8'd0), .dc_rsp_rdata(512'd0), .dc_rsp_error(1'b0),
		.at_valid(a40_at_valid), .at_ready(1'b1), .at_op(a40_at_op),
		.at_addr(a40_at_addr), .at_a(a40_at_a), .at_b(a40_at_b),
		.at_rsp_valid(a40_at_rsp), .at_old(32'd7), .at_error(1'b0)
	);

	integer a40_n = 0, a40_err = 0, b_err = 0, bm, bw;
	reg [31:0] b_want_lo, b_want_hi;
	reg [127:0] bl_cap_lo, bl_cap_hi;
	reg [7:0] a40_want_hi = 8'h12;
	always @(posedge clk) begin
		a40_at_rsp <= 1'b0;
		if (a40_at_valid) begin
			if ({a40_at_addr, 2'b00} !== {a40_want_hi, 28'h000_0100, a40_n[1:0], 2'b00}) begin
				$display("FAIL atg_su_lsu.atom40: beat %0d addr %h want %h",
					a40_n, {a40_at_addr, 2'b00}, {a40_want_hi, 28'h000_0100, a40_n[1:0], 2'b00});
				a40_err = a40_err + 1;
			end
			a40_n = a40_n + 1;
			a40_at_rsp <= 1'b1;
		end
	end

	atg_su_lsu #(.NPHYS(NPHYS)) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .x_valid(x_valid), .x_warp(x_warp),
		.warp_stage({(NWARPS*2){1'b0}}), .x_grp(x_grp),
		.x_last(x_last), .x_sbe(x_sbe), .x_pc(16'd0), .x_uop(x_uop), .x_a(x_a), .x_b(x_b),
		.x_c(x_c), .x_mask(x_mask), .x_info(32'd0), .x_ready(x_ready),
		.l_valid(l_valid), .l_ready(l_ready), .l_warp(l_warp), .l_grp(l_grp), .l_rd(l_rd),
		.l_data(l_data), .l_lanes(l_lanes), .l_wr(l_wr), .l_last(l_last), .l_sbe(l_sbe),
		.l_cls(l_cls),
		.dc_req_valid(dc_req_valid), .dc_req_ready(dc_req_ready), .dc_req_write(dc_req_write),
		.dc_req_line(dc_req_line), .dc_req_be(dc_req_be), .dc_req_wdata(dc_req_wdata),
		.dc_req_tag(dc_req_tag), .dc_rsp_valid(dc_rsp_valid), .dc_rsp_write(dc_rsp_write),
		.dc_rsp_tag(dc_rsp_tag), .dc_rsp_rdata(dc_rsp_rdata), .dc_rsp_error(dc_rsp_error),
		.at_valid(at_valid), .at_stage(), .at_ready(at_ready), .at_op(at_op), .at_addr(at_addr),
		.at_a(at_a), .at_b(at_b), .at_rsp_valid(at_rsp_valid), .at_old(at_old),
		.at_error(at_error), .dc_inv(dc_inv), .lsu_fault(lsu_fault),
		.lsu_fault_kind(lsu_fault_kind)
	);
	amb_mem #(.MEM_WORDS(1024)) mem (
		.clk(clk), .rst_n(rst_n), .req_valid(dc_req_valid), .req_ready(dc_req_ready),
		.req_write(dc_req_write), .req_line(dc_req_line), .req_be(dc_req_be),
		.req_wdata(dc_req_wdata), .req_tag(dc_req_tag), .rsp_valid(dc_rsp_valid),
		.rsp_write(dc_rsp_write), .rsp_tag(dc_rsp_tag), .rsp_rdata(dc_rsp_rdata),
		.rsp_error(dc_rsp_error)
	);

	integer reqs, wrsp, invs;
	integer faults = 0;
	always @(posedge clk)
		if (lsu_fault)
			faults = faults + 1;
	always @(posedge clk) begin
		if (dc_req_valid && dc_req_ready)
			reqs = reqs + 1;
		if (dc_rsp_valid && dc_rsp_write)
			wrsp = wrsp + 1;
		if (dc_inv)
			invs = invs + 1;
	end

	function [31:0] atom_ref;
		input [3:0] op;
		input [31:0] old, a, b;
		case (op)
		4'd0: atom_ref = old & a;
		4'd1: atom_ref = old | a;
		4'd2: atom_ref = old ^ a;
		4'd3: atom_ref = a;
		4'd4: atom_ref = old + a;
		4'd5: atom_ref = old - a;
		4'd6: atom_ref = $signed(old) > $signed(a) ? old : a;
		4'd7: atom_ref = $signed(old) < $signed(a) ? old : a;
		4'd8: atom_ref = old > a ? old : a;
		4'd9: atom_ref = old < a ? old : a;
		default: atom_ref = old == b ? a : old;
		endcase
	endfunction

	/* The atomic unit: random ready, the old value 2-5 cycles later. */
	integer seed, d;
	reg [31:0] old;
	always @(posedge clk) begin
		if (at_valid && at_ready) begin
			old = mem.peek({at_addr, 2'b00});
			mem.poke({at_addr, 2'b00}, atom_ref(at_op, old, at_a, at_b));
			at_ready <= 1'b0;
			for (d = 0; d < 2 + ($unsigned($random(seed)) % 4); d = d + 1)
				@(posedge clk);
			at_old <= old;
			at_rsp_valid <= 1'b1;
			@(posedge clk);
			at_rsp_valid <= 1'b0;
		end else
			at_ready <= ($random(seed) & 1) != 0;
	end

	reg [31:0] shadow [0:1023];
	reg swx = 1'b0;			/* the next load or sw is the .x form (sub 1) */
	reg is64;
	reg [DW-1:0] want_hi;
	reg [NPHYS-1:0] smask;		/* the lanes the access takes */
	integer i, l, n, err_c, err_s, err_a, err_e, err_x, lines, k;
	reg [DW-1:0] want;
	reg [26:0] seen [0:NPHYS-1];
	reg dup;

	task send;
		input [7:0] op;
		input [31:0] imm;
		begin
			@(negedge clk);
			x_uop = 0;
			x_uop[ATG_UOP_UNIT +: 4] = ATG_UNIT_LSU;
			x_uop[ATG_UOP_OP +: 8] = op;
			x_uop[ATG_UOP_IMM +: 32] = imm;
			x_uop[ATG_UOP_CLS +: 3] = ATG_CLS_M;
			x_uop[ATG_UOP_RD +: 7] = i % 60;
			x_uop[ATG_UOP_WRD] = op != ATG_LSU_SW;
			x_uop[ATG_UOP_SUB +: 5] = $unsigned($random(seed)) % 11;
			if (op == ATG_LSU_SW || op == ATG_LSU_LW || op == ATG_LSU_LD64)
				x_uop[ATG_UOP_SUB +: 5] = {4'd0, swx};
			x_warp = $random(seed);
			x_grp = $random(seed);
			x_last = $random(seed);
			x_sbe = $random(seed);
			x_valid = 1'b1;
			@(posedge clk);
			while (!x_ready)
				@(posedge clk);
			@(negedge clk);
			x_valid = 1'b0;
			x_uop[ATG_UOP_UNIT +: 4] = ATG_UNIT_ALU;
		end
	endtask

	task beat;
		output integer e;
		begin
			e = 0;
			n = 0;
			l_ready = ($random(seed) & 3) != 0;
			#1;
			while (!(l_valid && l_ready)) begin
				@(negedge clk);
				l_ready = ($random(seed) & 3) != 0;
				#1;
				n = n + 1;
				if (n > 2000) begin
					$display("FAIL atg_su_lsu: no beat");
					$finish;
				end
			end
			if (l_rd !== i % 60 || l_last !== x_last || l_sbe !== x_sbe ||
			    l_cls !== ATG_CLS_M || l_warp !== x_warp || l_grp !== x_grp)
				e = 1;
			@(negedge clk);
			l_ready = 1'b0;
		end
	endtask


	/* One beat of a load: rd, l_last and, on the given lanes, the data. */
	task lbeat;
		input [6:0] rd;
		input last;
		input [NPHYS-1:0] lanes;
		input [DW-1:0] data;
		output integer e;
		integer j;
		begin
			e = 0;
			n = 0;
			l_ready = 1'b1;
			#1;
			while (!l_valid) begin
				@(negedge clk);
				#1;
				n = n + 1;
				if (n > 2000) begin
					$display("FAIL atg_su_lsu: no beat");
					$finish;
				end
			end
			if (l_rd !== rd || l_last !== last || l_lanes !== lanes || l_wr !== 1'b1)
				e = 1;
			for (j = 0; j < NPHYS; j = j + 1)
				if (lanes[j] && l_data[j*32 +: 32] !== data[j*32 +: 32])
					e = 1;
			@(negedge clk);
			l_ready = 1'b0;
		end
	endtask

	/* A group of exec lanes 0 and 1 with lane 1 a helper or killed lane at
	 * `addr` (misaligned for op): the plain form does not look at it, the
	 * form with sub 1 faults. */
	task helper_align;
		input [7:0] op;
		input [31:0] addr;
		input x_form;
		integer f0, r0, j;
		begin
			x_mask = 0;
			x_mask[NPHYS-1:0] = 3;
			x_mask[2*NPHYS-1:NPHYS] = 1;
			x_a[0 +: 32] = 32'h100;
			x_a[32 +: 32] = addr;
			x_b[0 +: 32] = shadow[64];
			swx = x_form;
			f0 = faults;
			r0 = reqs;
			send(op, 0);
			n = 0;
			while (!l_valid && n < 2000) begin
				@(negedge clk);
				n = n + 1;
			end
			@(negedge clk);	/* the fault is a pulse in the beat's first cycle */
			if (faults - f0 != (x_form ? 1 : 0) || (x_form && lsu_fault_kind !== 8'd10) ||
			    (x_form && reqs != r0) || (x_form && l_wr !== 1'b0)) begin
				$display("FAIL atg_su_lsu: helper lane address, op %0d sub %0d: %0d faults", op,
					x_form, faults - f0);
				err_x = err_x + 1;
			end
			l_ready = 1'b1;
			j = 0;
			while (!x_ready && j < 2000) begin
				@(negedge clk);
				j = j + 1;
			end
			l_ready = 1'b0;
			@(negedge clk);
			swx = 1'b0;
		end
	endtask

	integer e;
	reg [3:0] aop;
	reg [31:0] imm;
	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		err_c = 0;
		err_s = 0;
		err_a = 0;
		err_e = 0;
		err_x = 0;
		reqs = 0;
		wrsp = 0;
		invs = 0;
		for (i = 0; i < 1024; i = i + 1) begin
			shadow[i] = $random(seed);
			mem.poke(4 * i, shadow[i]);
		end
		repeat (3) @(posedge clk);
		rst_n = 1'b1;
		/* coalesce (with §5.12 helper/killed lane suppression: side_mask <= EXEC) */
		for (i = 0; i < 300; i = i + 1) begin
			imm = ($unsigned($random(seed)) % 16) * 4 - 32;
			x_mask = $random(seed);
			x_mask[2*NPHYS-1:NPHYS] = x_mask[2*NPHYS-1:NPHYS] & x_mask[NPHYS-1:0];
			lines = 0;
			for (l = 0; l < NPHYS; l = l + 1) begin
				x_a[l*32 +: 32] = 32'h100 + ($unsigned($random(seed)) % (i % 4 == 0 ? 8 : 96)) * 4 + {$random(seed)} % 4 * 0;
				if (x_mask[NPHYS + l]) begin
					want[l*32 +: 32] = shadow[(x_a[l*32 +: 32] + imm) / 4];
					dup = 1'b0;
					for (k = 0; k < lines; k = k + 1)
						if (seen[k] == (x_a[l*32 +: 32] + imm) >> 5)
							dup = 1'b1;
					if (!dup) begin
						seen[lines] = (x_a[l*32 +: 32] + imm) >> 5;
						lines = lines + 1;
					end
				end else begin
					/* A helper or killed lane of lw gets 0 (spec/ghci-1.1.md section 12.8). */
					want[l*32 +: 32] = 32'd0;
				end
			end
			reqs = 0;
			send(ATG_LSU_LW, imm);
			beat(e);
			err_c = err_c + e;
			if (reqs != lines || l_lanes !== x_mask[NPHYS-1:0] || l_wr !== 1'b1) begin
				$display("FAIL atg_su_lsu: lw %0d: %0d requests for %0d lines", i, reqs, lines);
				err_c = err_c + 1;
			end
			for (l = 0; l < NPHYS; l = l + 1)
				if (x_mask[l] && l_data[l*32 +: 32] !== want[l*32 +: 32]) begin
					$display("FAIL atg_su_lsu: lw %0d lane %0d %h want %h", i, l,
						l_data[l*32 +: 32], want[l*32 +: 32]);
					err_c = err_c + 1;
				end
		end
		/* store */
		for (i = 0; i < 300; i = i + 1) begin
			imm = 0;
			x_mask = $random(seed);
			swx = $random(seed);
			smask = swx ? x_mask[NPHYS-1:0] : x_mask[2*NPHYS-1:NPHYS];
			for (l = 0; l < NPHYS; l = l + 1) begin
				x_a[l*32 +: 32] = 32'h200 + ($unsigned($random(seed)) % 64) * 4;
				x_b[l*32 +: 32] = $random(seed);
			end
			for (l = 0; l < NPHYS; l = l + 1)
				if (smask[l])
					shadow[x_a[l*32 +: 32] / 4] = x_b[l*32 +: 32];
			reqs = 0;
			wrsp = 0;
			send(ATG_LSU_SW, imm);
			beat(e);
			err_s = err_s + e;
			if (l_wr !== 1'b0 || l_lanes !== smask || wrsp != reqs) begin
				$display("FAIL atg_su_lsu: sw %0d: beat before the write responses", i);
				err_s = err_s + 1;
			end
		end
		for (i = 0; i < 1024; i = i + 1)
			if (mem.peek(4 * i) !== shadow[i]) begin
				if (err_s < 10)
					$display("FAIL atg_su_lsu: word %0d %h want %h", i, mem.peek(4 * i),
						shadow[i]);
				err_s = err_s + 1;
			end
		/* atom */
		for (i = 0; i < 200; i = i + 1) begin
			x_mask = $random(seed);
			for (l = 0; l < NPHYS; l = l + 1) begin
				x_a[l*32 +: 32] = 32'h300 + ($unsigned($random(seed)) % 8) * 4;
				x_b[l*32 +: 32] = $random(seed) % 100;
				x_c[l*32 +: 32] = $random(seed) % 4 == 0 ? shadow[x_a[l*32 +: 32] / 4] :
					$random(seed);
			end
			invs = 0;
			send(ATG_LSU_ATOM, 0);
			aop = x_uop[ATG_UOP_SUB +: 4];
			for (l = 0; l < NPHYS; l = l + 1)
				if (x_mask[NPHYS + l]) begin
					want[l*32 +: 32] = shadow[x_a[l*32 +: 32] / 4];
					shadow[x_a[l*32 +: 32] / 4] = atom_ref(aop, shadow[x_a[l*32 +: 32] / 4],
						x_b[l*32 +: 32], x_c[l*32 +: 32]);
				end
			beat(e);
			err_a = err_a + e;
			if (l_lanes !== x_mask[2*NPHYS-1:NPHYS] || l_wr !== 1'b1 ||
			    (x_mask[2*NPHYS-1:NPHYS] != 0 && invs != 1)) begin
				$display("FAIL atg_su_lsu: atom %0d beat/inv", i);
				err_a = err_a + 1;
			end
			for (l = 0; l < NPHYS; l = l + 1)
				if (x_mask[NPHYS + l] && l_data[l*32 +: 32] !== want[l*32 +: 32]) begin
					$display("FAIL atg_su_lsu: atom %0d op %0d lane %0d old %h want %h", i,
						aop, l, l_data[l*32 +: 32], want[l*32 +: 32]);
					err_a = err_a + 1;
				end
		end
		for (i = 0; i < 1024; i = i + 1)
			if (mem.peek(4 * i) !== shadow[i]) begin
				if (err_a < 10)
					$display("FAIL atg_su_lsu: atom word %0d %h want %h", i,
						mem.peek(4 * i), shadow[i]);
				err_a = err_a + 1;
			end
		/* lw.x, ld.64.x (sub 1): every EXEC lane loads; the plain lw and
		 * ld.64 load the side-effect lanes and give the others 0. */
		for (i = 0; i < 200; i = i + 1) begin
			x_mask = $random(seed);
			x_mask[2*NPHYS-1:NPHYS] = x_mask[2*NPHYS-1:NPHYS] & x_mask[NPHYS-1:0];
			swx = $random(seed);
			is64 = i[0];
			smask = swx ? x_mask[NPHYS-1:0] : x_mask[2*NPHYS-1:NPHYS];
			lines = 0;
			want = 0;
			want_hi = 0;
			for (l = 0; l < NPHYS; l = l + 1) begin
				x_a[l*32 +: 32] = 32'h100 + ($unsigned($random(seed)) % (i % 4 < 2 ? 4 : 48)) * 8 +
					(is64 ? 32'd0 : ($unsigned($random(seed)) % 2) * 4);
				if (smask[l]) begin
					want[l*32 +: 32] = shadow[x_a[l*32 +: 32] / 4];
					want_hi[l*32 +: 32] = shadow[x_a[l*32 +: 32] / 4 + 1];
					dup = 1'b0;
					for (k = 0; k < lines; k = k + 1)
						if (seen[k] == x_a[l*32 +: 32] >> 5)
							dup = 1'b1;
					if (!dup) begin
						seen[lines] = x_a[l*32 +: 32] >> 5;
						lines = lines + 1;
					end
				end
			end
			reqs = 0;
			send(is64 ? ATG_LSU_LD64 : ATG_LSU_LW, 0);
			lbeat(i % 60, is64 ? 1'b0 : x_last, x_mask[NPHYS-1:0], want, e);
			err_x = err_x + e;
			if (is64) begin
				lbeat(i % 60 + 1, x_last, x_mask[NPHYS-1:0], want_hi, e);
				err_x = err_x + e;
			end
			if (reqs != lines || e != 0) begin
				$display("FAIL atg_su_lsu: load %0d x %0d 64 %0d: %0d requests for %0d lines", i,
					swx, is64, reqs, lines);
				err_x = err_x + 1;
			end
		end
		swx = 1'b0;
		/* The address of a helper or killed lane is checked by the .x forms
		 * and sw.x only. */
		helper_align(ATG_LSU_LW, 32'h106, 1'b0);
		helper_align(ATG_LSU_LW, 32'h106, 1'b1);
		helper_align(ATG_LSU_LD64, 32'h104, 1'b0);
		helper_align(ATG_LSU_LD64, 32'h104, 1'b1);
		helper_align(ATG_LSU_SW, 32'h106, 1'b0);
		helper_align(ATG_LSU_SW, 32'h106, 1'b1);
		/* The two stores wrote lane 0's own word back. */
		/* empty, and fence */
		for (i = 0; i < 30; i = i + 1) begin
			x_mask = 0;
			reqs = 0;
			send(i % 3 == 0 ? ATG_LSU_LW : i % 3 == 1 ? ATG_LSU_SW : ATG_LSU_ATOM, 0);
			beat(e);
			err_e = err_e + e;
			if (reqs != 0) begin
				$display("FAIL atg_su_lsu: empty group made requests");
				err_e = err_e + 1;
			end
		end
		invs = 0;
		send(ATG_LSU_FENCE, 32'd4);
		send(ATG_LSU_FENCE, 32'd1);
		repeat (3) @(posedge clk);
		if (invs != 1 || l_valid) begin
			$display("FAIL atg_su_lsu: fence");
			err_e = err_e + 1;
		end
		/* 40-bit address atom.a64 upper-address capture */
		a40_x_uop = 0;
		a40_x_uop[ATG_UOP_UNIT +: 4] = ATG_UNIT_LSU;
		a40_x_uop[ATG_UOP_OP +: 8] = ATG_LSU_ATOM64;
		a40_x_uop[ATG_UOP_CLS +: 3] = ATG_CLS_M;
		a40_x_uop[ATG_UOP_WRD] = 1'b1;
		a40_x_uop[ATG_UOP_SUB +: 5] = 5'd4;
		a40_want_hi = 8'h12;
		a40_n = 0;
		for (l = 0; l < 4; l = l + 1) begin
			a40_x_a[l*32 +: 32] = 32'h1000 + 4 * l;
			a40_x_b[l*32 +: 32] = 32'd1;
			a40_x_c[l*32 +: 32] = 32'h12;
		end
		a40_x_mask = 8'hFF;
		@(negedge clk);
		a40_x_valid = 1'b1;
		@(posedge clk);
		while (!a40_x_ready) @(posedge clk);
		@(negedge clk);
		a40_x_valid = 1'b0;
		while (!a40_l_valid) @(posedge clk);
		@(posedge clk);
		if (a40_n != 4) begin
			$display("FAIL atg_su_lsu.atom40: first op count %0d want 4", a40_n);
			a40_err = a40_err + 1;
		end
		a40_want_hi = 8'h34;
		a40_n = 0;
		for (l = 0; l < 4; l = l + 1)
			a40_x_c[l*32 +: 32] = 32'h34;
		@(negedge clk);
		a40_x_valid = 1'b1;
		@(posedge clk);
		while (!a40_x_ready) @(posedge clk);
		@(negedge clk);
		a40_x_valid = 1'b0;
		while (!a40_l_valid) @(posedge clk);
		@(posedge clk);
		if (a40_n != 4) begin
			$display("FAIL atg_su_lsu.atom40: second op count %0d want 4", a40_n);
			a40_err = a40_err + 1;
		end
		/* Board shape (NPHYS=4, 64B line, 8b/16b=0): same-word store conflict (all 16 masks), sd64/ld64, CAS */
		for (bm = 0; bm < 16; bm = bm + 1) begin
			mem_board.poke(32'h040, 32'hDEAD_BEEF);
			bx_mask = {bm[3:0], bm[3:0]};
			b_want_lo = 32'hDEAD_BEEF;
			for (l = 0; l < 4; l = l + 1) begin
				bx_a[l*32 +: 32] = 32'h040;
				bx_b[l*32 +: 32] = 32'h1100_0000 + (bm << 8) + l;
				if (bm[l]) b_want_lo = bx_b[l*32 +: 32];
			end
			bsend(ATG_LSU_SW, 5'd0, 32'd0);
			while (!bl_valid) @(posedge clk);
			@(posedge clk);
			if (mem_board.peek(32'h040) !== b_want_lo) begin
				$display("FAIL atg_su_lsu.board sw mask=%b got=%h want=%h", bm[3:0], mem_board.peek(32'h040), b_want_lo);
				b_err = b_err + 1;
			end
		end
		/* Board shape sd64 same-64b-word conflict + ld64 readback */
		for (bm = 1; bm < 16; bm = bm + 1) begin
			mem_board.poke(32'h080, 32'h0);
			mem_board.poke(32'h084, 32'h0);
			bx_mask = {bm[3:0], bm[3:0]};
			b_want_lo = 32'h0;
			b_want_hi = 32'h0;
			for (l = 0; l < 4; l = l + 1) begin
				bx_a[l*32 +: 32] = 32'h080;
				bx_b[l*32 +: 32] = 32'hAA00_0000 + (bm << 8) + l;
				bx_c[l*32 +: 32] = 32'hBB00_0000 + (bm << 8) + l;
				if (bm[l]) begin
					b_want_lo = bx_b[l*32 +: 32];
					b_want_hi = bx_c[l*32 +: 32];
				end
			end
			bsend(ATG_LSU_SD64, 5'd0, 32'd0);
			while (!bl_valid) @(posedge clk);
			@(posedge clk);
			if (mem_board.peek(32'h080) !== b_want_lo || mem_board.peek(32'h084) !== b_want_hi) begin
				$display("FAIL atg_su_lsu.board sd64 mask=%b got=%h:%h want=%h:%h",
					bm[3:0], mem_board.peek(32'h084), mem_board.peek(32'h080), b_want_hi, b_want_lo);
				b_err = b_err + 1;
			end
		end
		bx_mask = 8'hFF;
		for (l = 0; l < 4; l = l + 1)
			bx_a[l*32 +: 32] = 32'h080;
		bsend(ATG_LSU_LD64, 5'd0, 32'd0);
		while (!bl_valid) @(posedge clk);
		bl_cap_lo = bl_data;
		@(posedge clk);
		while (!bl_valid) @(posedge clk);
		bl_cap_hi = bl_data;
		@(posedge clk);
		for (l = 0; l < 4; l = l + 1)
			if (bl_cap_lo[l*32 +: 32] !== b_want_lo || bl_cap_hi[l*32 +: 32] !== b_want_hi) begin
				$display("FAIL atg_su_lsu.board ld64 lane %0d", l);
				b_err = b_err + 1;
			end
		/* Board shape atom CAS (uses rcmp) */
		mem_board.poke(32'h0C0, 32'h1234_5678);
		bx_mask = 8'hFF;
		for (l = 0; l < 4; l = l + 1) begin
			bx_a[l*32 +: 32] = 32'h0C0;
			bx_b[l*32 +: 32] = 32'h9ABC_0000 + l;
			bx_c[l*32 +: 32] = (l == 0) ? 32'h1234_5678 : (32'h9ABC_0000 + l - 1);
		end
		bsend(ATG_LSU_ATOM, 5'd10, 32'd0);
		while (!bl_valid) @(posedge clk);
		@(posedge clk);
		if (mem_board.peek(32'h0C0) !== 32'h9ABC_0003) begin
			$display("FAIL atg_su_lsu.board CAS got=%h want=9abc0003", mem_board.peek(32'h0C0));
			b_err = b_err + 1;
		end
		/* Board shape random 64B line multi-lane stores & loads */
		for (bw = 0; bw < 40; bw = bw + 1) begin
			bx_mask = $random(seed);
			for (l = 0; l < 4; l = l + 1) begin
				bx_a[l*32 +: 32] = 32'h100 + ($unsigned($random(seed)) % 32) * 4;
				bx_b[l*32 +: 32] = $random(seed);
			end
			bsend(ATG_LSU_SW, 5'd0, 32'd0);
			while (!bl_valid) @(posedge clk);
			@(posedge clk);
		end
		if (err_c == 0) $display("PASS atg_su_lsu.coalesce");
		if (err_s == 0) $display("PASS atg_su_lsu.store");
		if (err_a == 0) $display("PASS atg_su_lsu.atom");
		if (err_x == 0) $display("PASS atg_su_lsu.loadx");
		if (err_e == 0) $display("PASS atg_su_lsu.empty");
		if (a40_err == 0) $display("PASS atg_su_lsu.atom40");
		if (b_err == 0) $display("PASS atg_su_lsu.board");
		if (err_c + err_s + err_a + err_e + err_x + a40_err + b_err == 0) $display("PASS atg_su_lsu");
		$finish;
	end

	initial begin
		#20000000;
		$display("FAIL atg_su_lsu timeout");
		$finish;
	end
endmodule

`default_nettype wire
