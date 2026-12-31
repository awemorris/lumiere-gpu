/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_tlb_tb;
	reg clk = 1'b0;
	always #5 clk = ~clk;

	localparam ADDR_W = 40;
	localparam VA_BITS = 32;
	localparam PA_BITS = 40;
	localparam LINE_BYTES = 64;
	localparam LINE_SHIFT = 6;
	localparam VRAM_AW = 40;
	localparam RW = 3;
	localparam SETS = 16;
	localparam WAYS = 4;
	localparam MQ_DEPTH = 4;

	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LAW = VRAM_AW - LINE_SHIFT;
	localparam HW = 20 + RW + LAW + LINE_BYTES + 7;
	localparam EXTHW = HW + 10;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam PG_OFF_BITS = 12 - LINE_SHIFT;
	localparam PPN_W = PA_BITS - 12;

	reg rst_n;
	reg flush;
	reg a_full;
	reg [LINE_BITS-1:0] a_head;
	reg [LINE_BITS-1:0] a_data;
	reg a_ap;
	wire a_take;

	reg [ADDR_W-1:0] aperture_base;
	reg [ADDR_W-1:0] aperture_limit;

	wire o_valid;
	wire [LINE_BITS-1:0] o_head;
	wire [LINE_BITS-1:0] o_data;
	wire o_ap;
	wire o_tlb_fault;
	reg o_take;

	wire mmu_req_valid;
	wire [3:0] mmu_req_session;
	wire [VA_BITS-1:0] mmu_req_va;
	wire [1:0] mmu_req_type;
	wire [7:0] mmu_req_client;
	wire mmu_req_perm_viol;
	reg mmu_req_ready;
	reg mmu_rsp_valid;
	reg [PPN_W-1:0] mmu_rsp_ppn;
	reg [5:0] mmu_rsp_flags;
	reg mmu_rsp_coherent;
	reg mmu_rsp_fault;

	reg tlb_flush_valid;
	reg tlb_flush_all;
	reg [3:0] tlb_flush_session;
	wire tlb_flush_done;
	wire tlb_idle;

	atg_mc_tlb #(
		.ADDR_W(ADDR_W), .VA_BITS(VA_BITS), .PA_BITS(PA_BITS),
		.LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.VRAM_AW(VRAM_AW), .RW(RW),
		.SETS(SETS), .WAYS(WAYS), .MQ_DEPTH(MQ_DEPTH)
	) dut (
		.clk(clk), .rst_n(rst_n), .flush(flush),
		.a_full(a_full), .a_head(a_head), .a_data(a_data), .a_ap(a_ap), .a_take(a_take),
		.aperture_base(aperture_base), .aperture_limit(aperture_limit),
		.o_valid(o_valid), .o_head(o_head), .o_data(o_data), .o_ap(o_ap),
		.o_tlb_fault(o_tlb_fault), .o_take(o_take),
		.mmu_req_valid(mmu_req_valid), .mmu_req_session(mmu_req_session),
		.mmu_req_va(mmu_req_va), .mmu_req_type(mmu_req_type),
		.mmu_req_client(mmu_req_client), .mmu_req_perm_viol(mmu_req_perm_viol),
		.mmu_req_ready(mmu_req_ready),
		.mmu_rsp_valid(mmu_rsp_valid), .mmu_rsp_ppn(mmu_rsp_ppn),
		.mmu_rsp_flags(mmu_rsp_flags), .mmu_rsp_coherent(mmu_rsp_coherent),
		.mmu_rsp_fault(mmu_rsp_fault),
		.tlb_flush_valid(tlb_flush_valid), .tlb_flush_all(tlb_flush_all),
		.tlb_flush_session(tlb_flush_session), .tlb_flush_done(tlb_flush_done),
		.tlb_idle(tlb_idle)
	);

	integer errors = 0;

	function [LINE_BITS-1:0] mk_head;
		input [7:0] client;
		input [7:0] tag;
		input write;
		input [3:0] session;
		input [1:0] exec_type;
		input virt;
		input [VA_BITS-1:0] addr;
		begin
			mk_head = {LINE_BITS{1'b0}};
			mk_head[1] = write;
			mk_head[11:4] = tag;
			mk_head[19:12] = client;
			mk_head[20 + RW +: LAW] = {{(LAW - (VA_BITS - LINE_SHIFT)){1'b0}}, addr[VA_BITS-1:LINE_SHIFT]};
			mk_head[EXTHW +: 4] = session;
			mk_head[EXTHW + 4 +: 2] = exec_type;
			mk_head[EXTHW + 8] = virt;
		end
	endfunction

	task check;
		input cond;
		input [8*64-1:0] msg;
		begin
			if (!cond) begin
				$display("FAIL: %0s (time=%0t)", msg, $time);
				errors = errors + 1;
			end
		end
	endtask

	task tick;
		begin
			@(posedge clk);
			#1;
		end
	endtask

	integer mmu_req_cnt;

	initial begin
		rst_n = 1'b0;
		flush = 1'b0;
		a_full = 1'b0;
		a_head = {LINE_BITS{1'b0}};
		a_data = {LINE_BITS{1'b0}};
		a_ap = 1'b1;
		aperture_base = 40'h0000_000000;
		aperture_limit = 40'h0001_000000;
		o_take = 1'b1;
		mmu_req_ready = 1'b1;
		mmu_rsp_valid = 1'b0;
		mmu_rsp_ppn = {PPN_W{1'b0}};
		mmu_rsp_flags = 6'd0;
		mmu_rsp_coherent = 1'b0;
		mmu_rsp_fault = 1'b0;
		tlb_flush_valid = 1'b0;
		tlb_flush_all = 1'b0;
		tlb_flush_session = 4'd0;
		mmu_req_cnt = 0;

		tick;
		tick;
		rst_n = 1'b1;
		tick;

		check(tlb_idle === 1'b1, "initial tlb_idle");

		/* Test 1: Miss enqueue, then physical bypass ahead of stalled MQ */
		mmu_req_ready = 1'b0;
		a_full = 1'b1;
		a_head = mk_head(8'd1, 8'h10, 1'b0, 4'd2, 2'd0, 1'b1, 32'h0001_2040);
		#1;
		check(a_take === 1'b1, "miss enqueues into MQ");
		tick;
		/* Now MQ has 1 pending miss, wait 1 cycle for mmu_req_valid */
		a_full = 1'b0;
		tick;
		check(mmu_req_valid === 1'b1 && mmu_req_session == 4'd2, "mmu_req_valid asserted");
		check(tlb_idle === 1'b0, "tlb_idle=0 with MQ entry");

		/* Send physical request while MMU is stalled */
		a_full = 1'b1;
		a_head = mk_head(8'd0, 8'hAA, 1'b0, 4'd0, 2'd0, 1'b0, 32'h0000_5000);
		#1;
		check(o_valid === 1'b1 && o_tlb_fault === 1'b0 && o_head[11:4] == 8'hAA && a_take === 1'b1,
			"physical bypasses stalled MQ");
		tick;
		a_full = 1'b0;
		tick;

		/* Let MMU accept and reply for VPN 0x00012 -> PPN 0x0000_020 */
		mmu_req_ready = 1'b1;
		tick;
		mmu_rsp_valid = 1'b1;
		mmu_rsp_ppn = 28'h0000020;
		mmu_rsp_flags = 6'b000111;	/* V=1, R=1, W=1 (bits [2:0] or [1:0] check below) */
		mmu_rsp_coherent = 1'b1;
		mmu_rsp_fault = 1'b0;
		tick;
		mmu_rsp_valid = 1'b0;
		#1;
		check(o_valid === 1'b1 && o_tlb_fault === 1'b0 && o_head[11:4] == 8'h10,
			"MQ entry drains after MMU reply");
		check(o_head[20 + RW + PG_OFF_BITS +: PPN_W] == 28'h0000020,
			"MQ translated PPN matches");
		check(o_head[EXTHW + 6] === 1'b1, "MQ coherent bit set");
		check(o_ap === 1'b1, "MQ aperture check ok");
		tick;
		check(tlb_idle === 1'b1, "tlb_idle=1 after MQ drains");

		/* Test 2: L1 Hit in 1 cycle */
		a_full = 1'b1;
		a_head = mk_head(8'd1, 8'h20, 1'b0, 4'd2, 2'd0, 1'b1, 32'h0001_2080);
		#1;
		check(o_valid === 1'b1 && a_take === 1'b1 && o_head[11:4] == 8'h20,
			"L1 hit translates immediately");
		check(o_head[20 + RW + PG_OFF_BITS +: PPN_W] == 28'h0000020,
			"L1 hit PPN matches");
		check(mmu_req_valid === 1'b0, "L1 hit does not call MMU");
		tick;
		a_full = 1'b0;
		tick;

		/* Test 3: Miss coalescing (2 requests to same session+VPN -> 1 MMU req) */
		mmu_req_cnt = 0;
		a_full = 1'b1;
		a_head = mk_head(8'd2, 8'h31, 1'b0, 4'd3, 2'd0, 1'b1, 32'h0002_4000);
		tick;
		a_head = mk_head(8'd3, 8'h32, 1'b0, 4'd3, 2'd0, 1'b1, 32'h0002_4040);
		tick;
		a_full = 1'b0;
		/* Wait a couple cycles and count mmu_req_valid & mmu_req_ready handshakes */
		repeat (3) begin
			if (mmu_req_valid && mmu_req_ready)
				mmu_req_cnt = mmu_req_cnt + 1;
			tick;
		end
		check(mmu_req_cnt == 1, "coalesced misses issue 1 MMU request");

		/* Reply once for both coalesced entries */
		mmu_rsp_valid = 1'b1;
		mmu_rsp_ppn = 28'h0000040;
		mmu_rsp_flags = 6'b000011;
		mmu_rsp_coherent = 1'b0;
		mmu_rsp_fault = 1'b0;
		tick;
		mmu_rsp_valid = 1'b0;
		#1;
		check(o_valid === 1'b1 && o_head[11:4] == 8'h31, "first coalesced entry drains");
		tick;
		#1;
		check(o_valid === 1'b1 && o_head[11:4] == 8'h32, "second coalesced entry drains");
		tick;
		check(tlb_idle === 1'b1, "tlb_idle after coalesced drain");

		/* Test 4: Same-{client, session, vpn} ordering while MQ entry is stalled at output */
		/* Flush session 3 first so 0x0002_4000 misses */
		tlb_flush_valid = 1'b1;
		tlb_flush_all = 1'b0;
		tlb_flush_session = 4'd3;
		tick;
		tlb_flush_valid = 1'b0;
		while (!tlb_flush_done) tick;

		a_full = 1'b1;
		a_head = mk_head(8'd2, 8'h41, 1'b0, 4'd3, 2'd0, 1'b1, 32'h0002_4000);
		tick;
		a_full = 1'b0;
		tick;
		/* Answer MMU while o_take=0 so entry stays in MQ */
		o_take = 1'b0;
		mmu_rsp_valid = 1'b1;
		mmu_rsp_ppn = 28'h0000041;
		mmu_rsp_flags = 6'b000001;
		mmu_rsp_coherent = 1'b0;
		mmu_rsp_fault = 1'b0;
		tick;
		mmu_rsp_valid = 1'b0;
		/* Now MQ has 0x41 ready, L1 is populated, o_take=0.
		 * Send second request 0x42 for SAME {client=2, session=3, vpn=0x00024} */
		a_full = 1'b1;
		a_head = mk_head(8'd2, 8'h42, 1'b0, 4'd3, 2'd0, 1'b1, 32'h0002_4040);
		#1;
		check(o_valid === 1'b1 && o_head[11:4] == 8'h41, "older MQ entry still at output, newer blocked");
		check(a_take === 1'b1, "newer same-key request enters MQ instead of bypassing");
		tick;
		a_full = 1'b0;
		o_take = 1'b1;
		#1;
		check(o_valid === 1'b1 && o_head[11:4] == 8'h41, "older 0x41 drains first");
		tick;
		/* 0x42 was queued as MQ_WAIT; answer its MMU request */
		while (!mmu_req_valid) tick;
		tick;
		mmu_rsp_valid = 1'b1;
		mmu_rsp_ppn = 28'h0000041;
		mmu_rsp_flags = 6'b000001;
		mmu_rsp_coherent = 1'b0;
		mmu_rsp_fault = 1'b0;
		tick;
		mmu_rsp_valid = 1'b0;
		#1;
		check(o_valid === 1'b1 && o_head[11:4] == 8'h42, "newer 0x42 drains second");
		tick;

		/* Test 5: L1 hit permission violation (write to read-only page) -> MMU -> o_tlb_fault */
		/* Session 3 VPN 0x00024 has flags=000011 (R=1, W=0). Send write! */
		a_full = 1'b1;
		a_head = mk_head(8'd2, 8'h50, 1'b1, 4'd3, 2'd0, 1'b1, 32'h0002_4000);
		tick;
		a_full = 1'b0;
		tick;
		check(mmu_req_valid === 1'b1 && mmu_req_perm_viol === 1'b1,
			"L1 perm violation forwarded to MMU with perm_viol=1");
		tick;
		mmu_rsp_valid = 1'b1;
		mmu_rsp_fault = 1'b1;
		tick;
		mmu_rsp_valid = 1'b0;
		mmu_rsp_fault = 1'b0;
		#1;
		check(o_valid === 1'b1 && o_tlb_fault === 1'b1 && o_head[11:4] == 8'h50,
			"fault response emitted with o_tlb_fault=1");
		tick;

		/* Test 6: In-flight miss + TLB flush -> stale re-query */
		a_full = 1'b1;
		a_head = mk_head(8'd4, 8'h60, 1'b0, 4'd5, 2'd0, 1'b1, 32'h0003_0000);
		tick;
		a_full = 1'b0;
		/* Wait for MMU request to be accepted */
		while (!(mmu_req_valid && mmu_req_ready)) tick;
		tick;
		/* Flush session 5 while miss is in flight */
		tlb_flush_valid = 1'b1;
		tlb_flush_all = 1'b0;
		tlb_flush_session = 4'd5;
		tick;
		tlb_flush_valid = 1'b0;
		/* Stale reply arrives */
		mmu_rsp_valid = 1'b1;
		mmu_rsp_ppn = 28'h0000099;
		mmu_rsp_flags = 6'b000011;
		mmu_rsp_fault = 1'b0;
		tick;
		mmu_rsp_valid = 1'b0;
		#1;
		check(o_valid === 1'b0, "stale reply must not complete request");
		/* Module must re-ask MMU */
		while (!mmu_req_valid) tick;
		check(mmu_req_valid === 1'b1 && mmu_req_session == 4'd5, "re-queries MMU after flush");
		tick;
		mmu_rsp_valid = 1'b1;
		mmu_rsp_ppn = 28'h00000AA;
		mmu_rsp_flags = 6'b000011;
		mmu_rsp_fault = 1'b0;
		tick;
		mmu_rsp_valid = 1'b0;
		#1;
		check(o_valid === 1'b1 && o_head[20 + RW + PG_OFF_BITS +: PPN_W] == 28'h00000AA,
			"fresh reply completes with new PPN");
		tick;

		if (errors == 0)
			$display("PASS atg_mc_tlb");
		else
			$display("FAIL atg_mc_tlb (%0d errors)", errors);
		$finish;
	end
endmodule

`default_nettype wire
