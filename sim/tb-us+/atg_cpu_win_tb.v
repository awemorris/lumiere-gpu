/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_win_tb: drives atg_cpu_win's wq port like the 7-stage core's M1 stage
 * with sub-bus models, a 3-cycle KU STATE model, and a ring model for
 * v_valid/v_done.  decode: window and sub-bus accesses return the right values
 * with the right timing (including back-to-back STATE_IDX -> STATE_DATA).
 * uop: the FIFO fills, a full FIFO stalls (stall = 1) and the dwords come out
 * in order with their last bits.  packet: PKT_* reflect v_*, DONE waits for the
 * FIFO to drain and pulses v_done once.  side: UOP_SELF and pkt_slot travel on
 * fw_side.  irq: the three causes and IRQ_EN.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_win_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg w_req = 1'b0, w_write = 1'b0;
	reg [5:0] w_idx = 6'd0;
	reg [31:0] w_wdata = 32'd0;
	wire [31:0] w_rdata;
	wire wq_valid, wq_uop, uop_full, wq_ld_s1, wq_ld_s2;
	wire sb_we, sb_re;
	wire [5:0] sb_idx;
	wire [35:0] sb_idx_rep;
	wire [31:0] sb_wdata, sb_wdata_fw;
	wire [31:0] dma_rdata = sb_re && sb_idx == 6'h13 ? 32'h0000_0D13 : 32'd0;
	wire [31:0] fw_rdata = sb_re && sb_idx == 6'h22 ? 32'h0000_F022 : 32'd0;
	reg v_valid = 1'b0;
	reg [31:0] v_addr = 0;
	reg [15:0] v_dwords = 0;
	reg [7:0] v_tag = 0;
	wire v_done;
	wire fw_valid, fw_last, fw_active;
	reg fw_ready = 1'b0;
	wire [6:0] fw_side;
	wire [5:0] pkt_slot;
	reg [5:0] v_slot = 6'd0;
	reg [6:0] pop_side [0:63];
	wire [31:0] fw_data;
	wire [9:0] st_ridx;
	reg [9:0] st_ridx_d1 = 10'd0;
	reg [31:0] st_q = 32'd0;
	reg [31:0] st_rdata = 32'd0;
	reg [31:0] fence_last = 32'h0FE0_0001;
	reg fence_ev = 1'b0;
	reg halt_req = 1'b0;
	wire irq, ev_result, stall;
	wire wdt_hold_fw, fw_prot_zero_done;

	integer seed = 1;
	integer errors = 0;
	integer e0, i, n, lat, p0;
	integer sb_writes = 0;
	integer v_dones = 0;
	integer results = 0;
	integer stalls = 0;
	reg [5:0] last_sb_idx;
	reg [31:0] last_sb_data;
	reg [31:0] rd;
	reg [31:0] pop_data [0:63];
	reg pop_last [0:63];
	integer pops = 0;

	always #5 clk = !clk;

	atg_cpu_win dut (
		.clk(clk), .rst_n(rst_n),
		.w_req(w_req), .w_write(w_write), .w_idx(w_idx), .w_wdata(w_wdata),
		.w_rdata(w_rdata), .wq_valid(wq_valid), .wq_uop(wq_uop),
		.uop_full(uop_full), .wq_ld_s1(wq_ld_s1), .wq_ld_s2(wq_ld_s2),
		.sb_we(sb_we), .sb_re(sb_re), .sb_idx(sb_idx), .sb_idx_rep(sb_idx_rep),
		.sb_wdata(sb_wdata), .sb_wdata_fw(sb_wdata_fw),
		.dma_rdata(dma_rdata), .fw_rdata(fw_rdata),
		.v_valid(v_valid), .v_addr(v_addr), .v_addr_hi(32'd0),
		.v_dwords(v_dwords), .v_tag(v_tag), .v_hdr(32'd0), .bind_epoch(32'd0),
		.v_done(v_done),
		.fw_valid(fw_valid), .fw_ready(fw_ready), .fw_data(fw_data),
		.fw_last(fw_last), .fw_active(fw_active), .fw_side(fw_side),
		.v_slot(v_slot), .pkt_slot(pkt_slot),
		.st_ridx(st_ridx), .st_rdata(st_rdata), .fence_last(fence_last),
		.fence_ev(fence_ev), .halt_req(halt_req), .irq(irq),
		.ev_result(ev_result), .stall(stall),
		.wdt_hold_fw(wdt_hold_fw), .fw_prot_zero_done(fw_prot_zero_done)
	);

	/* 3-cycle KU STATE model (b_ridx_r -> b_q -> b_q_pipe) and event counters. */
	always @(posedge clk) begin
		st_ridx_d1 <= st_ridx;
		st_q       <= {23'h5A5A5A, st_ridx_d1[8:0]};
		st_rdata   <= st_q;
		if (sb_we) begin
			sb_writes = sb_writes + 1;
			last_sb_idx = sb_idx;
			last_sb_data = sb_wdata;
		end
		if (v_done)
			v_dones = v_dones + 1;
		if (ev_result)
			results = results + 1;
		if (stall)
			stalls = stalls + 1;
		if (fw_valid && fw_ready) begin
			pop_data[pops] = fw_data;
			pop_last[pops] = fw_last;
			pop_side[pops] = fw_side;
			pops = pops + 1;
		end
	end

	/* One window access through wq.  Stores take 1 cycle in M1 (+ wait while
	 * wq is stalled on a full UOP FIFO) and execute at t+1.  Loads enter wq at
	 * t, wait s1/s2 (2 stall cycles), capture STATE_DATA at M2 (t+3), and return
	 * w_rdata in W (t+4). */
	task access;
		input w;
		input [31:0] a;
		input [31:0] data;
		begin
			@(negedge clk);
			w_req = 1'b1;
			w_write = w;
			w_idx = a[7:2];
			w_wdata = data;
			lat = 1;
			#1;
			while ((wq_uop && uop_full) || wq_ld_s1 || wq_ld_s2) begin
				@(negedge clk);
				#1;
				lat = lat + 1;
			end
			@(posedge clk);
			#1;
			w_req = 1'b0;
			if (!w) begin
				/* Wait s1 (t+1), s2 (t+2), M2 (t+3); sample W (t+4). */
				repeat (3) @(posedge clk);
				#1;
				rd = w_rdata;
				lat = lat + 3;
			end else begin
				/* Wait t+1 execution edge so effects are visible to TB checks. */
				@(posedge clk);
				#1;
			end
		end
	endtask

	/* Back-to-back store at t followed immediately by load at t+1 (M1). */
	task b2b_store_load;
		input [5:0] s_idx;
		input [31:0] s_data;
		input [5:0] l_idx;
		begin
			@(negedge clk);
			w_req = 1'b1;
			w_write = 1'b1;
			w_idx = s_idx;
			w_wdata = s_data;
			@(posedge clk);
			@(negedge clk);
			w_req = 1'b1;
			w_write = 1'b0;
			w_idx = l_idx;
			w_wdata = 32'd0;
			@(posedge clk);
			#1;
			w_req = 1'b0;
			repeat (3) @(posedge clk);
			#1;
			rd = w_rdata;
		end
	endtask

	task expect;
		input [8*24-1:0] what;
		input [31:0] got;
		input [31:0] want;
		begin
			if (got !== want) begin
				$display("FAIL %0s: %h want %h", what, got, want);
				errors = errors + 1;
			end
		end
	endtask

	localparam [31:0] WIN = 32'hF000_0000;

	initial begin
		if ($value$plusargs("seed=%d", seed))
			;
		repeat (3) @(negedge clk);
		rst_n = 1'b1;

		/* decode */
		e0 = errors;
		access(1, WIN + 4 * 6'h10, 32'hAB);	/* DMA_AMB */
		expect("sb idx", last_sb_idx, 6'h10);
		expect("sb data", last_sb_data, 32'hAB);
		expect("sb lat", lat, 1);
		access(0, WIN + 4 * 6'h13, 0);
		expect("sb dma read", rd, 32'h0D13);
		expect("sb rd lat", lat, 4);
		access(0, WIN + 4 * 6'h22, 0);
		expect("sb fw read", rd, 32'hF022);
		expect("sb writes", sb_writes, 1);
		access(0, WIN + 4 * 6'h09, 0);
		expect("FENCE_LAST", rd, 32'h0FE0_0001);
		access(0, WIN + 4 * 6'h0A, 0);
		n = rd;
		access(0, WIN + 4 * 6'h0A, 0);
		if (rd - n < 3 || rd - n > 6) begin
			$display("FAIL CYCLE %0d then %0d", n, rd);
			errors = errors + 1;
		end
		/* Back-to-back STATE_IDX -> STATE_DATA against 3-cycle KU STATE model. */
		b2b_store_load(6'h07, 32'h1E3, 6'h08);
		expect("st_ridx", st_ridx, 9'h1E3);
		expect("STATE_DATA b2b", rd, {23'h5A5A5A, 9'h1E3});
		access(0, WIN + 4 * 6'h08, 0);
		expect("STATE_DATA", rd, {23'h5A5A5A, 9'h1E3});
		expect("STATE_DATA lat", lat, 4);
		access(0, WIN + 4 * 6'h0E, 0);
		expect("own unused", rd, 0);
		expect("sb writes 2", sb_writes, 1);
		if (errors == e0)
			$display("PASS atg_cpu_win.decode");

		/* uop: fill 16 with fw_ready = 0, the 17th stalls in wq, 18th stalls M1. */
		e0 = errors;
		access(0, WIN + 4 * 6'h06, 0);
		expect("UOP_FREE empty", rd, 16);
		for (i = 0; i < 16; i = i + 1)
			access(1, WIN + 4 * ((i % 4 == 3) ? 6'h05 : 6'h04), 32'hC000_0000 + i);
		access(0, WIN + 4 * 6'h06, 0);
		expect("UOP_FREE full", rd, 0);
		expect("stalls before", stalls, 0);
		/* 17th enters wq at t and waits there while FIFO is full (stall = 1). */
		@(negedge clk);
		w_req = 1'b1; w_write = 1'b1; w_idx = 6'h05; w_wdata = 32'hC000_0010;
		@(posedge clk);
		#1;
		w_req = 1'b0;
		repeat (6) @(negedge clk);
		if (!stall) begin
			$display("FAIL no stall on a full FIFO");
			errors = errors + 1;
		end
		/* 18th window op in M1 must wait while wq holds UOP on full FIFO. */
		fork
			access(0, WIN + 4 * 6'h06, 0);
			begin
				repeat (4) @(negedge clk);
				fw_ready = 1'b1;
			end
		join
		if (lat < 6) begin
			$display("FAIL full FIFO M1 wait answered after %0d cycles", lat);
			errors = errors + 1;
		end
		/* Drain: 17 dwords in order. */
		while (pops < 17)
			@(negedge clk);
		fw_ready = 1'b0;
		for (n = 0; n < 17; n = n + 1) begin
			expect("uop data", pop_data[n], 32'hC000_0000 + n);
			expect("uop last", pop_last[n], (n % 4 == 3) || n == 16);
		end
		#1;
		expect("drained", fw_valid, 0);
		if (errors == e0)
			$display("PASS atg_cpu_win.uop");

		/* packet */
		e0 = errors;
		access(0, WIN + 4 * 6'h02, 0);
		expect("no packet", rd[31], 0);
		expect("fw_active idle", fw_active, 0);
		@(negedge clk);
		v_valid = 1'b1;
		v_addr = 32'h0040_1004;
		v_dwords = 16'd37;
		v_tag = 8'h5C;
		access(0, WIN + 4 * 6'h00, 0);
		expect("PKT_ADDR", rd, 32'h0040_1004);
		access(0, WIN + 4 * 6'h01, 0);
		expect("PKT_DWORDS", rd, 37);
		access(0, WIN + 4 * 6'h02, 0);
		expect("PKT_INFO", rd, 32'h8000_005C);
		expect("fw_active", fw_active, 1);
		access(1, WIN + 4 * 6'h04, 32'hAAAA_0001);
		access(1, WIN + 4 * 6'h05, 32'hAAAA_0002);
		access(1, WIN + 4 * 6'h03, 0);	/* DONE with 2 uops waiting */
		repeat (5) @(negedge clk);
		expect("v_done early", v_dones, 0);
		expect("fw_active held", fw_active, 1);
		access(0, WIN + 4 * 6'h02, 0);
		expect("PKT_INFO in DONE wait", rd[31], 0);
		expect("fw_active in DONE wait", fw_active, 1);
		@(negedge clk);
		fw_ready = 1'b1;
		repeat (2) @(negedge clk);
		fw_ready = 1'b0;
		repeat (2) @(negedge clk);
		expect("v_done once", v_dones, 1);
		access(0, WIN + 4 * 6'h02, 0);
		expect("after DONE", rd[31], 0);
		expect("fw_active after", fw_active, 0);
		@(negedge clk);
		v_valid = 1'b0;
		@(negedge clk);
		v_valid = 1'b1;
		v_tag = 8'h5D;
		access(0, WIN + 4 * 6'h02, 0);
		expect("next packet", rd, 32'h8000_005D);
		access(1, WIN + 4 * 6'h03, 0);	/* DONE, FIFO empty */
		repeat (4) @(negedge clk);
		expect("v_done 2", v_dones, 2);
		v_valid = 1'b0;
		access(1, WIN + 4 * 6'h03, 0);	/* DONE without a packet: ignored */
		repeat (3) @(negedge clk);
		expect("v_done 3", v_dones, 2);
		if (errors == e0)
			$display("PASS atg_cpu_win.packet");

		/* side: UOP_SELF and pkt_slot on fw_side. */
		e0 = errors;
		p0 = pops;
		access(1, WIN + 4 * 6'h32, 1);	/* UOP_SELF */
		access(1, WIN + 4 * 6'h04, 32'hBBBB_0001);
		access(1, WIN + 4 * 6'h05, 32'hBBBB_0002);
		access(1, WIN + 4 * 6'h05, 32'hBBBB_0003);
		@(negedge clk);
		v_valid = 1'b1;
		v_tag = 8'h60;
		v_slot = 6'd7;
		access(0, WIN + 4 * 6'h02, 0);	/* take it */
		v_slot = 6'd0;
		expect("pkt_slot", pkt_slot, 7);
		access(1, WIN + 4 * 6'h04, 32'hBBBB_0004);
		access(1, WIN + 4 * 6'h32, 1);
		access(1, WIN + 4 * 6'h05, 32'hBBBB_0005);
		access(1, WIN + 4 * 6'h03, 0);	/* DONE */
		@(negedge clk);
		fw_ready = 1'b1;
		repeat (8) @(negedge clk);
		fw_ready = 1'b0;
		expect("pkt_slot after DONE", pkt_slot, 0);
		v_valid = 1'b0;
		expect("side pops", pops - p0, 5);
		expect("side 1", pop_side[p0], {1'b1, 6'd0});
		expect("side 2", pop_side[p0 + 1], {1'b1, 6'd0});
		expect("side 3", pop_side[p0 + 2], {1'b0, 6'd0});
		expect("side 4", pop_side[p0 + 3], {1'b0, 6'd7});
		expect("side 5", pop_side[p0 + 4], {1'b1, 6'd7});
		if (errors == e0)
			$display("PASS atg_cpu_win.side");

		/* irq */
		e0 = errors;
		access(0, WIN + 4 * 6'h0D, 0);
		expect("IRQ_EN reset", rd, 0);
		@(negedge clk);
		v_valid = 1'b1;
		fence_ev = 1'b1;
		halt_req = 1'b1;
		@(negedge clk);
		fence_ev = 1'b0;
		#1;
		expect("masked", irq, 0);
		access(0, WIN + 4 * 6'h0C, 0);
		expect("IRQ causes", rd, 7);
		access(1, WIN + 4 * 6'h0D, 1);
		expect("packet irq", irq, 1);
		access(0, WIN + 4 * 6'h02, 0);	/* take the packet */
		#1;
		expect("taken", irq, 0);
		access(1, WIN + 4 * 6'h0D, 2);
		expect("fence irq", irq, 1);
		access(1, WIN + 4 * 6'h0C, 2);	/* W1C */
		#1;
		expect("fence cleared", irq, 0);
		access(1, WIN + 4 * 6'h0D, 4);
		expect("halt irq", irq, 1);
		@(negedge clk);
		halt_req = 1'b0;
		#1;
		expect("halt gone", irq, 0);
		access(1, WIN + 4 * 6'h0D, 7);
		access(0, WIN + 4 * 6'h0C, 0);
		expect("IRQ after", rd, 0);
		access(1, WIN + 4 * 6'h03, 0);
		@(negedge clk);
		v_valid = 1'b0;
		@(negedge clk);
		v_valid = 1'b1;
		#1;
		expect("new packet irq", irq, 1);
		access(1, WIN + 4 * 6'h0B, 0);	/* RESULT */
		repeat (3) @(negedge clk);
		expect("ev_result", results, 1);
		if (errors == e0)
			$display("PASS atg_cpu_win.irq");
		if (errors == 0)
			$display("PASS atg_cpu_win");
		$finish;
	end

	initial begin
		#2000000;
		$display("FAIL timeout");
		$finish;
	end
endmodule

`default_nettype wire
