/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_core_tb: runs the RV32IM test programs of sim/tb/cpu/ (rv32i, rv32m,
 * irq, fault) on the 7-stage atg_cpu_core with a 2-cycle IMEM, 2-cycle DMEM at
 * 0x0002_0000, and a wq-protocol window I/O model at 0xF000_0000 (TOHOST 0x00,
 * IRQ_REQ 0x04, IRQ_ACK 0x08, FAILHOST 0x10).  In stall mode, random UOP-full
 * window stalls and random run drops are overlaid.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_core_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg run = 1'b1;
	reg irq = 1'b0;
	wire stopped;
	wire i_en;
	wire [31:0] i_addr;
	reg [31:0] i_rdata = 32'd0;
	wire m_en;
	wire [3:0] m_we;
	wire [31:0] m_addr, m_wdata;
	reg [31:0] m_rdata = 32'd0;
	wire w_req, w_write;
	wire [5:0] w_idx;
	wire [31:0] w_wdata;
	reg [31:0] w_rdata = 32'd0;
	reg wq_valid = 1'b0, wq_uop = 1'b0, uop_full = 1'b0;
	reg wq_ld_s1 = 1'b0, wq_ld_s2 = 1'b0;
	wire fault;
	wire [31:0] fault_pc;
	wire [31:0] curr_pc, curr_mepc;
	wire [3:0] curr_mcause;
	wire curr_in_irq, curr_faulted;

	integer seed = 1;
	integer errors = 0;
	integer e0, i, n;

	always #5 clk = !clk;

	atg_cpu_core dut (
		.clk(clk), .rst_n(rst_n), .run_rep({5{run}}), .run(run),
		.stopped(stopped), .irq(irq),
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.m_en(m_en), .m_we(m_we), .m_addr(m_addr), .m_wdata(m_wdata), .m_rdata(m_rdata),
		.w_req(w_req), .w_write(w_write), .w_idx(w_idx), .w_wdata(w_wdata),
		.w_rdata(w_rdata), .wq_valid(wq_valid), .wq_uop(wq_uop),
		.uop_full(uop_full), .wq_ld_s1(wq_ld_s1), .wq_ld_s2(wq_ld_s2),
		.fault(fault), .fault_pc(fault_pc),
		.curr_pc(curr_pc), .curr_mcause(curr_mcause), .curr_mepc(curr_mepc),
		.curr_in_irq(curr_in_irq), .curr_faulted(curr_faulted)
	);

	/* IMEM: 128 KiB, 2-cycle BRAM read latency. */
	reg [31:0] imem [0:32767];
	reg [31:0] imem_q = 32'd0;
	reg i_en_d1 = 1'b0;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			i_en_d1 <= 1'b0;
		else
			i_en_d1 <= i_en;
	end

	always @(posedge clk) begin
		if (i_en)
			imem_q <= imem[i_addr[16:2]];
		if (i_en_d1)
			i_rdata <= imem_q;
	end

	/* DMEM: 64 KiB, 2-cycle BRAM read-first latency matching atg_cpu_mem. */
	reg [31:0] dmem [0:16383];
	reg [31:0] dmem_q = 32'd0;
	reg m_en_d1 = 1'b0;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			m_en_d1 <= 1'b0;
		else
			m_en_d1 <= m_en;
	end

	always @(posedge clk) begin
		if (m_en) begin
			dmem_q <= dmem[m_addr[15:2]];
			if (m_we[0]) dmem[m_addr[15:2]][7:0]   <= m_wdata[7:0];
			if (m_we[1]) dmem[m_addr[15:2]][15:8]  <= m_wdata[15:8];
			if (m_we[2]) dmem[m_addr[15:2]][23:16] <= m_wdata[23:16];
			if (m_we[3]) dmem[m_addr[15:2]][31:24] <= m_wdata[31:24];
		end
		if (m_en_d1)
			m_rdata <= dmem_q;
	end

	/* Window wq model at 0xF000_0000: TOHOST (0x00), IRQ_REQ (0x04), IRQ_ACK (0x08), FAILHOST (0x10). */
	reg wq_wr_r = 1'b0;
	reg [5:0] wq_idx_r = 6'd0;
	reg [31:0] wq_wd_r = 32'd0;
	integer lat_mode = 0;	/* 0: no FIFO stall, 1: random window stalls */
	integer tohost = 0;
	integer failcode = 0;
	integer irq_at = -1;
	integer irq_reqs = 0;
	integer irq_entries = 0;
	integer cycles = 0;
	integer retired = 0;
	integer faults = 0;
	reg [31:0] last_fault_pc;

	wire wq_hold_m = wq_uop && uop_full;
	wire wq_busy_m = wq_hold_m || wq_ld_s1 || wq_ld_s2;

	always @(posedge clk) begin
		cycles = cycles + 1;
		if (!rst_n) begin
			wq_valid <= 1'b0;
			wq_wr_r  <= 1'b0;
			wq_uop   <= 1'b0;
			uop_full <= 1'b0;
			wq_ld_s1 <= 1'b0;
			wq_ld_s2 <= 1'b0;
			wq_idx_r <= 6'd0;
			wq_wd_r  <= 32'd0;
			w_rdata  <= 32'd0;
		end else begin
			/* Execute pending store in wq. */
			if (wq_valid && wq_wr_r && !wq_hold_m) begin
				case (wq_idx_r)
				6'h00: tohost = wq_wd_r;
				6'h04: begin
					tohost = -1;
					failcode = wq_wd_r;
				end
				6'h01: begin
					irq_at = cycles + wq_wd_r;
					irq_reqs = irq_reqs + 1;
				end
				6'h02: irq <= 1'b0;
				default: ;
				endcase
			end

			if (lat_mode)
				uop_full <= ($random(seed) & 3) == 0;
			else
				uop_full <= 1'b0;

			if (wq_ld_s1) begin
				wq_ld_s1 <= 1'b0;
				wq_ld_s2 <= 1'b1;
			end else if (wq_ld_s2) begin
				wq_ld_s2 <= 1'b0;
				wq_valid <= 1'b0;
				w_rdata  <= 32'd0;
			end else if (!wq_hold_m) begin
				if (w_req && !wq_busy_m) begin
					wq_valid <= 1'b1;
					wq_wr_r  <= w_write;
					wq_idx_r <= w_idx;
					wq_wd_r  <= w_wdata;
					wq_uop   <= w_write && lat_mode[0];
					wq_ld_s1 <= !w_write;
					wq_ld_s2 <= 1'b0;
				end else begin
					wq_valid <= 1'b0;
					wq_wr_r  <= 1'b0;
					wq_uop   <= 1'b0;
					wq_ld_s1 <= 1'b0;
					wq_ld_s2 <= 1'b0;
				end
			end
		end

		if (cycles == irq_at) begin
			irq <= 1'b1;
			irq_at = -1;
		end
		if (rst_n && (dut.w_valid || dut.md_wb || dut.d_do_fence || dut.d_do_mret || dut.d_do_wfi_nop))
			retired = retired + 1;
		if (rst_n && dut.d_take_irq) begin
			irq_entries = irq_entries + 1;
			if (dut.in_irq) begin
				$display("FAIL nested interrupt");
				errors = errors + 1;
			end
		end
		if (fault) begin
			faults = faults + 1;
			last_fault_pc = fault_pc;
		end
		if (rst_n && stopped && (m_en || w_req) && dut.pipe_empty) begin
			$display("FAIL access issued while stopped");
			errors = errors + 1;
		end
	end

	/* After an interrupt is taken the next fetch is the vector. */
	always @(posedge clk) begin
		if (rst_n && dut.d_take_irq) begin
			@(negedge clk);
			if (dut.u_fetch.pc_f != 32'h10) begin
				$display("FAIL interrupt did not enter at 0x10 (pc %h)", dut.u_fetch.pc_f);
				errors = errors + 1;
			end
		end
	end

	/* run toggling: 0 off, else drop run for random spells. */
	integer run_mode = 0;
	integer run_low = 0;

	always @(negedge clk) begin
		if (run_mode && rst_n) begin
			if (run && ($random(seed) & 63) == 0)
				run = 1'b0;
			else if (!run && ($random(seed) & 15) == 0)
				run = 1'b1;
		end
		if (!run)
			run_low = run_low + 1;
		else
			run_low = 0;
		if (run_low == 40 && !stopped) begin
			$display("FAIL not stopped 40 cycles after run = 0");
			errors = errors + 1;
		end
	end

	task load;
		input [8*64-1:0] name;
		reg [8*96-1:0] f;
		reg [31:0] w;
		integer fd;
		begin
			for (i = 0; i < 32768; i = i + 1)
				imem[i] = 32'd0;
			for (i = 0; i < 16384; i = i + 1)
				dmem[i] = 32'd0;
			for (i = 1; i < 32; i = i + 1)
				dut.rf[i] = $random(seed);
			$sformat(f, "sim/tb/cpu/%0s.imem.hex", name);
			fd = $fopen(f, "r");
			for (i = 0; i < 32768 && $fscanf(fd, "%h", w) == 1; i = i + 1)
				imem[i] = w;
			$fclose(fd);
			$sformat(f, "sim/tb/cpu/%0s.dmem.hex", name);
			fd = $fopen(f, "r");
			for (i = 0; i < 16384 && $fscanf(fd, "%h", w) == 1; i = i + 1)
				dmem[i] = w;
			$fclose(fd);
		end
	endtask

	task reset;
		begin
			@(negedge clk);
			rst_n = 1'b0;
			irq = 1'b0;
			irq_at = -1;
			tohost = 0;
			faults = 0;
			repeat (3) @(negedge clk);
			cycles = 0;
			retired = 0;
			irq_reqs = 0;
			irq_entries = 0;
			rst_n = 1'b1;
		end
	endtask

	task go;
		input [8*64-1:0] name;
		input integer limit;
		begin
			reset;
			n = 0;
			while (tohost == 0 && n < limit && faults == 0) begin
				@(negedge clk);
				n = n + 1;
			end
			if (tohost != 1) begin
				$display("FAIL %0s: tohost %0d (failed check %0d) faults %0d pc %h after %0d cycles",
					name, tohost, failcode, faults, curr_pc, n);
				errors = errors + 1;
			end
		end
	endtask

	reg [31:0] fpc [0:10];

	initial begin
		if ($value$plusargs("seed=%d", seed))
			;
		e0 = errors;
		load("rv32i");
		go("rv32i", 200000);
		$display("info: rv32i %0d instructions in %0d cycles", retired, cycles);
		if (errors == e0)
			$display("PASS atg_cpu_core.rv32i");
		e0 = errors;
		load("rv32m");
		go("rv32m", 400000);
		$display("info: rv32m %0d instructions in %0d cycles", retired, cycles);
		if (errors == e0)
			$display("PASS atg_cpu_core.rv32m");
		e0 = errors;
		for (lat_mode = 0; lat_mode < 2; lat_mode = lat_mode + 1) begin
			load("irq");
			go("irq", 100000);
			if (irq_entries != irq_reqs || irq_reqs != 42) begin
				$display("FAIL irq: %0d requests, %0d entries", irq_reqs, irq_entries);
				errors = errors + 1;
			end
		end
		lat_mode = 0;
		if (errors == e0)
			$display("PASS atg_cpu_core.irq");
		e0 = errors;
		for (i = 0; i < 11; i = i + 1)
			fpc[i] = 32'h100 + 16 * i;
		fpc[7] = 32'h0002_0000;
		fpc[10] = 32'h1A4;
		for (n = 0; n < 11; n = n + 1) begin
			load("fault");
			dmem[0] = n;
			reset;
			i = 0;
			while (faults == 0 && i < 1000) begin
				@(negedge clk);
				i = i + 1;
			end
			repeat (50) @(negedge clk);
			if (faults != 1 || last_fault_pc != fpc[n] || !stopped || i_en || m_en || w_req ||
				tohost != 0) begin
				$display("FAIL fault case %0d: faults %0d pc %h want %h stopped %b tohost %0d",
					n, faults, last_fault_pc, fpc[n], stopped, tohost);
				errors = errors + 1;
			end
		end
		if (errors == e0)
			$display("PASS atg_cpu_core.fault");
		e0 = errors;
		lat_mode = 1;
		run_mode = 1;
		load("rv32i");
		go("rv32i", 600000);
		load("rv32m");
		go("rv32m", 1200000);
		run_mode = 0;
		run = 1'b1;
		load("irq");
		go("irq", 200000);
		lat_mode = 0;
		if (errors == e0)
			$display("PASS atg_cpu_core.stall");
		if (errors == 0)
			$display("PASS atg_cpu_core");
		$finish;
	end
endmodule

`default_nettype wire
