/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_dmem_tb: directed integration test of atg_cpu_core + atg_cpu_mem +
 * atg_cpu_win exercising back-to-back DMEM loads, store-to-load forwarding
 * through BRAM, load-use ALU dependencies, and sub-word loads (lw/lh/lhu/lb/lbu).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_dmem_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	wire i_en, d_valid, d_write, d_ready, fault, stopped;
	wire [31:0] i_addr, i_rdata, d_addr, d_wdata, d_rdata, fpc;
	wire [3:0] d_be;
	wire m_en;
	wire [3:0] m_we;
	wire [31:0] m_addr, m_wdata, m_rdata;

	atg_cpu_core core (
		.clk(clk), .rst_n(rst_n), .run(1'b1), .run_rep(5'h1F),
		.stopped(stopped), .irq(1'b0),
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.d_valid(d_valid), .d_write(d_write), .d_addr(d_addr),
		.d_wdata(d_wdata), .d_be(d_be), .d_ready(d_ready), .d_rdata(d_rdata),
		.fault(fault), .fault_pc(fpc),
		.curr_pc(), .curr_mcause(), .curr_mepc(), .curr_in_irq(), .curr_faulted()
	);

	atg_cpu_mem #(
		.IMEM_WORDS(8192), .DMEM_WORDS(4096),
		.IMEM_INIT("sim/tb/cpu/dmem_lat.imem.hex"),
		.DMEM_INIT("sim/tb/cpu/dmem_lat.dmem.hex")
	) mem (
		.clk(clk), .rst_n(rst_n),
		.i_en(i_en), .i_addr(i_addr), .i_rdata(i_rdata),
		.d_en(m_en), .d_we(m_we), .d_addr(m_addr), .d_wdata(m_wdata), .d_rdata(m_rdata),
		.x_en(1'b0), .x_we(1'b0), .x_imem(1'b0), .x_addr(32'd0), .x_wdata(32'd0), .x_rdata()
	);

	atg_cpu_win win (
		.clk(clk), .rst_n(rst_n),
		.d_valid(d_valid), .d_write(d_write), .d_addr(d_addr),
		.d_wdata(d_wdata), .d_be(d_be), .d_ready(d_ready), .d_rdata(d_rdata),
		.m_en(m_en), .m_we(m_we), .m_addr(m_addr), .m_wdata(m_wdata), .m_rdata(m_rdata),
		.sb_we(), .sb_re(), .sb_idx(), .sb_idx_rep(), .sb_wdata(), .sb_wdata_fw(),
		.dma_rdata(32'd0), .fw_rdata(32'd0),
		.v_valid(1'b0), .v_addr(32'd0), .v_addr_hi(32'd0), .v_dwords(16'd0),
		.v_tag(8'd0), .v_hdr(32'd0), .bind_epoch(32'd0), .v_done(),
		.fw_valid(), .fw_ready(1'b0), .fw_data(), .fw_last(), .fw_active(), .fw_side(),
		.v_slot(6'd0), .pkt_slot(),
		.st_ridx(), .st_rdata(32'd0), .fence_last(32'd0), .fence_ev(1'b0),
		.halt_req(1'b0), .irq(), .ev_result(), .stall()
	);

	reg [31:0] exp_val [0:9];
	reg [9:0]  seen = 10'd0;
	integer errors = 0;
	integer cyc = 0;

	initial begin
		exp_val[0] = 32'h11223344;
		exp_val[1] = 32'h55667788;
		exp_val[2] = 32'h99AABBCC;
		exp_val[3] = 32'hDDEEFF01;
		exp_val[4] = 32'hCAFE0123;
		exp_val[5] = 32'hCAFE0124;
		exp_val[6] = 32'hFFFF99AA;
		exp_val[7] = 32'h000099AA;
		exp_val[8] = 32'hFFFFFFCC;
		exp_val[9] = 32'h000000CC;
		repeat (5) @(posedge clk);
		rst_n <= 1'b1;
	end

	always @(posedge clk) begin
		if (rst_n) begin
			cyc <= cyc + 1;
			if (fault) begin
				$display("FAIL atg_cpu_dmem: unexpected fault at pc=%h", fpc);
				$finish;
			end
			if (d_valid && d_ready && d_write && (d_addr[31:12] == 20'hF0001)) begin
				if (d_addr[11:0] == 12'h7FC) begin
					if (errors == 0 && seen == 10'h3FF)
						$display("PASS atg_cpu_dmem (%0d cycles)", cyc);
					else
						$display("FAIL atg_cpu_dmem: errors=%0d seen=%h", errors, seen);
					$finish;
				end else if (d_addr[11:2] < 10'd10) begin
					seen[d_addr[5:2]] <= 1'b1;
					if (d_wdata !== exp_val[d_addr[5:2]]) begin
						$display("FAIL atg_cpu_dmem: probe %0d got %h want %h",
							d_addr[5:2], d_wdata, exp_val[d_addr[5:2]]);
						errors <= errors + 1;
					end
				end
			end
			if (cyc > 20000) begin
				$display("FAIL atg_cpu_dmem: timeout at pc=%h", i_addr);
				$finish;
			end
		end
	end
endmodule

`default_nettype wire
