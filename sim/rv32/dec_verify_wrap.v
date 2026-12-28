/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * dec_verify_wrap: side-by-side wrapper instantiating atg_cpu_dec and the
 * existing atg_cpu_core (held in reset so d_inst == i_rdata) for exhaustive
 * 3-way verification against an independent C++ RV32IM decode table.
 */

`timescale 1ns / 1ps
`default_nettype none

module dec_verify_wrap (
	input  wire        clk,
	input  wire        rst_n,
	input  wire [31:0] inst,
	/* atg_cpu_dec outputs */
	output wire [4:0]  d_rs1,
	output wire [4:0]  d_rs2,
	output wire [4:0]  d_rd,
	output wire        d_use_rs1,
	output wire        d_use_rs2,
	output wire        d_use_rd,
	output wire [31:0] d_imm,
	output wire [3:0]  d_alu_op,
	output wire        d_alu_a_pc,
	output wire        d_alu_b_imm,
	output wire        d_is_alu,
	output wire        d_is_load,
	output wire        d_is_store,
	output wire        d_is_branch,
	output wire        d_is_jal,
	output wire        d_is_jalr,
	output wire        d_is_muldiv,
	output wire        d_is_fence,
	output wire        d_is_mret,
	output wire        d_is_wfi,
	output wire        d_is_csr,
	output wire        d_illegal,
	output wire [1:0]  d_mem_size,
	output wire        d_mem_unsigned,
	output wire [2:0]  d_br_op,
	output wire [2:0]  d_muldiv_op,
	output wire        d_is_div,
	/* Existing atg_cpu_core combinational decode outputs */
	output wire        c_legal,
	output wire        c_is_alu,
	output wire        c_is_load,
	output wire        c_is_store,
	output wire        c_is_branch,
	output wire        c_is_jal,
	output wire        c_is_jalr,
	output wire        c_is_muldiv,
	output wire        c_is_fence,
	output wire        c_is_mret,
	output wire        c_is_wfi,
	output wire        c_has_rd,
	output wire        c_is_auipc,
	output wire        c_alu_b_imm,
	output wire [3:0]  c_alu_op,
	output wire [31:0] c_imm
);
	atg_cpu_dec u_dec (
		.inst(inst),
		.rs1(d_rs1), .rs2(d_rs2), .rd(d_rd),
		.use_rs1(d_use_rs1), .use_rs2(d_use_rs2), .use_rd(d_use_rd),
		.imm(d_imm),
		.alu_op(d_alu_op), .alu_a_pc(d_alu_a_pc), .alu_b_imm(d_alu_b_imm),
		.is_alu(d_is_alu), .is_load(d_is_load), .is_store(d_is_store),
		.is_branch(d_is_branch), .is_jal(d_is_jal), .is_jalr(d_is_jalr),
		.is_muldiv(d_is_muldiv), .is_fence(d_is_fence), .is_mret(d_is_mret),
		.is_wfi(d_is_wfi), .is_csr(d_is_csr), .illegal(d_illegal),
		.mem_size(d_mem_size), .mem_unsigned(d_mem_unsigned),
		.br_op(d_br_op), .muldiv_op(d_muldiv_op), .is_div(d_is_div)
	);

	atg_cpu_core u_core (
		.clk(clk), .rst_n(rst_n), .run(1'b0), .run_rep(5'd0),
		.stopped(), .irq(1'b0),
		.i_en(), .i_addr(), .i_rdata(inst),
		.d_valid(), .d_write(), .d_addr(), .d_wdata(), .d_be(),
		.d_ready(1'b0), .d_rdata(32'd0),
		.fault(), .fault_pc(),
		.curr_pc(), .curr_mcause(), .curr_mepc(), .curr_in_irq(), .curr_faulted()
	);

	assign c_legal     = u_core.d_legal;
	assign c_is_alu    = u_core.d_is_alu;
	assign c_is_load   = u_core.d_is_ld;
	assign c_is_store  = u_core.d_is_st;
	assign c_is_branch = u_core.d_is_br;
	assign c_is_jal    = u_core.d_is_jal;
	assign c_is_jalr   = u_core.d_is_jalr;
	assign c_is_muldiv = u_core.d_is_m;
	assign c_is_fence  = u_core.d_is_fence;
	assign c_is_mret   = u_core.d_is_mret;
	assign c_is_wfi    = u_core.d_is_wfi;
	assign c_has_rd    = u_core.d_has_rd;
	assign c_is_auipc  = u_core.d_is_auipc;
	assign c_alu_b_imm = u_core.d_alu_b_sel_imm;
	assign c_alu_op    = u_core.d_alu_op;
	assign c_imm       = u_core.d_imm_e;
endmodule

`default_nettype wire
