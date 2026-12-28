/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_dec_tb: verifies atg_cpu_dec against atg_cpu_core's internal
 * combinational decode across all 131,072 (opcode, funct3, funct7) triples,
 * SYSTEM bit-flip edge cases, and 100,000 random 32-bit instructions.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_dec_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg [31:0] inst = 32'd0;

	wire [4:0] rs1, rs2, rd;
	wire use_rs1, use_rs2, use_rd;
	wire [31:0] imm;
	wire [3:0] alu_op;
	wire alu_a_pc, alu_b_imm;
	wire is_alu, is_load, is_store, is_branch, is_jal, is_jalr;
	wire is_muldiv, is_fence, is_mret, is_wfi, is_csr, illegal;
	wire [1:0] mem_size;
	wire mem_unsigned;
	wire [2:0] br_op, muldiv_op;
	wire is_div;

	always #5 clk = !clk;

	atg_cpu_dec dut (
		.inst(inst),
		.rs1(rs1), .rs2(rs2), .rd(rd),
		.use_rs1(use_rs1), .use_rs2(use_rs2), .use_rd(use_rd),
		.imm(imm),
		.alu_op(alu_op), .alu_a_pc(alu_a_pc), .alu_b_imm(alu_b_imm),
		.is_alu(is_alu), .is_load(is_load), .is_store(is_store),
		.is_branch(is_branch), .is_jal(is_jal), .is_jalr(is_jalr),
		.is_muldiv(is_muldiv), .is_fence(is_fence), .is_mret(is_mret),
		.is_wfi(is_wfi), .is_csr(is_csr), .illegal(illegal),
		.mem_size(mem_size), .mem_unsigned(mem_unsigned),
		.br_op(br_op), .muldiv_op(muldiv_op), .is_div(is_div)
	);

	/* Existing core held in reset (d_skid_v == 0 -> d_inst == i_rdata). */
	atg_cpu_core ref_core (
		.clk(clk), .rst_n(rst_n), .run(1'b0), .run_rep(5'd0),
		.stopped(), .irq(1'b0),
		.i_en(), .i_addr(), .i_rdata(inst),
		.d_valid(), .d_write(), .d_addr(), .d_wdata(), .d_be(),
		.d_ready(1'b0), .d_rdata(32'd0),
		.fault(), .fault_pc(),
		.curr_pc(), .curr_mcause(), .curr_mepc(), .curr_in_irq(), .curr_faulted()
	);

	integer seed = 1;
	integer errors = 0;
	integer checked = 0;
	integer legal_cnt = 0;
	integer illegal_cnt = 0;
	integer opc_i, f3_i, f7_i, k, bit_i;
	integer class_sum;

	task check_one;
		input [31:0] w;
		begin
			inst = w;
			#1;
			checked = checked + 1;
			if (illegal)
				illegal_cnt = illegal_cnt + 1;
			else
				legal_cnt = legal_cnt + 1;

			/* Mutual exclusion of class flags */
			class_sum = is_alu + is_load + is_store + is_branch + is_jal +
				is_jalr + is_muldiv + is_fence + is_mret + is_wfi + is_csr + illegal;
			if (class_sum != 1) begin
				$display("FAIL mutex inst=%h sum=%0d", w, class_sum);
				errors = errors + 1;
			end
			if (is_csr !== 1'b0) begin
				$display("FAIL is_csr inst=%h", w);
				errors = errors + 1;
			end

			/* Compare against existing core's combinational decode */
			if ((!illegal) !== ref_core.d_legal ||
			    is_load !== ref_core.d_is_ld ||
			    is_store !== ref_core.d_is_st ||
			    is_branch !== ref_core.d_is_br ||
			    is_jal !== ref_core.d_is_jal ||
			    is_jalr !== ref_core.d_is_jalr ||
			    is_muldiv !== ref_core.d_is_m ||
			    is_fence !== ref_core.d_is_fence ||
			    is_mret !== ref_core.d_is_mret ||
			    is_wfi !== ref_core.d_is_wfi ||
			    use_rd !== (ref_core.d_has_rd && (w[11:7] != 5'd0))) begin
				$display("FAIL core_cmp inst=%h dec_leg=%b ref_leg=%b",
					w, !illegal, ref_core.d_legal);
				errors = errors + 1;
			end
			if (!illegal) begin
				if (is_alu !== ref_core.d_is_alu ||
				    alu_a_pc !== ref_core.d_is_auipc ||
				    alu_b_imm !== ref_core.d_alu_b_sel_imm ||
				    (is_alu && alu_op !== ref_core.d_alu_op)) begin
					$display("FAIL alu_cmp inst=%h dec_op=%0d ref_op=%0d",
						w, alu_op, ref_core.d_alu_op);
					errors = errors + 1;
				end
`ifdef SYNTH_KINTEX_ULTRASCALE
				if ((is_alu || is_load || is_store || is_branch || is_jal || is_jalr) &&
				    (imm !== ref_core.d_imm_e)) begin
					$display("FAIL imm_cmp inst=%h dec=%h ref=%h",
						w, imm, ref_core.d_imm_e);
					errors = errors + 1;
				end
`endif
			end else begin
				if (use_rs1 || use_rs2 || use_rd || is_div) begin
					$display("FAIL illegal_flags inst=%h", w);
					errors = errors + 1;
				end
			end
		end
	endtask

	initial begin
		if ($value$plusargs("seed=%d", seed))
			;
		rst_n = 1'b0;
		#10;

		/* 1. Exhaustive sweep of all 131,072 (opcode, funct3, funct7) triples with zero rs1/rs2/rd. */
		for (opc_i = 0; opc_i < 128; opc_i = opc_i + 1) begin
			for (f3_i = 0; f3_i < 8; f3_i = f3_i + 1) begin
				for (f7_i = 0; f7_i < 128; f7_i = f7_i + 1) begin
					check_one({f7_i[6:0], 5'd0, 5'd0, f3_i[2:0], 5'd0, opc_i[6:0]});
				end
			end
		end

		/* 2. Exhaustive sweep with non-zero rs1/rs2/rd. */
		for (opc_i = 0; opc_i < 128; opc_i = opc_i + 1) begin
			for (f3_i = 0; f3_i < 8; f3_i = f3_i + 1) begin
				for (f7_i = 0; f7_i < 128; f7_i = f7_i + 1) begin
					check_one({f7_i[6:0], 5'd2, 5'd1, f3_i[2:0], 5'd3, opc_i[6:0]});
				end
			end
		end

		/* 3. Exact MRET/WFI and all single-bit flips around them. */
		check_one(32'h3020_0073);
		check_one(32'h1050_0073);
		for (bit_i = 0; bit_i < 32; bit_i = bit_i + 1) begin
			check_one(32'h3020_0073 ^ (32'd1 << bit_i));
			check_one(32'h1050_0073 ^ (32'd1 << bit_i));
		end

		/* 4. 100,000 random 32-bit instructions. */
		for (k = 0; k < 100000; k = k + 1)
			check_one($random(seed));

		$display("info: checked=%0d legal=%0d illegal=%0d errors=%0d",
			checked, legal_cnt, illegal_cnt, errors);
		if (errors == 0)
			$display("PASS atg_cpu_dec");
		$finish;
	end
endmodule

`default_nettype wire
