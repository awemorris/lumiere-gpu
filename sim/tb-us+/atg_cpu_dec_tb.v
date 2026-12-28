/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_dec_tb: verifies atg_cpu_dec against an independent golden RV32IM
 * reference across all 131,072 (opcode, funct3, funct7) triples (zero and
 * non-zero register indices), SYSTEM bit-flip edge cases, and 100,000 random
 * 32-bit instructions.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_dec_tb;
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

	integer seed = 1;
	integer errors = 0;
	integer checked = 0;
	integer legal_cnt = 0;
	integer illegal_cnt = 0;
	integer opc_i, f3_i, f7_i, k, bit_i;
	integer class_sum;

	/* Independent golden decoder. */
	reg        g_legal, g_alu, g_ld, g_st, g_br, g_jal, g_jalr;
	reg        g_m, g_fence, g_mret, g_wfi;
	reg        g_u1, g_u2, g_ud, g_apc, g_bimm, g_div;
	reg [3:0]  g_aop;
	reg [31:0] g_imm;

	task ref_decode;
		input [31:0] w;
		reg [6:0] o, f7;
		reg [2:0] f3;
		reg [4:0] r;
		begin
			o  = w[6:0];
			r  = w[11:7];
			f3 = w[14:12];
			f7 = w[31:25];
			g_legal = 0; g_alu = 0; g_ld = 0; g_st = 0; g_br = 0;
			g_jal = 0; g_jalr = 0; g_m = 0; g_fence = 0; g_mret = 0; g_wfi = 0;
			g_u1 = 0; g_u2 = 0; g_ud = 0; g_apc = 0; g_bimm = 0; g_div = 0;
			g_aop = 4'd0;
			g_imm = 32'd0;
			case (o)
			7'b0110111: begin /* LUI */
				g_legal = 1; g_alu = 1; g_ud = (r != 0); g_bimm = 1; g_aop = 4'd10;
				g_imm = {w[31:12], 12'd0};
			end
			7'b0010111: begin /* AUIPC */
				g_legal = 1; g_alu = 1; g_ud = (r != 0); g_apc = 1; g_bimm = 1; g_aop = 4'd0;
				g_imm = {w[31:12], 12'd0};
			end
			7'b1101111: begin /* JAL */
				g_legal = 1; g_jal = 1; g_ud = (r != 0);
				g_imm = {{12{w[31]}}, w[19:12], w[20], w[30:21], 1'b0};
			end
			7'b1100111: if (f3 == 3'd0) begin /* JALR */
				g_legal = 1; g_jalr = 1; g_u1 = 1; g_ud = (r != 0);
				g_imm = {{20{w[31]}}, w[31:20]};
			end
			7'b1100011: if (f3 != 3'd2 && f3 != 3'd3) begin /* BRANCH */
				g_legal = 1; g_br = 1; g_u1 = 1; g_u2 = 1;
				g_imm = {{20{w[31]}}, w[7], w[30:25], w[11:8], 1'b0};
			end
			7'b0000011: if (f3 == 3'd0 || f3 == 3'd1 || f3 == 3'd2 || f3 == 3'd4 || f3 == 3'd5) begin
				g_legal = 1; g_ld = 1; g_u1 = 1; g_ud = (r != 0);
				g_imm = {{20{w[31]}}, w[31:20]};
			end
			7'b0100011: if (f3 == 3'd0 || f3 == 3'd1 || f3 == 3'd2) begin
				g_legal = 1; g_st = 1; g_u1 = 1; g_u2 = 1;
				g_imm = {{20{w[31]}}, w[31:25], w[11:7]};
			end
			7'b0010011: if (!(f3 == 3'd1 && f7 != 7'h00) && !(f3 == 3'd5 && f7 != 7'h00 && f7 != 7'h20)) begin
				g_legal = 1; g_alu = 1; g_u1 = 1; g_ud = (r != 0); g_bimm = 1;
				g_imm = {{20{w[31]}}, w[31:20]};
				case (f3)
				3'd0: g_aop = 4'd0;
				3'd1: g_aop = 4'd2;
				3'd2: g_aop = 4'd3;
				3'd3: g_aop = 4'd4;
				3'd4: g_aop = 4'd5;
				3'd5: g_aop = f7[5] ? 4'd7 : 4'd6;
				3'd6: g_aop = 4'd8;
				3'd7: g_aop = 4'd9;
				endcase
			end
			7'b0110011: if (f7 == 7'h01) begin
				g_legal = 1; g_m = 1; g_u1 = 1; g_u2 = 1; g_ud = (r != 0); g_div = f3[2];
			end else if (f7 == 7'h00 || (f7 == 7'h20 && (f3 == 3'd0 || f3 == 3'd5))) begin
				g_legal = 1; g_alu = 1; g_u1 = 1; g_u2 = 1; g_ud = (r != 0);
				case (f3)
				3'd0: g_aop = f7[5] ? 4'd1 : 4'd0;
				3'd1: g_aop = 4'd2;
				3'd2: g_aop = 4'd3;
				3'd3: g_aop = 4'd4;
				3'd4: g_aop = 4'd5;
				3'd5: g_aop = f7[5] ? 4'd7 : 4'd6;
				3'd6: g_aop = 4'd8;
				3'd7: g_aop = 4'd9;
				endcase
			end
			7'b0001111: if (f3 == 3'd0 || f3 == 3'd1) begin
				g_legal = 1; g_fence = 1;
			end
			7'b1110011: begin
				if (w == 32'h3020_0073) begin g_legal = 1; g_mret = 1; end
				else if (w == 32'h1050_0073) begin g_legal = 1; g_wfi = 1; end
			end
			default: ;
			endcase
		end
	endtask

	task check_one;
		input [31:0] w;
		begin
			inst = w;
			ref_decode(w);
			#1;
			checked = checked + 1;
			if (illegal)
				illegal_cnt = illegal_cnt + 1;
			else
				legal_cnt = legal_cnt + 1;

			class_sum = is_alu + is_load + is_store + is_branch + is_jal +
				is_jalr + is_muldiv + is_fence + is_mret + is_wfi + is_csr + illegal;
			if (class_sum != 1 || is_csr !== 1'b0) begin
				$display("FAIL mutex inst=%h sum=%0d csr=%b", w, class_sum, is_csr);
				errors = errors + 1;
			end
			if ((!illegal) !== g_legal || is_alu !== g_alu || is_load !== g_ld ||
			    is_store !== g_st || is_branch !== g_br || is_jal !== g_jal ||
			    is_jalr !== g_jalr || is_muldiv !== g_m || is_fence !== g_fence ||
			    is_mret !== g_mret || is_wfi !== g_wfi ||
			    use_rs1 !== g_u1 || use_rs2 !== g_u2 || use_rd !== g_ud ||
			    is_div !== g_div) begin
				$display("FAIL cls inst=%h dec_leg=%b want=%b", w, !illegal, g_legal);
				errors = errors + 1;
			end
			if (g_legal) begin
				if (alu_a_pc !== g_apc || alu_b_imm !== g_bimm ||
				    (g_alu && alu_op !== g_aop) ||
				    ((g_bimm || g_ld || g_st || g_br || g_jal || g_jalr) && imm !== g_imm)) begin
					$display("FAIL detail inst=%h aop=%0d/%0d imm=%h/%h",
						w, alu_op, g_aop, imm, g_imm);
					errors = errors + 1;
				end
			end
		end
	endtask

	initial begin
		if ($value$plusargs("seed=%d", seed))
			;
		for (opc_i = 0; opc_i < 128; opc_i = opc_i + 1)
			for (f3_i = 0; f3_i < 8; f3_i = f3_i + 1)
				for (f7_i = 0; f7_i < 128; f7_i = f7_i + 1)
					check_one({f7_i[6:0], 5'd0, 5'd0, f3_i[2:0], 5'd0, opc_i[6:0]});
		for (opc_i = 0; opc_i < 128; opc_i = opc_i + 1)
			for (f3_i = 0; f3_i < 8; f3_i = f3_i + 1)
				for (f7_i = 0; f7_i < 128; f7_i = f7_i + 1)
					check_one({f7_i[6:0], 5'd2, 5'd1, f3_i[2:0], 5'd3, opc_i[6:0]});
		check_one(32'h3020_0073);
		check_one(32'h1050_0073);
		for (bit_i = 0; bit_i < 32; bit_i = bit_i + 1) begin
			check_one(32'h3020_0073 ^ (32'd1 << bit_i));
			check_one(32'h1050_0073 ^ (32'd1 << bit_i));
		end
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
