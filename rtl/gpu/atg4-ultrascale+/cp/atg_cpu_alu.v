/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_alu: The RV32I integer ALU and branch comparator of
 * atg_cpu_core, combinational.
 *
 * y = op(a, b): 0 ADD, 1 SUB, 2 SLL, 3 SLT, 4 SLTU, 5 XOR, 6 SRL, 7 SRA,
 * 8 OR, 9 AND, 10 PASS_B; other codes give 0.  Shifts use b[4:0].
 * eq, lt (signed) and ltu (unsigned) compare a with b whatever op is.
 * See spec/gpu/cp/atg_cpu_alu.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_alu #(
	parameter NO_SHIFT = 0,
	parameter SHARED_ADDSUB = 0
) (
	input wire [3:0] op,
	input wire [31:0] a,
	input wire [31:0] b,
	output reg [31:0] y,
	output wire eq,
	output wire lt,
	output wire ltu
);
	localparam [3:0] OP_ADD = 4'd0;
	localparam [3:0] OP_SUB = 4'd1;
	localparam [3:0] OP_SLL = 4'd2;
	localparam [3:0] OP_SLT = 4'd3;
	localparam [3:0] OP_SLTU = 4'd4;
	localparam [3:0] OP_XOR = 4'd5;
	localparam [3:0] OP_SRL = 4'd6;
	localparam [3:0] OP_SRA = 4'd7;
	localparam [3:0] OP_OR = 4'd8;
	localparam [3:0] OP_AND = 4'd9;
	localparam [3:0] OP_PASS_B = 4'd10;

	wire [4:0] sh = b[4:0];

`ifndef SYNTH_KINTEX_ULTRASCALE
	/* Pure-Boolean 32-bit alternating AOI/OAI Kogge-Stone adder (<= 8 cmos3, zero + operators). */
	function [32:0] fn_ks_add32;
		input [31:0] a_in;
		input [31:0] b_in;
		input ci_in;
		reg [31:0] x0, g0_n, p0_n, g1, p1, g2_n, p2_n, g3, p3, g4_n, p4_n, g5, sum_w;
		begin
			x0      = a_in ^ b_in;
			g0_n    = ~(a_in & b_in);
			p0_n    = ~(a_in | b_in);
			g0_n[0] = ~((a_in[0] & b_in[0]) | ((a_in[0] | b_in[0]) & ci_in));
			g1      = ~(g0_n & (p0_n | {g0_n[30:0], 1'b1}));
			p1      = ~(p0_n | {p0_n[30:0], 1'b1});
			g2_n    = ~(g1 | (p1 & {g1[29:0], 2'b00}));
			p2_n    = ~(p1 & {p1[29:0], 2'b00});
			g3      = ~(g2_n & (p2_n | {g2_n[27:0], 4'hF}));
			p3      = ~(p2_n | {p2_n[27:0], 4'hF});
			g4_n    = ~(g3 | (p3 & {g3[23:0], 8'h00}));
			p4_n    = ~(p3 & {p3[23:0], 8'h00});
			g5      = ~(g4_n & (p4_n | {g4_n[15:0], 16'hFFFF}));
			sum_w   = x0 ^ {g5[30:0], ci_in};
			fn_ks_add32 = {g5[31], sum_w};
		end
	endfunction
`endif

	wire [31:0] sum_w;
	wire [31:0] diff_w;
	wire        sum_co;
	wire        diff_co;
`ifdef SYNTH_KINTEX_ULTRASCALE
	generate
	if (SHARED_ADDSUB != 0) begin : g_addsub_ku
		wire [31:0] addsub_w;
		wire addsub_co;
		wire alu_sub = (op != OP_ADD);
		am_addsub #(.W(32)) u_addsub (
			.a(a), .b(b), .sub(alu_sub), .s(addsub_w), .co(addsub_co)
		);
		assign sum_w   = addsub_w;
		assign diff_w  = addsub_w;
		assign sum_co  = addsub_co;
		assign diff_co = addsub_co;
	end else begin : g_add_sub_ku
		wire diff_bo;
		am_add #(.W(32)) u_add (.a(a), .b(b), .ci(1'b0), .s(sum_w), .co(sum_co));
		am_sub #(.W(32)) u_sub (.a(a), .b(b), .bi(1'b0), .d(diff_w), .bo(diff_bo));
		assign diff_co = ~diff_bo;
	end
	endgenerate
`else
	wire [32:0] sum_res  = fn_ks_add32(a,  b, 1'b0);
	wire [32:0] diff_res = fn_ks_add32(a, ~b, 1'b1);
	assign sum_w    = sum_res[31:0];
	assign diff_w   = diff_res[31:0];
	assign sum_co   = sum_res[32];
	assign diff_co  = diff_res[32];
`endif

	wire op_add   = (op == OP_ADD);
	wire op_sub   = (op == OP_SUB);
	wire op_sll   = (op == OP_SLL);
	wire op_slt   = (op == OP_SLT);
	wire op_sltu  = (op == OP_SLTU);
	wire op_xor   = (op == OP_XOR);
	wire op_srl   = (op == OP_SRL);
	wire op_sra   = (op == OP_SRA);
	wire op_or    = (op == OP_OR);
	wire op_and   = (op == OP_AND);
	wire op_passb = (op == OP_PASS_B);
	wire op_shr   = op_srl || op_sra;
	wire r_fill   = op_sra && a[31];

	/* Unified 2-mux cascade shifter (omitted when NO_SHIFT=1 because core runs byte-sliced shifters). */
	wire [31:0] sh_left;
	wire [31:0] sh_right;
	generate
	if (NO_SHIFT == 0) begin : g_sh
		/* Each stage is a wire: no always-block register whose end bit is a constant. */
		wire [31:0] sl1 = sh[0] ? {a[30:0], 1'b0} : a;
		wire [31:0] sr1 = sh[0] ? {r_fill, a[31:1]} : a;
		wire [31:0] sl2 = sh[1] ? {sl1[29:0], 2'b0} : sl1;
		wire [31:0] sr2 = sh[1] ? {{2{r_fill}}, sr1[31:2]} : sr1;
		wire [31:0] sl4 = sh[2] ? {sl2[27:0], 4'b0} : sl2;
		wire [31:0] sr4 = sh[2] ? {{4{r_fill}}, sr2[31:4]} : sr2;
		wire [31:0] sl8 = sh[3] ? {sl4[23:0], 8'b0} : sl4;
		wire [31:0] sr8 = sh[3] ? {{8{r_fill}}, sr4[31:8]} : sr4;
		assign sh_left  = sh[4] ? {sl8[15:0], 16'b0} : sl8;
		assign sh_right = sh[4] ? {{16{r_fill}}, sr8[31:16]} : sr8;
	end else begin : g_nosh
		assign sh_left  = 32'd0;
		assign sh_right = 32'd0;
	end
	endgenerate

	wire [10:0] eq_g = {
		a[31:30] == b[31:30],
		a[29:27] == b[29:27],
		a[26:24] == b[26:24],
		a[23:21] == b[23:21],
		a[20:18] == b[20:18],
		a[17:15] == b[17:15],
		a[14:12] == b[14:12],
		a[11:9]  == b[11:9],
		a[8:6]   == b[8:6],
		a[5:3]   == b[5:3],
		a[2:0]   == b[2:0]
	};
	wire eq_lo = &eq_g[5:0];
	wire eq_hi = &eq_g[10:6];
	assign eq = eq_lo && eq_hi;
	assign ltu = ~diff_co;
	/* Signed: different signs -> a's sign; equal signs -> the unsigned result. */
	assign lt = (a[31] != b[31]) ? a[31] : ltu;

	wire [31:0] y_shift = ({32{op_sll}} & sh_left) | ({32{op_shr}} & sh_right);
	wire [31:0] y_logic = ({32{op_xor}} & (a ^ b)) | ({32{op_or}} & (a | b)) |
	                      ({32{op_and}} & (a & b)) | ({32{op_passb}} & b);
	wire [31:0] y_cmp   = {31'd0, (op_slt & lt) | (op_sltu & ltu)};
	wire [31:0] y_fast  = y_shift | y_logic | y_cmp;
	wire [31:0] y_arith_n = ~(({32{op_add}} & sum_w) | ({32{op_sub}} & diff_w));

	always @(*) begin
		y = ~(y_arith_n & ~y_fast);
	end

	wire unused_ok = &{1'b0, sum_co, (SHARED_ADDSUB != 0)};
endmodule

`default_nettype wire
