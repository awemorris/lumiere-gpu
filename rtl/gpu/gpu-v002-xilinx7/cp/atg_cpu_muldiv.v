/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_muldiv: The RV32M unit: MUL/MULH/MULHSU/MULHU on a DSP (4
 * cycles) and DIV/DIVU/REM/REMU by a 32-step restoring divider.
 *
 * start (one cycle) takes op (funct3), a and b.  busy is 1 from the
 * cycle after start until the cycle before done; done is a one-cycle
 * pulse in the cycle y is first valid (start + 4 for MUL*, start + 34
 * for DIV/REM*), and y holds until the next start.  A start while busy
 * is ignored.  Division by zero gives quotient all ones and remainder a;
 * INT_MIN / -1 gives INT_MIN and remainder 0 (RISC-V).
 * See spec/gpu/cp/atg_cpu_muldiv.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_muldiv (
input wire clk,
input wire rst_n,
input wire start,
input wire [2:0] op,
input wire [31:0] a,
input wire [31:0] b,
output wire busy,
output reg done,
output reg [31:0] y
);
localparam [2:0] S_IDLE = 3'd0;
localparam [2:0] S_MUL  = 3'd1;	/* 17x17 multipliers stage 1 */
localparam [2:0] S_MUL2 = 3'd2;	/* 17x17 multipliers stage 2 */
localparam [2:0] S_MUL3 = 3'd3;	/* 17x17 multipliers stage 3 */
localparam [2:0] S_MSEL = 3'd4;	/* final 48-bit CSA + prefix merge & select */
localparam [2:0] S_DIV  = 3'd5;	/* 32 steps, then the sign fix */

reg [2:0] state;
reg [1:0] op_r;	/* funct3[1:0]: the MUL half or REM */
	/* Multiplier: split into 17-bit signed halves {signed_ext, hi16} and {1'b0, lo16}. */
reg signed [16:0] ma_hi, ma_lo, mb_hi, mb_lo;
	/* Divider: magnitudes, partial remainder and quotient. */
reg [31:0] dq;	/* dividend shifting out, quotient shifting in */
reg [31:0] dd;	/* divisor magnitude */
reg [31:0] dd_n;	/* ~divisor magnitude for zero-INV S_DIV subtraction */
reg [32:0] dr;	/* partial remainder */
reg [5:0] cnt;
reg neg_q, neg_r, dzero;
reg [31:0] a_r;

assign busy = state != S_IDLE;

wire is_div = op[2];
	/* MULH and MULHSU take a as signed; MULH takes b as signed. */
wire a_signed = op[1:0] != 2'd3;
wire b_signed = op[1:0] == 2'd1;
	/* DIV and REM are signed (funct3 4 and 6). */
wire d_signed = !op[0];

	/* 32-bit OR-prefix mask {0, |x[i-1:0]} via alternating NOR/NAND (<= 6 cmos3): x ^ mask = -x. */
	function [31:0] fn_neg_mask32;
	input [31:0] x;
	reg [31:0] o1_n, o2, o3_n, o4, o5_n;
		begin
			o1_n = ~(x    | {x[30:0],     1'b0});
			o2   = ~(o1_n & {o1_n[29:0],  2'b11});
			o3_n = ~(o2   | {o2[27:0],    4'h0});
			o4   = ~(o3_n & {o3_n[23:0],  8'hFF});
			o5_n = ~(o4   | {o4[15:0],   16'h0000});
			fn_neg_mask32 = {~o5_n[30:0], 1'b0};
		end
	endfunction

	/* Fast 16-bit unsigned comparator a < b (<= 6 cmos3, zero final XOR). */
	function fn_cmp_lt16;
	input [15:0] a_in;
	input [15:0] b_in;
	reg [15:0] g0_n, t0_n, g1, t1, g2_n, t2_n, g3, t3, g4_n;
		begin
			g0_n = ~(b_in & ~a_in);
			t0_n = ~(b_in | ~a_in);
			g1   = ~(g0_n & (t0_n | {g0_n[14:0], 1'b1}));
			t1   = ~(t0_n | {t0_n[14:0], 1'b1});
			g2_n = ~(g1 | (t1 & {g1[13:0], 2'b00}));
			t2_n = ~(t1 & {t1[13:0], 2'b00});
			g3   = ~(g2_n & (t2_n | {g2_n[11:0], 4'hF}));
			t3   = ~(t2_n | {t2_n[11:0], 4'hF});
			g4_n = ~(g3 | (t3 & {g3[7:0], 8'h00}));
			fn_cmp_lt16 = ~g4_n[15];
		end
	endfunction

	/* 32-bit binary carry-out tree (fanout <= 2 internal nodes, depth <= 7 cmos3). */
	function fn_cout32;
	input [31:0] a_in;
	input [31:0] b_in;
	reg [31:0] g0, p0;
	reg [15:0] g1, p1;
	reg [7:0]  g2, p2;
	reg [3:0]  g3, p3;
	reg [1:0]  g4, p4;
		integer ci_k;
		begin
			g0 = a_in & b_in;
			p0 = a_in | b_in;
			for (ci_k = 0; ci_k < 16; ci_k = ci_k + 1) begin
				g1[ci_k] = g0[ci_k*2 + 1] | (p0[ci_k*2 + 1] & g0[ci_k*2]);
				p1[ci_k] = p0[ci_k*2 + 1] & p0[ci_k*2];
			end
			for (ci_k = 0; ci_k < 8; ci_k = ci_k + 1) begin
				g2[ci_k] = g1[ci_k*2 + 1] | (p1[ci_k*2 + 1] & g1[ci_k*2]);
				p2[ci_k] = p1[ci_k*2 + 1] & p1[ci_k*2];
			end
			for (ci_k = 0; ci_k < 4; ci_k = ci_k + 1) begin
				g3[ci_k] = g2[ci_k*2 + 1] | (p2[ci_k*2 + 1] & g2[ci_k*2]);
				p3[ci_k] = p2[ci_k*2 + 1] & p2[ci_k*2];
			end
			for (ci_k = 0; ci_k < 2; ci_k = ci_k + 1) begin
				g4[ci_k] = g3[ci_k*2 + 1] | (p3[ci_k*2 + 1] & g3[ci_k*2]);
				p4[ci_k] = p3[ci_k*2 + 1] & p3[ci_k*2];
			end
			fn_cout32 = g4[1] | (p4[1] & g4[0]);
		end
	endfunction

	/* Pure-Boolean 16-bit alternating AOI/OAI Kogge-Stone adder (<= 7 cmos3, zero + operators). */
	function [16:0] fn_ks_add16;
	input [15:0] a_in;
	input [15:0] b_in;
	input ci_in;
	reg [15:0] x0, g0_n, p0_n, g1, p1, g2_n, p2_n, g3, p3, g4_n, sum_w;
		begin
			x0      = a_in ^ b_in;
			g0_n    = ~(a_in & b_in);
			p0_n    = ~(a_in | b_in);
			g0_n[0] = ~((a_in[0] & b_in[0]) | ((a_in[0] | b_in[0]) & ci_in));
			g1      = ~(g0_n & (p0_n | {g0_n[14:0], 1'b1}));
			p1      = ~(p0_n | {p0_n[14:0], 1'b1});
			g2_n    = ~(g1 | (p1 & {g1[13:0], 2'b00}));
			p2_n    = ~(p1 & {p1[13:0], 2'b00});
			g3      = ~(g2_n & (p2_n | {g2_n[11:0], 4'hF}));
			p3      = ~(p2_n | {p2_n[11:0], 4'hF});
			g4_n    = ~(g3 | (p3 & {g3[7:0], 8'h00}));
			sum_w   = x0 ^ {~g4_n[14:0], ci_in};
			fn_ks_add16 = {~g4_n[15], sum_w};
		end
	endfunction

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

	/* 48-bit Kogge-Stone adder (a + b) in ~9 cmos3 gates, zero + operators. */
	function [47:0] fn_ks_add48;
	input [47:0] a_in;
	input [47:0] b_in;
	reg [47:0] g0, p0, g1, p1, g2, p2, g3, p3, g4, p4, g5, p5, g6;
		begin
			p0 = a_in ^ b_in;
			g0 = a_in & b_in;
			g1 = g0 | (p0 & {g0[46:0], 1'b0});
			p1 = p0 & {p0[46:0], 1'b0};
			g2 = g1 | (p1 & {g1[45:0], 2'b0});
			p2 = p1 & {p1[45:0], 2'b0};
			g3 = g2 | (p2 & {g2[43:0], 4'b0});
			p3 = p2 & {p2[43:0], 4'b0};
			g4 = g3 | (p3 & {g3[39:0], 8'b0});
			p4 = p3 & {p3[39:0], 8'b0};
			g5 = g4 | (p4 & {g4[31:0], 16'b0});
			p5 = p4 & {p4[31:0], 16'b0};
			g6 = g5 | (p5 & {g5[15:0], 32'b0});
			fn_ks_add48 = p0 ^ {g6[46:0], 1'b0};
		end
	endfunction

	reg [3:0] neg_q_r, neg_r_r, op_r1_q;
wire [31:0] neg_a_mask = fn_neg_mask32(a);
wire [31:0] neg_b_mask = fn_neg_mask32(b);
wire [31:0] neg_a   = -a;
wire [31:0] neg_b   = -b;
wire [31:0] dq_res  = neg_q ? (~dq + 32'd1) : dq;
wire [31:0] dr_res  = neg_r ? (~dr[31:0] + 32'd1) : dr[31:0];
wire [31:0] div_res = op_r[1] ? dr_res : dq_res;
wire [31:0] a_abs = (d_signed && a[31]) ? neg_a : a;
wire [31:0] b_abs = (d_signed && b[31]) ? neg_b : b;

	/* One restoring step: 2x16-bit carry-select subtraction with 5 replicated comparators (gate_fo <= 16). */
wire [32:0] trial      = {dr[31:0], dq[31]};
wire [33:0] sub_trial  = {1'b0, trial} + {2'b01, dd_n} + 34'd1;
wire        take       = sub_trial[33];
wire [32:0] dr_step    = take ? sub_trial[32:0] : trial;
wire [5:0] cnt_n;
wire ar_co_cnt;
	am_add #(.W(6)) cnt_add (.a(cnt), .b(6'd0), .ci(1'b1), .s(cnt_n), .co(ar_co_cnt));

wire mul_en = (state == S_MUL || state == S_MUL2 || state == S_MUL3);
	/* 33x33 signed product via four 17x17 signed LAT=3 multipliers (<=9 cmos3 inside, 5 cycles total). */
wire [33:0] p00, p01, p10, p11;
	am_mul #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) u_m00 (.clk(clk), .en(mul_en), .a(ma_lo), .b(mb_lo), .p(p00));
	am_mul #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) u_m01 (.clk(clk), .en(mul_en), .a(ma_lo), .b(mb_hi), .p(p01));
	am_mul #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) u_m10 (.clk(clk), .en(mul_en), .a(ma_hi), .b(mb_lo), .p(p10));
	am_mul #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) u_m11 (.clk(clk), .en(mul_en), .a(ma_hi), .b(mb_hi), .p(p11));

	/* S_MSEL: 3:2 CSA + 48-bit Kogge-Stone add on [63:16] directly from p00..p11. */
wire [47:0] ms_a = {p11[31:0], p00[31:16]};
wire [47:0] ms_b = {{14{p01[33]}}, p01};
wire [47:0] ms_c = {{14{p10[33]}}, p10};
wire [47:0] ms_s = ms_a ^ ms_b ^ ms_c;
wire [47:0] ms_k = (ms_a & ms_b) | (ms_a & ms_c) | (ms_b & ms_c);
wire [47:0] p_hi48 = fn_ks_add48(ms_s, {ms_k[46:0], 1'b0});
wire [63:0] p_prod = {p_hi48, p00[15:0]};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
			done  <= 1'b0;
			y     <= 32'd0;
			op_r  <= 2'd0;
			cnt   <= 6'd0;
			ma_hi <= 17'sd0;
			ma_lo <= 17'sd0;
			mb_hi <= 17'sd0;
			mb_lo <= 17'sd0;
			dq    <= 32'd0;
			dd    <= 32'd0;
			dd_n  <= 32'hFFFF_FFFF;
			dr    <= 33'd0;
			neg_q <= 1'b0;
			neg_r <= 1'b0;
			dzero <= 1'b0;
			a_r   <= 32'd0;
		end else begin
			done <= 1'b0;
			case (state)
			S_IDLE: begin
				/* Pre-latch abs operands every S_IDLE cycle to bypass md_start on dq/dd. */
				dq <= a_abs;
				dd <= b_abs;
				dd_n <= ~b_abs;
				if (start) begin
					op_r <= op[1:0];
					a_r <= a;
					if (is_div) begin
						dr <= 33'd0;
						cnt <= 6'd0;
						neg_q <= d_signed && (a[31] != b[31]);
						neg_r <= d_signed && a[31];
						dzero <= (b == 32'd0);
						state <= S_DIV;
					end else begin
						ma_hi <= {a_signed && a[31], a[31:16]};
						ma_lo <= {1'b0, a[15:0]};
						mb_hi <= {b_signed && b[31], b[31:16]};
						mb_lo <= {1'b0, b[15:0]};
						state <= S_MUL;
					end
				end
			end
			S_MUL:
				state <= S_MUL2;
			S_MUL2:
				state <= S_MUL3;
			S_MUL3:
				state <= S_MSEL;
			S_MSEL: begin
				y <= (op_r == 2'd0) ? p_prod[31:0] : p_prod[63:32];
				done <= 1'b1;
				state <= S_IDLE;
			end
			S_DIV: begin
				dr <= dr_step;
				dq <= {dq[30:0], take};
				if (!cnt[5]) begin
					cnt <= cnt_n;
				end else begin
					/* Sign fix; op_r[1] = 1 is REM/REMU. */
					if (dzero)
						y <= op_r[1] ? a_r : 32'hFFFF_FFFF;
					else
						y <= div_res;
					done <= 1'b1;
					state <= S_IDLE;
				end
			end
				default: begin
					done <= 1'b0;
					state <= S_IDLE;
				end
			endcase
		end
	end

wire unused_ok = &{1'b0, dr[32], ar_co_cnt, p00[33:32], p11[33:32], ms_k[47], dd};
endmodule

`default_nettype wire
