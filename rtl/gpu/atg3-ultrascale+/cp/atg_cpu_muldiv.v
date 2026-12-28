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

`ifdef SYNTH_KINTEX_ULTRASCALE
	reg [2:0] state;
	reg [1:0] op_r;
	reg [31:0] dq;
	reg [31:0] dd;
	reg [32:0] dr;
	reg [5:0] cnt;
	reg neg_q, neg_r, dzero;
	reg [31:0] a_r;

	assign busy = state != S_IDLE;

	wire is_div   = op[2];
	wire a_signed = op[1:0] != 2'd3;
	wire b_signed = op[1:0] == 2'd1;
	wire d_signed = !op[0];

	/* Divider input abs, restoring trial subtraction, and shared output negation. */
	wire [31:0] a_abs, b_abs;
	wire unused_aabs_co, unused_babs_co;
	am_addsub #(.W(32)) u_a_abs (
		.a(32'd0), .b(a), .sub(d_signed && a[31]), .s(a_abs), .co(unused_aabs_co)
	);
	am_addsub #(.W(32)) u_b_abs (
		.a(32'd0), .b(b), .sub(d_signed && b[31]), .s(b_abs), .co(unused_babs_co)
	);

	wire [32:0] trial = {dr[31:0], dq[31]};
	wire [32:0] sub_trial_s;
	wire sub_borrow;
	am_sub #(.W(33)) u_sub_trial (
		.a(trial), .b({1'b0, dd}), .bi(1'b0), .d(sub_trial_s), .bo(sub_borrow)
	);
	wire take = !sub_borrow;
	wire [32:0] dr_step = take ? sub_trial_s : trial;

	wire [31:0] div_mag = op_r[1] ? dr[31:0] : dq;
	wire div_neg = op_r[1] ? neg_r : neg_q;
	wire [31:0] div_res;
	wire unused_div_co;
	am_addsub #(.W(32)) u_div_neg (
		.a(32'd0), .b(div_mag), .sub(div_neg), .s(div_res), .co(unused_div_co)
	);

	wire [5:0] cnt_n;
	wire ar_co_cnt;
	am_add #(.W(6)) cnt_add (.a(cnt), .b(6'd0), .ci(1'b1), .s(cnt_n), .co(ar_co_cnt));

	/* 33x33 signed product via 2x am_mul_us + 1x am_dot (LAT=3) + DSP48E2 48-bit add (5 cycles total). */
	wire signed [16:0] ma_hi_w = {a_signed && a[31], a[31:16]};
	wire signed [16:0] ma_lo_w = {1'b0, a[15:0]};
	wire signed [16:0] mb_hi_w = {b_signed && b[31], b[31:16]};
	wire signed [16:0] mb_lo_w = {1'b0, b[15:0]};
	wire mul_en = (state == S_IDLE && start && !is_div) || (state == S_MUL) || (state == S_MUL2);

	wire [33:0] p00, p11;
	wire [35:0] p_mid;
	am_mul_us #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) u_m00 (
		.clk(clk), .en(mul_en), .a(ma_lo_w), .b(mb_lo_w), .p(p00)
	);
	am_mul_us #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) u_m11 (
		.clk(clk), .en(mul_en), .a(ma_hi_w), .b(mb_hi_w), .p(p11)
	);
	am_dot #(.AW(17), .BW(17), .CW(1), .PW(36), .SIGNED(1), .LAT(3), .SUB1(0)) u_mid (
		.clk(clk), .en(mul_en),
		.a0(ma_lo_w), .b0(mb_hi_w), .a1(ma_hi_w), .b1(mb_lo_w),
		.c(1'b0), .p(p_mid)
	);

	wire [47:0] p_hi48_w;
	wire unused_phi48_co;
	am_add #(.W(48), .USE_DSP(1)) u_p_hi48 (
		.a({p11[31:0], p00[31:16]}), .b({{12{p_mid[35]}}, p_mid}),
		.ci(1'b0), .s(p_hi48_w), .co(unused_phi48_co)
	);
	reg [47:0] p_hi48_r;
	always @(posedge clk) begin
		if (state == S_MUL3)
			p_hi48_r <= p_hi48_w;
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
			done  <= 1'b0;
			y     <= 32'd0;
			op_r  <= 2'd0;
			cnt   <= 6'd0;
			dq    <= 32'd0;
			dd    <= 32'd0;
			dr    <= 33'd0;
			neg_q <= 1'b0;
			neg_r <= 1'b0;
			dzero <= 1'b0;
			a_r   <= 32'd0;
		end else begin
			done <= 1'b0;
			case (state)
			S_IDLE: begin
				dq <= a_abs;
				dd <= b_abs;
				if (start) begin
					op_r <= op[1:0];
					a_r  <= a;
					if (is_div) begin
						dr    <= 33'd0;
						cnt   <= 6'd0;
						neg_q <= d_signed && (a[31] != b[31]);
						neg_r <= d_signed && a[31];
						dzero <= (b == 32'd0);
						state <= S_DIV;
					end else begin
						state <= S_MUL;
					end
				end
			end
			S_MUL:  state <= S_MUL2;
			S_MUL2: state <= S_MUL3;
			S_MUL3: state <= S_MSEL;
			S_MSEL: begin
				y     <= (op_r == 2'd0) ? {p_hi48_r[15:0], p00[15:0]} : p_hi48_r[47:16];
				done  <= 1'b1;
				state <= S_IDLE;
			end
			S_DIV: begin
				dr <= dr_step;
				dq <= {dq[30:0], take};
				if (!cnt[5]) begin
					cnt <= cnt_n;
				end else begin
					if (dzero)
						y <= op_r[1] ? a_r : 32'hFFFF_FFFF;
					else
						y <= div_res;
					done  <= 1'b1;
					state <= S_IDLE;
				end
			end
			default: begin
				done  <= 1'b0;
				state <= S_IDLE;
			end
			endcase
		end
	end

	wire unused_ok = &{1'b0, dr[32], ar_co_cnt, p00[33:32], p11[33:32],
		unused_aabs_co, unused_babs_co, unused_div_co, unused_phi48_co};
`else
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

`ifndef SYNTH_ASIC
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
`endif

	reg [3:0] neg_q_r, neg_r_r, op_r1_q;
	wire [31:0] neg_a_mask = fn_neg_mask32(a);
	wire [31:0] neg_b_mask = fn_neg_mask32(b);
`ifdef SYNTH_ASIC
	wire [31:0] dq_mask = fn_neg_mask32(dq);
	wire [31:0] dr_mask = fn_neg_mask32(dr[31:0]);
	wire [31:0] dq_res = {
		dq[31:24] ^ ({8{neg_q_r[3]}} & dq_mask[31:24]),
		dq[23:16] ^ ({8{neg_q_r[2]}} & dq_mask[23:16]),
		dq[15:8]  ^ ({8{neg_q_r[1]}} & dq_mask[15:8]),
		dq[7:0]   ^ ({8{neg_q_r[0]}} & dq_mask[7:0])
	};
	wire [31:0] dr_res = {
		dr[31:24] ^ ({8{neg_r_r[3]}} & dr_mask[31:24]),
		dr[23:16] ^ ({8{neg_r_r[2]}} & dr_mask[23:16]),
		dr[15:8]  ^ ({8{neg_r_r[1]}} & dr_mask[15:8]),
		dr[7:0]   ^ ({8{neg_r_r[0]}} & dr_mask[7:0])
	};
	wire [31:0] div_res = {
		op_r1_q[3] ? dr_res[31:24] : dq_res[31:24],
		op_r1_q[2] ? dr_res[23:16] : dq_res[23:16],
		op_r1_q[1] ? dr_res[15:8]  : dq_res[15:8],
		op_r1_q[0] ? dr_res[7:0]   : dq_res[7:0]
	};
`else
	wire [31:0] neg_a   = -a;
	wire [31:0] neg_b   = -b;
	wire [31:0] dq_res  = neg_q ? (~dq + 32'd1) : dq;
	wire [31:0] dr_res  = neg_r ? (~dr[31:0] + 32'd1) : dr[31:0];
	wire [31:0] div_res = op_r[1] ? dr_res : dq_res;
	wire [31:0] a_abs = (d_signed && a[31]) ? neg_a : a;
	wire [31:0] b_abs = (d_signed && b[31]) ? neg_b : b;
`endif

	/* One restoring step: 2x16-bit carry-select subtraction with 5 replicated comparators (gate_fo <= 16). */
`ifdef SYNTH_ASIC
	wire [32:0] trial      = {dr[31:0], dq[31]};
	wire [16:0] sub_lo     = fn_ks_add16(trial[15:0],  dd_n[15:0],  1'b1);
	wire [16:0] sub_hi0    = fn_ks_add16(trial[31:16], dd_n[31:16], 1'b0);
	wire [16:0] sub_hi1    = fn_ks_add16(trial[31:16], dd_n[31:16], 1'b1);
	wire        fast_take0 = trial[32] | sub_hi0[16];
	reg [15:0] dd_cmp0, dd_cmp1, dd_cmp2, dd_cmp3, dd_cmp4;
	wire lo_co0 = !fn_cmp_lt16(trial[15:0], dd_cmp0);
	wire lo_co1 = !fn_cmp_lt16(trial[15:0], dd_cmp1);
	wire lo_co2 = !fn_cmp_lt16(trial[15:0], dd_cmp2);
	wire lo_co3 = !fn_cmp_lt16(trial[15:0], dd_cmp3);
	wire lo_co4 = !fn_cmp_lt16(trial[15:0], dd_cmp4);
	wire take0  = fast_take0 | (lo_co0 & sub_hi1[16]);
	wire take1  = fast_take0 | (lo_co1 & sub_hi1[16]);
	wire take2  = fast_take0 | (lo_co2 & sub_hi1[16]);
	wire take3  = fast_take0 | (lo_co3 & sub_hi1[16]);
	wire take   = fast_take0 | (lo_co4 & sub_hi1[16]);
	wire co32   = sub_hi0[16] | (lo_co4 & sub_hi1[16]);
	wire [7:0] dr_lo_n0 = take0 ? sub_lo[7:0]   : trial[7:0];
	wire [7:0] dr_lo_n1 = take1 ? sub_lo[15:8]  : trial[15:8];
	wire [7:0] dr_hi_n0 = (!take2) ? trial[23:16] : ((fast_take0 && !lo_co2) ? sub_hi0[7:0]  : sub_hi1[7:0]);
	wire [7:0] dr_hi_n1 = (!take3) ? trial[31:24] : ((fast_take0 && !lo_co3) ? sub_hi0[15:8] : sub_hi1[15:8]);
	wire       dr_msb_n = take ? (trial[32] & co32) : trial[32];
	wire [32:0] dr_step = {dr_msb_n, dr_hi_n1, dr_hi_n0, dr_lo_n1, dr_lo_n0};
`else
	wire [32:0] trial      = {dr[31:0], dq[31]};
	wire [33:0] sub_trial  = {1'b0, trial} + {2'b01, dd_n} + 34'd1;
	wire        take       = sub_trial[33];
	wire [32:0] dr_step    = take ? sub_trial[32:0] : trial;
`endif
	wire [5:0] cnt_n;
	wire ar_co_cnt;
	am_add #(.W(6)) cnt_add (.a(cnt), .b(6'd0), .ci(1'b1), .s(cnt_n), .co(ar_co_cnt));

`ifdef SYNTH_ASIC
	/* 33x33 signed product via 5-cycle Radix-4 Booth CSA pipeline (<= 12 cmos3/stage, 5 cycles). */
	reg [32:0] ma_p0, ma_p1, ma_p2, ma_p3;
	reg [32:0] ma_n0, ma_n1, ma_n2, ma_n3;
	reg [16:0] b_p1_a, b_p1_b, b_p1_c;
	reg [16:0] b_n1_a, b_n1_b, b_n1_c;
	reg [16:0] b_p2_a, b_p2_b, b_p2_c;
	reg [16:0] b_n2_a, b_n2_b, b_n2_c;
	reg [16:0] b_neg_r;
	reg [2:0] st_r0, st_r1, st_r2, st_r3, st_r4, st_r5, st_r6, st_r7, st_r8, st_r9;
	reg [9:0] cnt5_r;
	reg [105:0] st_idle_rep;
	reg [7:0]  st_div_rep;
	reg [7:0]  y_div_en_rep;
	reg [7:0]  y_mul_en_rep;
	reg [3:0]  dzero_r;
	reg        dd_sub_inv;
	reg [63:0] r1_0, r1_1, r1_2, r1_3, r1_4, r1_5, r1_6, r1_7, r1_8;
	reg [63:0] r2_0, r2_1, r2_2, r2_3;
	reg [63:0] m_s_r, m_c_r;
	reg [31:0] m_s_lo_r0, m_c_lo_r0, m_s_lo_r1, m_c_lo_r1, m_s_lo_r2, m_c_lo_r2, m_s_lo_r3, m_c_lo_r3, m_s_lo_r4, m_c_lo_r4;
	reg [3:0] op_lo_r;

	wire [34:0] b_ext_in = {b_signed && b[31], b_signed && b[31], b, 1'b0};
	wire [16:0] b_p1_w, b_n1_w, b_p2_w, b_n2_w, b_neg_w_bus;
	wire [63:0] pp_n [0:16];
	genvar gk;
	generate
		for (gk = 0; gk < 17; gk = gk + 1) begin : g_booth
			wire b0 = b_ext_in[2*gk];
			wire b1 = b_ext_in[2*gk + 1];
			wire b2 = b_ext_in[2*gk + 2];
			wire b_one_w = b1 ^ b0;
			wire b_two_w = (b2 & ~b1 & ~b0) | (~b2 & b1 & b0);
			wire b_neg_w = b2 & ~(b1 & b0);
			assign b_p1_w[gk]      = b_one_w & ~b_neg_w;
			assign b_n1_w[gk]      = b_one_w &  b_neg_w;
			assign b_p2_w[gk]      = b_two_w & ~b_neg_w;
			assign b_n2_w[gk]      = b_two_w &  b_neg_w;
			assign b_neg_w_bus[gk] = b_neg_w;

			wire [32:0] ma_ps = (gk < 4) ? ma_p0 : (gk < 8) ? ma_p1 : (gk < 13) ? ma_p2 : ma_p3;
			wire [32:0] ma_ns = (gk < 4) ? ma_n0 : (gk < 8) ? ma_n1 : (gk < 13) ? ma_n2 : ma_n3;
			wire [34:0] ma_1p = {{2{ma_ps[32]}}, ma_ps};
			wire [34:0] ma_1n = {{2{ma_ns[32]}}, ma_ns};
			wire [34:0] ma_2p = {ma_ps[32], ma_ps, 1'b0};
			wire [34:0] ma_2n = {ma_ns[32], ma_ns, 1'b1};
			/* 3 bit-slices [11:0], [23:12], [34:24]: each b_* FF bit drives <= 12 gates. */
			wire [11:0] t0_lo = ~({12{b_p1_a[gk]}} & ma_1p[11:0]);
			wire [11:0] t1_lo = ~({12{b_n1_a[gk]}} & ma_1n[11:0]);
			wire [11:0] t2_lo = ~({12{b_p2_a[gk]}} & ma_2p[11:0]);
			wire [11:0] t3_lo = ~({12{b_n2_a[gk]}} & ma_2n[11:0]);
			wire [11:0] mag_lo_n = ~(~(t0_lo & t1_lo) | ~(t2_lo & t3_lo));

			wire [11:0] t0_mid = ~({12{b_p1_b[gk]}} & ma_1p[23:12]);
			wire [11:0] t1_mid = ~({12{b_n1_b[gk]}} & ma_1n[23:12]);
			wire [11:0] t2_mid = ~({12{b_p2_b[gk]}} & ma_2p[23:12]);
			wire [11:0] t3_mid = ~({12{b_n2_b[gk]}} & ma_2n[23:12]);
			wire [11:0] mag_mid_n = ~(~(t0_mid & t1_mid) | ~(t2_mid & t3_mid));

			wire [10:0] t0_hi = ~({11{b_p1_c[gk]}} & ma_1p[34:24]);
			wire [10:0] t1_hi = ~({11{b_n1_c[gk]}} & ma_1n[34:24]);
			wire [10:0] t2_hi = ~({11{b_p2_c[gk]}} & ma_2p[34:24]);
			wire [10:0] t3_hi = ~({11{b_n2_c[gk]}} & ma_2n[34:24]);
			wire [10:0] mag_hi_n = ~(~(t0_hi & t1_hi) | ~(t2_hi & t3_hi));
			wire [34:0] mag_n = {mag_hi_n, mag_mid_n, mag_lo_n};
			wire prev_neg_n;
			if (gk == 0) begin : g_pn0
				assign prev_neg_n = 1'b1;
			end else begin : g_pn
				assign prev_neg_n = ~b_neg_r[gk - 1];
			end

			if (gk == 0) begin : g_p0
				assign pp_n[0] = {27'h7FF_FFFF, ~mag_n[34], mag_n[34], mag_n[34], mag_n[33:0]};
			end else if (gk == 1) begin : g_p1
				assign pp_n[1] = {26'h3FF_FFFF, 1'b0, ~mag_n[34], mag_n[33:0], 1'b1, prev_neg_n};
			end else if (gk < 15) begin : g_pmid
				localparam integer SH = 2 * gk;
				localparam integer TOP = 64 - 36 - SH;
				if (TOP > 0) begin : g_top
					assign pp_n[gk] = {{TOP{1'b1}}, 1'b0, ~mag_n[34], mag_n[33:0], 1'b1, prev_neg_n, {(SH-2){1'b1}}};
				end else begin : g_notop
					assign pp_n[gk] = {1'b0, ~mag_n[34], mag_n[33:0], 1'b1, prev_neg_n, {(SH-2){1'b1}}};
				end
			end else if (gk == 15) begin : g_p15
				assign pp_n[15] = {mag_n[33:0], 1'b1, prev_neg_n, 28'hFFF_FFFF};
			end else begin : g_p16
				assign pp_n[16] = {mag_n[31:0], 1'b1, prev_neg_n, 30'h3FFF_FFFF};
			end
		end
	endgenerate

	/* S_MUL -> S_MUL2: 4:2 compressors reduce 17 -> 9 rows (3 XOR levels = <= 12 cmos3 total). */
	wire [63:0] r1_n0, r1_n1, r1_n2, r1_n3, r1_n4, r1_n5, r1_n6, r1_n7;
	wire [63:0] r1_n8 = pp_n[16];
	genvar gc;
	generate
		for (gc = 0; gc < 4; gc = gc + 1) begin : g_c42_s1
			wire [63:0] i0 = pp_n[4*gc + 0];
			wire [63:0] i1 = pp_n[4*gc + 1];
			wire [63:0] i2 = pp_n[4*gc + 2];
			wire [63:0] i3 = pp_n[4*gc + 3];
			wire [63:0] cout = (i0 & i1) | (i0 & i2) | (i1 & i2);
			wire [63:0] cin  = {cout[62:0], 1'b1};
			wire [63:0] s01  = i0 ^ i1;
			wire [63:0] s23  = i2 ^ i3;
			wire [63:0] sint = s01 ^ s23;
			wire [63:0] csum = sint ^ cin;
			wire [63:0] ccry = {(sint[62:0] & cin[62:0]) | (~sint[62:0] & i3[62:0]), 1'b1};
			if (gc == 0) begin : g0 assign r1_n0 = csum; assign r1_n1 = ccry; end
			if (gc == 1) begin : g1 assign r1_n2 = csum; assign r1_n3 = ccry; end
			if (gc == 2) begin : g2 assign r1_n4 = csum; assign r1_n5 = ccry; end
			if (gc == 3) begin : g3 assign r1_n6 = csum; assign r1_n7 = ccry; end
		end
	endgenerate

	/* S_MUL2 -> S_MUL3: invert the 9 rows once (~r1_0..8 sums to +P mod 2^64), then 9 -> 6 -> 4 rows. */
	wire [63:0] rt_0 = ~r1_0, rt_1 = ~r1_1, rt_2 = ~r1_2, rt_3 = ~r1_3;
	wire [63:0] rt_4 = ~r1_4, rt_5 = ~r1_5, rt_6 = ~r1_6, rt_7 = ~r1_7, rt_8 = ~r1_8;
	wire [63:0] w2a_s0 = rt_0 ^ rt_1 ^ rt_2;
	wire [63:0] w2a_c0 = {(rt_0[62:0] & rt_1[62:0]) | (rt_0[62:0] & rt_2[62:0]) | (rt_1[62:0] & rt_2[62:0]), 1'b0};
	wire [63:0] w2a_s1 = rt_3 ^ rt_4 ^ rt_5;
	wire [63:0] w2a_c1 = {(rt_3[62:0] & rt_4[62:0]) | (rt_3[62:0] & rt_5[62:0]) | (rt_4[62:0] & rt_5[62:0]), 1'b0};
	wire [63:0] w2a_s2 = rt_6 ^ rt_7 ^ rt_8;
	wire [63:0] w2a_c2 = {(rt_6[62:0] & rt_7[62:0]) | (rt_6[62:0] & rt_8[62:0]) | (rt_7[62:0] & rt_8[62:0]), 1'b0};
	wire [63:0] r2_n0  = w2a_s0 ^ w2a_c0 ^ w2a_s1;
	wire [63:0] r2_n1  = {(w2a_s0[62:0] & w2a_c0[62:0]) | (w2a_s0[62:0] & w2a_s1[62:0]) | (w2a_c0[62:0] & w2a_s1[62:0]), 1'b0};
	wire [63:0] r2_n2  = w2a_c1 ^ w2a_s2 ^ w2a_c2;
	wire [63:0] r2_n3  = {(w2a_c1[62:0] & w2a_s2[62:0]) | (w2a_c1[62:0] & w2a_c2[62:0]) | (w2a_s2[62:0] & w2a_c2[62:0]), 1'b0};

	/* S_MUL3 -> S_MSEL: 4:2 compressor 4 rows -> 2 rows (<= 9 cmos3). */
	wire [63:0] w3_cout = (r2_0 & r2_1) | (r2_0 & r2_2) | (r2_1 & r2_2);
	wire [63:0] w3_cin  = {w3_cout[62:0], 1'b0};
	wire [63:0] w3_sint = (r2_0 ^ r2_1) ^ (r2_2 ^ r2_3);
	wire [63:0] ms_n    = w3_sint ^ w3_cin;
	wire [63:0] mc_n    = {(w3_sint[62:0] & w3_cin[62:0]) | (~w3_sint[62:0] & r2_3[62:0]), 1'b0};

	/* S_MSEL: split 32-bit low adder so y[15:0], y[31:16], and each byte of c_hi drive <= 8 loads. */
	wire [32:0] m_lo_w    = fn_ks_add32({16'd0, m_s_r[15:0]}, {16'd0, m_c_r[15:0]}, 1'b0);
	wire [32:0] m_lo_w_hi = fn_ks_add32(m_s_lo_r3, m_c_lo_r3, 1'b0);
	wire        m_c32_w0  = fn_cout32(m_s_lo_r0, m_c_lo_r0);
	wire        m_c32_w1  = fn_cout32(m_s_lo_r1, m_c_lo_r1);
	wire        m_c32_w2  = fn_cout32(m_s_lo_r2, m_c_lo_r2);
	wire        m_c32_w3  = fn_cout32(m_s_lo_r4, m_c_lo_r4);
	wire [32:0] m_hi0_w   = fn_ks_add32(m_s_r[63:32], m_c_r[63:32], 1'b0);
	wire [32:0] m_hi1_w   = fn_ks_add32(m_s_r[63:32], m_c_r[63:32], 1'b1);
	wire [31:0] m_hi_w = {
		m_c32_w0 ? m_hi1_w[31:24] : m_hi0_w[31:24],
		m_c32_w1 ? m_hi1_w[23:16] : m_hi0_w[23:16],
		m_c32_w3 ? m_hi1_w[15:8]  : m_hi0_w[15:8],
		m_c32_w2 ? m_hi1_w[7:0]   : m_hi0_w[7:0]
	};
`else
	wire mul_en = (state == S_MUL || state == S_MUL2 || state == S_MUL3);
	/* 33x33 signed product via four 17x17 signed LAT=3 multipliers (<=9 cmos3 inside, 5 cycles total). */
	wire [33:0] p00, p01, p10, p11;
	am_mul_us #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) u_m00 (.clk(clk), .en(mul_en), .a(ma_lo), .b(mb_lo), .p(p00));
	am_mul_us #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) u_m01 (.clk(clk), .en(mul_en), .a(ma_lo), .b(mb_hi), .p(p01));
	am_mul_us #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) u_m10 (.clk(clk), .en(mul_en), .a(ma_hi), .b(mb_lo), .p(p10));
	am_mul_us #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) u_m11 (.clk(clk), .en(mul_en), .a(ma_hi), .b(mb_hi), .p(p11));

	/* S_MSEL: 3:2 CSA + 48-bit Kogge-Stone add on [63:16] directly from p00..p11. */
	wire [47:0] ms_a = {p11[31:0], p00[31:16]};
	wire [47:0] ms_b = {{14{p01[33]}}, p01};
	wire [47:0] ms_c = {{14{p10[33]}}, p10};
	wire [47:0] ms_s = ms_a ^ ms_b ^ ms_c;
	wire [47:0] ms_k = (ms_a & ms_b) | (ms_a & ms_c) | (ms_b & ms_c);
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [47:0] p_hi48 = ms_s + {ms_k[46:0], 1'b0};
`else
	wire [47:0] p_hi48 = fn_ks_add48(ms_s, {ms_k[46:0], 1'b0});
`endif
	wire [63:0] p_prod = {p_hi48, p00[15:0]};
`endif

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
			done  <= 1'b0;
			y     <= 32'd0;
			op_r  <= 2'd0;
			cnt   <= 6'd0;
`ifdef SYNTH_ASIC
			ma_p0   <= 33'd0; ma_p1 <= 33'd0; ma_p2 <= 33'd0; ma_p3 <= 33'd0;
			ma_n0   <= 33'd0; ma_n1 <= 33'd0; ma_n2 <= 33'd0; ma_n3 <= 33'd0;
			b_p1_a  <= 17'd0; b_p1_b <= 17'd0; b_p1_c <= 17'd0;
			b_n1_a  <= 17'd0; b_n1_b <= 17'd0; b_n1_c <= 17'd0;
			b_p2_a  <= 17'd0; b_p2_b <= 17'd0; b_p2_c <= 17'd0;
			b_n2_a  <= 17'd0; b_n2_b <= 17'd0; b_n2_c <= 17'd0;
			b_neg_r <= 17'd0;
			st_r0   <= S_IDLE; st_r1 <= S_IDLE; st_r2 <= S_IDLE;
			st_r3   <= S_IDLE; st_r4 <= S_IDLE; st_r5 <= S_IDLE;
			st_r6   <= S_IDLE; st_r7 <= S_IDLE; st_r8 <= S_IDLE; st_r9 <= S_IDLE;
			cnt5_r  <= 10'd0;
			st_idle_rep  <= {106{1'b1}};
			st_div_rep   <= 8'd0;
			y_div_en_rep <= 8'd0;
			y_mul_en_rep <= 8'd0;
			dzero_r      <= 4'd0;
			dd_cmp0 <= 16'd0; dd_cmp1 <= 16'd0; dd_cmp2 <= 16'd0;
			dd_cmp3 <= 16'd0; dd_cmp4 <= 16'd0;
			dd_sub_inv <= 1'b0;
			r1_0 <= 64'd0; r1_1 <= 64'd0; r1_2 <= 64'd0; r1_3 <= 64'd0;
			r1_4 <= 64'd0; r1_5 <= 64'd0; r1_6 <= 64'd0; r1_7 <= 64'd0; r1_8 <= 64'd0;
			r2_0 <= 64'd0; r2_1 <= 64'd0; r2_2 <= 64'd0; r2_3 <= 64'd0;
			m_s_r <= 64'd0;
			m_c_r <= 64'd0;
			m_s_lo_r0 <= 32'd0;
			m_c_lo_r0 <= 32'd0;
			m_s_lo_r1 <= 32'd0;
			m_c_lo_r1 <= 32'd0;
			m_s_lo_r2 <= 32'd0;
			m_c_lo_r2 <= 32'd0;
			m_s_lo_r3 <= 32'd0;
			m_c_lo_r3 <= 32'd0;
			m_s_lo_r4 <= 32'd0;
			m_c_lo_r4 <= 32'd0;
			op_lo_r <= 4'd0;
			neg_q_r <= 4'd0;
			neg_r_r <= 4'd0;
			op_r1_q <= 4'd0;
`else
			ma_hi <= 17'sd0;
			ma_lo <= 17'sd0;
			mb_hi <= 17'sd0;
			mb_lo <= 17'sd0;
`endif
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
`ifdef SYNTH_ASIC
			r1_0  <= r1_n0; r1_1  <= r1_n1; r1_2  <= r1_n2; r1_3  <= r1_n3;
			r1_4  <= r1_n4; r1_5  <= r1_n5; r1_6  <= r1_n6; r1_7  <= r1_n7; r1_8 <= r1_n8;
			r2_0  <= r2_n0; r2_1  <= r2_n1; r2_2  <= r2_n2; r2_3  <= r2_n3;
			m_s_r <= ms_n;
			m_c_r <= mc_n;
			m_s_lo_r0 <= ms_n[31:0];
			m_c_lo_r0 <= mc_n[31:0];
			m_s_lo_r1 <= ms_n[31:0];
			m_c_lo_r1 <= mc_n[31:0];
			m_s_lo_r2 <= ms_n[31:0];
			m_c_lo_r2 <= mc_n[31:0];
			m_s_lo_r3 <= ms_n[31:0];
			m_c_lo_r3 <= mc_n[31:0];
			m_s_lo_r4 <= ms_n[31:0];
			m_c_lo_r4 <= mc_n[31:0];

			/* Replicated control state FFs keep every enable fanout <= 16. */
			begin : b_nxt_rep
				reg [2:0] st_nxt;
				reg cnt5_nxt;
				reg div_go_nxt;
				st_nxt = state;
				cnt5_nxt = 1'b0;
				div_go_nxt = 1'b0;
				case (state)
				S_IDLE: if (start) begin
					st_nxt = is_div ? S_DIV : S_MUL;
					div_go_nxt = is_div;
				end
				S_MUL:  st_nxt = S_MUL2;
				S_MUL2: st_nxt = S_MUL3;
				S_MUL3: st_nxt = S_MSEL;
				S_MSEL: st_nxt = S_IDLE;
				S_DIV: begin
					if (cnt[5]) begin
						st_nxt = S_IDLE;
					end else begin
						st_nxt = S_DIV;
						cnt5_nxt = cnt_n[5];
						div_go_nxt = 1'b1;
					end
				end
				default: st_nxt = S_IDLE;
				endcase
				st_r0 <= st_nxt; st_r1 <= st_nxt; st_r2 <= st_nxt; st_r3 <= st_nxt; st_r4 <= st_nxt;
				st_r5 <= st_nxt; st_r6 <= st_nxt; st_r7 <= st_nxt; st_r8 <= st_nxt; st_r9 <= st_nxt;
				cnt5_r <= {10{cnt5_nxt}};
				st_idle_rep[9:0]   <= {10{(st_r0 == S_IDLE && !start) || (st_r0 == S_MSEL) || (st_r0 == S_DIV && cnt5_r[0])}};
				st_idle_rep[19:10] <= {10{(st_r1 == S_IDLE && !start) || (st_r1 == S_MSEL) || (st_r1 == S_DIV && cnt5_r[1])}};
				st_idle_rep[29:20] <= {10{(st_r2 == S_IDLE && !start) || (st_r2 == S_MSEL) || (st_r2 == S_DIV && cnt5_r[2])}};
				st_idle_rep[39:30] <= {10{(st_r3 == S_IDLE && !start) || (st_r3 == S_MSEL) || (st_r3 == S_DIV && cnt5_r[3])}};
				st_idle_rep[49:40] <= {10{(st_r4 == S_IDLE && !start) || (st_r4 == S_MSEL) || (st_r4 == S_DIV && cnt5_r[4])}};
				st_idle_rep[59:50] <= {10{(st_r5 == S_IDLE && !start) || (st_r5 == S_MSEL) || (st_r5 == S_DIV && cnt5_r[5])}};
				st_idle_rep[69:60] <= {10{(st_r6 == S_IDLE && !start) || (st_r6 == S_MSEL) || (st_r6 == S_DIV && cnt5_r[6])}};
				st_idle_rep[79:70] <= {10{(st_r7 == S_IDLE && !start) || (st_r7 == S_MSEL) || (st_r7 == S_DIV && cnt5_r[7])}};
				st_idle_rep[87:80] <= {8{(st_r8 == S_IDLE && !start) || (st_r8 == S_MSEL) || (st_r8 == S_DIV && cnt5_r[8])}};
				st_idle_rep[95:88] <= {8{(st_r9 == S_IDLE && !start) || (st_r9 == S_MSEL) || (st_r9 == S_DIV && cnt5_r[9])}};
				st_idle_rep[100:96]  <= {5{(st_r8 == S_IDLE && !start) || (st_r8 == S_MSEL) || (st_r8 == S_DIV && cnt5_r[8])}};
				st_idle_rep[105:101] <= {5{(st_r9 == S_IDLE && !start) || (st_r9 == S_MSEL) || (st_r9 == S_DIV && cnt5_r[9])}};
				st_div_rep <= {8{div_go_nxt}};
				y_mul_en_rep <= {8{(state == S_MUL3)}};
				y_div_en_rep <= {8{(state == S_DIV) && !cnt[5] && cnt_n[5]}};
			end

			if (st_idle_rep[0])  ma_p0[11:0]  <= a[11:0];
			if (st_idle_rep[1])  ma_p0[23:12] <= a[23:12];
			if (st_idle_rep[64]) ma_p0[32:24] <= {st_idle_rep[80] && a_signed && a[31], a[31:24]};
			if (st_idle_rep[2])  ma_p1[11:0]  <= a[11:0];
			if (st_idle_rep[3])  ma_p1[23:12] <= a[23:12];
			if (st_idle_rep[65]) ma_p1[32:24] <= {st_idle_rep[81] && a_signed && a[31], a[31:24]};
			if (st_idle_rep[4])  ma_p2[11:0]  <= a[11:0];
			if (st_idle_rep[5])  ma_p2[23:12] <= a[23:12];
			if (st_idle_rep[54]) ma_p2[32:24] <= {st_idle_rep[82] && a_signed && a[31], a[31:24]};
			if (st_idle_rep[6])  ma_p3[11:0]  <= a[11:0];
			if (st_idle_rep[7])  ma_p3[23:12] <= a[23:12];
			if (st_idle_rep[55]) ma_p3[32:24] <= {st_idle_rep[83] && a_signed && a[31], a[31:24]};
			if (st_idle_rep[8])  ma_n0[11:0]  <= ~a[11:0];
			if (st_idle_rep[9])  ma_n0[23:12] <= ~a[23:12];
			if (st_idle_rep[56]) ma_n0[32:24] <= ~{st_idle_rep[80] && a_signed && a[31], a[31:24]};
			if (st_idle_rep[10]) ma_n1[11:0]  <= ~a[11:0];
			if (st_idle_rep[11]) ma_n1[23:12] <= ~a[23:12];
			if (st_idle_rep[57]) ma_n1[32:24] <= ~{st_idle_rep[81] && a_signed && a[31], a[31:24]};
			if (st_idle_rep[12]) ma_n2[11:0]  <= ~a[11:0];
			if (st_idle_rep[13]) ma_n2[23:12] <= ~a[23:12];
			if (st_idle_rep[58]) ma_n2[32:24] <= ~{st_idle_rep[82] && a_signed && a[31], a[31:24]};
			if (st_idle_rep[14]) ma_n3[11:0]  <= ~a[11:0];
			if (st_idle_rep[15]) ma_n3[23:12] <= ~a[23:12];
			if (st_idle_rep[59]) ma_n3[32:24] <= ~{st_idle_rep[83] && a_signed && a[31], a[31:24]};

			if (st_idle_rep[16]) b_p1_a[8:0]  <= b_p1_w[8:0];
			if (st_idle_rep[17]) b_p1_a[16:9] <= b_p1_w[16:9];
			if (st_idle_rep[18]) b_p1_b[8:0]  <= b_p1_w[8:0];
			if (st_idle_rep[19]) b_p1_b[16:9] <= b_p1_w[16:9];
			if (st_idle_rep[20]) b_p1_c[8:0]  <= b_p1_w[8:0];
			if (st_idle_rep[21]) b_p1_c[16:9] <= b_p1_w[16:9];
			if (st_idle_rep[22]) b_n1_a[8:0]  <= b_n1_w[8:0];
			if (st_idle_rep[23]) b_n1_a[16:9] <= b_n1_w[16:9];
			if (st_idle_rep[24]) b_n1_b[8:0]  <= b_n1_w[8:0];
			if (st_idle_rep[25]) b_n1_b[16:9] <= b_n1_w[16:9];
			if (st_idle_rep[26]) b_n1_c[8:0]  <= b_n1_w[8:0];
			if (st_idle_rep[27]) b_n1_c[16:9] <= b_n1_w[16:9];
			if (st_idle_rep[28]) b_p2_a[8:0]  <= b_p2_w[8:0];
			if (st_idle_rep[29]) b_p2_a[16:9] <= b_p2_w[16:9];
			if (st_idle_rep[30]) b_p2_b[8:0]  <= b_p2_w[8:0];
			if (st_idle_rep[31]) b_p2_b[16:9] <= b_p2_w[16:9];
			if (st_idle_rep[32]) b_p2_c[8:0]  <= b_p2_w[8:0];
			if (st_idle_rep[33]) b_p2_c[16:9] <= b_p2_w[16:9];
			if (st_idle_rep[34]) b_n2_a[8:0]  <= b_n2_w[8:0];
			if (st_idle_rep[35]) b_n2_a[16:9] <= b_n2_w[16:9];
			if (st_idle_rep[36]) b_n2_b[8:0]  <= b_n2_w[8:0];
			if (st_idle_rep[37]) b_n2_b[16:9] <= b_n2_w[16:9];
			if (st_idle_rep[38]) b_n2_c[8:0]  <= b_n2_w[8:0];
			if (st_idle_rep[39]) b_n2_c[16:9] <= b_n2_w[16:9];

			if (st_idle_rep[40]) begin
				b_neg_r[7:0] <= b_neg_w_bus[7:0];
				op_r         <= op[1:0];
				op_lo_r      <= {4{(op[1:0] == 2'd0)}};
			end
			if (st_idle_rep[41]) begin
				neg_q        <= d_signed && (a[31] != b[31]);
				neg_q_r      <= {4{d_signed && (a[31] != b[31])}};
				neg_r        <= st_idle_rep[84] && d_signed && a[31];
				neg_r_r      <= {4{st_idle_rep[84] && d_signed && a[31]}};
				op_r1_q      <= {4{op[1]}};
				dzero        <= (b == 32'd0);
				dzero_r      <= {4{(b == 32'd0)}};
			end
			if (st_idle_rep[42]) b_neg_r[16:8] <= b_neg_w_bus[16:8];

			if (st_idle_rep[43]) dd[7:0]     <= b[7:0]   ^ ({8{st_idle_rep[85] && d_signed && b[31]}} & neg_b_mask[7:0]);
			if (st_idle_rep[66]) dd[15:8]    <= b[15:8]  ^ ({8{st_idle_rep[86] && d_signed && b[31]}} & neg_b_mask[15:8]);
			if (st_idle_rep[44]) dd[23:16]   <= b[23:16] ^ ({8{st_idle_rep[87] && d_signed && b[31]}} & neg_b_mask[23:16]);
			if (st_idle_rep[67]) dd[31:24]   <= b[31:24] ^ ({8{st_idle_rep[88] && d_signed && b[31]}} & neg_b_mask[31:24]);
			if (st_idle_rep[45]) dd_n[7:0]   <= ~(b[7:0]   ^ ({8{st_idle_rep[89] && d_signed && b[31]}} & neg_b_mask[7:0]));
			if (st_idle_rep[68]) dd_n[15:8]  <= ~(b[15:8]  ^ ({8{st_idle_rep[90] && d_signed && b[31]}} & neg_b_mask[15:8]));
			if (st_idle_rep[46]) dd_n[23:16] <= ~(b[23:16] ^ ({8{st_idle_rep[91] && d_signed && b[31]}} & neg_b_mask[23:16]));
			if (st_idle_rep[69]) dd_n[31:24] <= ~(b[31:24] ^ ({8{st_idle_rep[92] && d_signed && b[31]}} & neg_b_mask[31:24]));
			if (st_idle_rep[47]) dd_cmp0[7:0]  <= b[7:0]  ^ ({8{st_idle_rep[93] && d_signed && b[31]}} & neg_b_mask[7:0]);
			if (st_idle_rep[70]) dd_cmp0[15:8] <= b[15:8] ^ ({8{st_idle_rep[96] && d_signed && b[31]}} & neg_b_mask[15:8]);
			if (st_idle_rep[48]) dd_cmp1[7:0]  <= b[7:0]  ^ ({8{st_idle_rep[94] && d_signed && b[31]}} & neg_b_mask[7:0]);
			if (st_idle_rep[71]) dd_cmp1[15:8] <= b[15:8] ^ ({8{st_idle_rep[97] && d_signed && b[31]}} & neg_b_mask[15:8]);
			if (st_idle_rep[49]) dd_cmp2[7:0]  <= b[7:0]  ^ ({8{st_idle_rep[95] && d_signed && b[31]}} & neg_b_mask[7:0]);
			if (st_idle_rep[72]) dd_cmp2[15:8] <= b[15:8] ^ ({8{st_idle_rep[98] && d_signed && b[31]}} & neg_b_mask[15:8]);
			if (st_idle_rep[50]) dd_cmp3[7:0]  <= b[7:0]  ^ ({8{st_idle_rep[75] && d_signed && b[31]}} & neg_b_mask[7:0]);
			if (st_idle_rep[73]) dd_cmp3[15:8] <= b[15:8] ^ ({8{st_idle_rep[99] && d_signed && b[31]}} & neg_b_mask[15:8]);
			if (st_idle_rep[51]) dd_cmp4[7:0]  <= b[7:0]  ^ ({8{st_idle_rep[76] && d_signed && b[31]}} & neg_b_mask[7:0]);
			if (st_idle_rep[74]) dd_cmp4[15:8] <= b[15:8] ^ ({8{st_idle_rep[100] && d_signed && b[31]}} & neg_b_mask[15:8]);
			if (st_idle_rep[52]) a_r[15:0]   <= a[15:0];
			if (st_idle_rep[53]) a_r[31:16]  <= a[31:16];

			if (st_idle_rep[60])      cnt <= 6'd0;
			else if (st_div_rep[5])   cnt <= cnt_n;

			if (st_idle_rep[61])      dq[7:0]   <= a[7:0]   ^ ({8{st_idle_rep[77] && d_signed && a[31]}} & neg_a_mask[7:0]);
			else if (st_div_rep[0])   dq[7:0]   <= {dq[6:0], take};
			if (st_idle_rep[62])      dq[15:8]  <= a[15:8]  ^ ({8{st_idle_rep[78] && d_signed && a[31]}} & neg_a_mask[15:8]);
			else if (st_div_rep[6])   dq[15:8]  <= dq[14:7];
			if (st_idle_rep[63])      dq[23:16] <= a[23:16] ^ ({8{st_idle_rep[79] && d_signed && a[31]}} & neg_a_mask[23:16]);
			else if (st_div_rep[1])   dq[23:16] <= dq[22:15];
			if (st_idle_rep[77])      dq[31:24] <= a[31:24] ^ ({8{st_idle_rep[89] && d_signed && a[31]}} & neg_a_mask[31:24]);
			else if (st_div_rep[7])   dq[31:24] <= dq[30:23];

			if (st_idle_rep[78])      dr[7:0]   <= 8'd0;
			else if (st_div_rep[2])   dr[7:0]   <= dr_step[7:0];
			if (st_idle_rep[79])      dr[15:8]  <= 8'd0;
			else if (st_div_rep[2])   dr[15:8]  <= dr_step[15:8];
			if (st_idle_rep[80])      dr[23:16] <= 8'd0;
			else if (st_div_rep[3])   dr[23:16] <= dr_step[23:16];
			if (st_idle_rep[81])      dr[31:24] <= 8'd0;
			else if (st_div_rep[3])   dr[31:24] <= dr_step[31:24];
			if (st_idle_rep[82])      dr[32]    <= 1'b0;
			else if (st_div_rep[4])   dr[32]    <= dr_step[32];

			if (y_mul_en_rep[0])
				y[3:0]   <= op_lo_r[0] ? m_lo_w[3:0]   : m_hi_w[3:0];
			else if (y_div_en_rep[0])
				y[3:0]   <= dzero_r[0] ? (op_r1_q[0] ? a_r[3:0]   : 4'hF) : div_res[3:0];
			if (y_mul_en_rep[1])
				y[7:4]   <= op_lo_r[0] ? m_lo_w[7:4]   : m_hi_w[7:4];
			else if (y_div_en_rep[1])
				y[7:4]   <= dzero_r[0] ? (op_r1_q[0] ? a_r[7:4]   : 4'hF) : div_res[7:4];

			if (y_mul_en_rep[2])
				y[11:8]  <= op_lo_r[1] ? m_lo_w[11:8]  : m_hi_w[11:8];
			else if (y_div_en_rep[2])
				y[11:8]  <= dzero_r[1] ? (op_r1_q[1] ? a_r[11:8]  : 4'hF) : div_res[11:8];
			if (y_mul_en_rep[3])
				y[15:12] <= op_lo_r[1] ? m_lo_w[15:12] : m_hi_w[15:12];
			else if (y_div_en_rep[3])
				y[15:12] <= dzero_r[1] ? (op_r1_q[1] ? a_r[15:12] : 4'hF) : div_res[15:12];

			if (y_mul_en_rep[4])
				y[19:16] <= op_lo_r[2] ? m_lo_w_hi[19:16] : m_hi_w[19:16];
			else if (y_div_en_rep[4])
				y[19:16] <= dzero_r[2] ? (op_r1_q[2] ? a_r[19:16] : 4'hF) : div_res[19:16];
			if (y_mul_en_rep[5])
				y[23:20] <= op_lo_r[2] ? m_lo_w_hi[23:20] : m_hi_w[23:20];
			else if (y_div_en_rep[5])
				y[23:20] <= dzero_r[2] ? (op_r1_q[2] ? a_r[23:20] : 4'hF) : div_res[23:20];

			if (y_mul_en_rep[6])
				y[27:24] <= op_lo_r[3] ? m_lo_w_hi[27:24] : m_hi_w[27:24];
			else if (y_div_en_rep[6])
				y[27:24] <= dzero_r[3] ? (op_r1_q[3] ? a_r[27:24] : 4'hF) : div_res[27:24];
			if (y_mul_en_rep[7])
				y[31:28] <= op_lo_r[3] ? m_lo_w_hi[31:28] : m_hi_w[31:28];
			else if (y_div_en_rep[7])
				y[31:28] <= dzero_r[3] ? (op_r1_q[3] ? a_r[31:28] : 4'hF) : div_res[31:28];

			case (state)
			S_IDLE: begin
				if (start)
					state <= is_div ? S_DIV : S_MUL;
			end
			S_MUL:  state <= S_MUL2;
			S_MUL2: state <= S_MUL3;
			S_MUL3: state <= S_MSEL;
			S_MSEL: begin
				done <= 1'b1;
				state <= S_IDLE;
			end
			S_DIV: begin
				if (cnt[5]) begin
					done <= 1'b1;
					state <= S_IDLE;
				end
			end
			default: begin
				done <= 1'b0;
				state <= S_IDLE;
			end
			endcase
`else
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
`endif
		end
	end

`ifdef SYNTH_ASIC
	wire unused_ok = &{1'b0, dr[32], ar_co_cnt, m_hi0_w[32], m_hi1_w[32], m_lo_w[32:16], m_lo_w_hi[32], m_lo_w_hi[15:0], m_s_r[31:16], m_c_r[31:16], b_neg_r[16], dd[31:16], sub_lo[16], dd_sub_inv};
`else
	wire unused_ok = &{1'b0, dr[32], ar_co_cnt, p00[33:32], p11[33:32], ms_k[47], dd};
`endif
`endif
endmodule

`default_nettype wire
