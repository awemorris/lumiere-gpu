/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fpu_core_usp: unified single-lane floating-point / integer FPU core.
 * Computes FMA (a * b + c), FADD, FSUB, FMUL, FMSUB, FNMSUB, FNMADD,
 * FSGNJ, FMIN, FMAX, FROUND, FRACT, FCMP (FEQ, FLT, FLE, FNE),
 * conversions (FCVTWS, FCVTWUS, FCVTSW, FCVTSWU), and RISC-V M integer
 * multiplies (MUL, MULH, MULHSU, MULHU).
 *
 * Reuses one 33x33 signed multiplier (4 DSP48E1 slices under SYNTH_KINTEX7)
 * via front-end operand multiplexing, eliminating duplicate DSP slice
 * allocation across disparate execution pipelines.
 *
 * Supports LAT = 0 (combinational) and LAT = 4 (balanced 4-stage pipeline).
 * See spec/library/fp/am_fpu_core_usp.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fpu_core_usp #(
	parameter LAT = 0	/* latency: 0 = combinational, 4/5/6/7 = pipelined */
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire [4:0] op,
	input wire [2:0] rm,
	input wire sat,
	input wire [31:0] a,
	input wire [31:0] b,
	input wire [31:0] c,
	output wire [31:0] res
);
	/* Operation codes (matching ATG_FPU_* 1:1) */
	localparam [4:0] OP_FADD    = 5'd0;
	localparam [4:0] OP_FSUB    = 5'd1;
	localparam [4:0] OP_FMUL    = 5'd2;
	localparam [4:0] OP_FMADD   = 5'd3;
	localparam [4:0] OP_FMSUB   = 5'd4;
	localparam [4:0] OP_FNMSUB  = 5'd5;
	localparam [4:0] OP_FNMADD  = 5'd6;
	localparam [4:0] OP_FSGNJ   = 5'd7;
	localparam [4:0] OP_FMIN    = 5'd8;
	localparam [4:0] OP_FMAX    = 5'd9;
	localparam [4:0] OP_FCVTWS  = 5'd10;
	localparam [4:0] OP_FCVTWUS = 5'd11;
	localparam [4:0] OP_FCVTSW  = 5'd12;
	localparam [4:0] OP_FCVTSWU = 5'd13;
	localparam [4:0] OP_FEQ     = 5'd14;
	localparam [4:0] OP_FLT     = 5'd15;
	localparam [4:0] OP_FLE     = 5'd16;
	localparam [4:0] OP_FNE     = 5'd17;
	localparam [4:0] OP_FROUND  = 5'd18;
	localparam [4:0] OP_FRACT   = 5'd19;
	localparam [4:0] OP_MUL     = 5'd20;
	localparam [4:0] OP_MULH    = 5'd21;
	localparam [4:0] OP_MULHSU  = 5'd22;
	localparam [4:0] OP_MULHU   = 5'd23;

	/* Denormals flushed to zero with preserved sign */
	function [31:0] f_flush;
		input [31:0] x;
		f_flush = (x[30:23] == 8'd0) ? {x[31], 31'd0} : x;
	endfunction

	/* Extract 24-bit significands for FP multiplication */
	function [47:0] f_sig;
		input [30:0] a_in, b_in;
		f_sig = {a_in[30:23] != 8'd0 ? {1'b1, a_in[22:0]} : 24'd0,
			b_in[30:23] != 8'd0 ? {1'b1, b_in[22:0]} : 24'd0};
	endfunction

	/* fmin / fmax: NaN operand gives the other, -0 < +0 (4-byte parallel mag compare) */
	function [31:0] f_minmax;
		input [31:0] a0, b0;
		input is_max;
		reg [31:0] af, bf;
		reg na, nb, mag_eq, mag_lt, a_lt_b, b_lt_a;
		reg eq0, eq1, eq2, eq3, lt0, lt1, lt2, lt3;
		begin
			af = f_flush(a0);
			bf = f_flush(b0);
			na = (af[30:23] == 8'hFF) && (af[22:0] != 23'd0);
			nb = (bf[30:23] == 8'hFF) && (bf[22:0] != 23'd0);
			eq0 = (af[7:0]   == bf[7:0]);   lt0 = (af[7:0]   < bf[7:0]);
			eq1 = (af[15:8]  == bf[15:8]);  lt1 = (af[15:8]  < bf[15:8]);
			eq2 = (af[23:16] == bf[23:16]); lt2 = (af[23:16] < bf[23:16]);
			eq3 = (af[30:24] == bf[30:24]); lt3 = (af[30:24] < bf[30:24]);
			mag_eq = eq3 & eq2 & eq1 & eq0;
			mag_lt = lt3 | (eq3 & (lt2 | (eq2 & (lt1 | (eq1 & lt0)))));
			a_lt_b = (af[31] && !bf[31]) ||
			         (!af[31] && !bf[31] && mag_lt) ||
			         (af[31] && bf[31] && !mag_lt && !mag_eq);
			b_lt_a = (bf[31] && !af[31]) ||
			         (!bf[31] && !af[31] && !mag_lt && !mag_eq) ||
			         (bf[31] && af[31] && mag_lt);
			if (na && nb)
				f_minmax = 32'h7FC00000;
			else if (na)
				f_minmax = bf;
			else if (nb)
				f_minmax = af;
			else if (is_max)
				f_minmax = a_lt_b ? bf : af;
			else
				f_minmax = b_lt_a ? bf : af;
		end
	endfunction

	/* Floating point comparisons: 0: EQ, 1: LT, 2: LE, 3: NE (4-byte parallel compare) */
	function f_cmp;
		input [31:0] a0, b0;
		input [1:0] c_op;
		reg [31:0] af, bf;
		reg un, eq, lt, mag_eq, mag_lt;
		reg eq0, eq1, eq2, eq3, lt0, lt1, lt2, lt3;
		begin
			af = f_flush(a0);
			bf = f_flush(b0);
			un = ((af[30:23] == 8'hFF) && (af[22:0] != 23'd0)) ||
			     ((bf[30:23] == 8'hFF) && (bf[22:0] != 23'd0));
			eq0 = (af[7:0]   == bf[7:0]);   lt0 = (af[7:0]   < bf[7:0]);
			eq1 = (af[15:8]  == bf[15:8]);  lt1 = (af[15:8]  < bf[15:8]);
			eq2 = (af[23:16] == bf[23:16]); lt2 = (af[23:16] < bf[23:16]);
			eq3 = (af[30:24] == bf[30:24]); lt3 = (af[30:24] < bf[30:24]);
			mag_eq = eq3 & eq2 & eq1 & eq0;
			mag_lt = lt3 | (eq3 & (lt2 | (eq2 & (lt1 | (eq1 & lt0)))));
			eq = ((af[31] == bf[31]) && mag_eq) || (af[30:0] == 31'd0 && bf[30:0] == 31'd0);
			lt = !eq && ((af[31] && !bf[31]) ||
			             (!af[31] && !bf[31] && mag_lt) ||
			             (af[31] && bf[31] && !mag_lt && !mag_eq));
			case (c_op)
			2'd0: f_cmp = !un && eq;
			2'd1: f_cmp = !un && lt;
			2'd2: f_cmp = !un && (lt || eq);
			default: f_cmp = un || !eq;
			endcase
		end
	endfunction

	/* Saturate float to [0, 1] */
	function [31:0] f_sat;
		input [31:0] x;
		if (((x[30:23] == 8'hFF) && (x[22:0] != 23'd0)) || x[31])
			f_sat = 32'd0;
		else if (x[30] || ((x[29:23] == 7'h7F) && (|x[22:0])))
			f_sat = 32'h3F800000;
		else
			f_sat = x;
	endfunction

	/* Byte-wise 1-hot FMA C alignment shifter */
	function [76:0] f_fma3_cs_oh;
		input [9:0]  oh;
		input [30:0] pre;
		integer bj, bk, pidx;
		reg bval;
		begin
			for (bj = 0; bj < 77; bj = bj + 1) begin
				bval = 1'b0;
				for (bk = 0; bk < 10; bk = bk + 1) begin
					pidx = bj + 24 - 8 * bk;
					if (pidx >= 0 && pidx <= 30)
						bval = bval | (oh[bk] & pre[pidx]);
				end
				f_fma3_cs_oh[bj] = bval;
			end
		end
	endfunction

	/* 33x33 Multiplier operand multiplexing */
	function [65:0] mulops;
		input [4:0] o;
		input [31:0] a_in, b_in;
		reg [47:0] sg;
		begin
			case (o)
			OP_FMUL, OP_FMADD, OP_FMSUB, OP_FNMSUB, OP_FNMADD:
				sg = f_sig(a_in[30:0], b_in[30:0]);
			default:
				sg = f_sig(a_in[30:0], 31'h3F800000);
			endcase
			if (o <= OP_FNMADD || o == OP_FRACT)
				mulops = {9'd0, sg[23:0], 9'd0, sg[47:24]};
			else
				mulops = {(o == OP_MUL || o == OP_MULH) && b_in[31], b_in,
					o != OP_MULHU && a_in[31], a_in};
		end
	endfunction

	generate
	if (LAT == 0) begin : g_lat0
		/* 33x33 signed multiplier: exactly 4 DSP48E1 slices */
		wire [65:0] mo = mulops(op, a, b);
		wire [65:0] pr;
		am_mul_us #(.AW(33), .BW(33), .SIGNED(1), .LAT(0)) u_mul (
			.clk(clk),
			.en(en),
			.a(mo[32:0]),
			.b(mo[65:33]),
			.p(pr)
		);

		/* Integer rounding and integer-to-float conversions */
		wire [31:0] xf = f_flush(a);
		wire [24:0] n;
		am_fp_rint #(.LAT(0)) u_rint (
			.x(xf),
			.rm(op == OP_FRACT ? 3'd2 : rm),
			.n(n)
		);

		wire [31:0] nega;
		wire carry_unused;
		am_sub #(.W(32)) u_neg (
			.a(32'd0),
			.b(a),
			.bi(1'b0),
			.d(nega),
			.bo(carry_unused)
		);

		wire cvsw = (op == OP_FCVTSW);
		wire cvswu = (op == OP_FCVTSWU);
		wire [31:0] iv;
		am_fp_i2f #(.LAT(0)) u_i2f (
			.s(cvsw ? a[31] : cvswu ? 1'b0 : xf[31]),
			.n(cvsw ? (a[31] ? nega : a) : cvswu ? a : {7'd0, n}),
			.rm((cvsw || cvswu) ? rm : 3'd0),
			.r(iv)
		);

		/* fround */
		wire [31:0] fl = (xf[30:23] == 8'hFF && xf[22:0] != 23'd0) ? 32'h7FC00000 :
			(xf[30:23] >= 8'd150 || xf[30:23] == 8'd0) ? xf : iv;

		/* Fused datapath operands */
		reg [31:0] fx, fy, fz;
		reg [2:0] rr;
		reg noc;
		always @(*) begin
			fx = a;
			fy = 32'h3F800000;
			fz = b;
			noc = 1'b0;
			rr = rm;
			case (op)
			OP_FADD:   ;
			OP_FSUB:   fz = {!b[31], b[30:0]};
			OP_FMUL:   begin
				fy = b;
				noc = 1'b1;
			end
			OP_FMADD:  begin
				fy = b;
				fz = c;
			end
			OP_FMSUB:  begin
				fy = b;
				fz = {!c[31], c[30:0]};
			end
			OP_FNMSUB: begin
				fx = {!a[31], a[30:0]};
				fy = b;
				fz = c;
			end
			OP_FNMADD: begin
				fx = {!a[31], a[30:0]};
				fy = b;
				fz = {!c[31], c[30:0]};
			end
			OP_FRACT:  begin
				fz = {!fl[31], fl[30:0]};
				rr = 3'd0;
			end
			default: ;
			endcase
		end

		wire [31:0] fr, ri;
		am_fp_fma_p #(.LAT(0)) u_fma (
			.clk(1'b0),
			.rst_n(1'b1),
			.en(1'b1),
			.a0(fx),
			.b0(fy),
			.c0(fz),
			.rm(rr),
			.noc(noc),
			.p(pr[47:0]),
			.r(fr)
		);

		am_fp_f2i #(.LAT(0)) u_f2i (
			.clk(clk),
			.rst_n(rst_n),
			.en(en),
			.x(xf),
			.n(n),
			.uns(op == OP_FCVTWUS),
			.r(ri)
		);

		/* Operation result multiplexing */
		wire fma = (op <= OP_FNMADD) || (op == OP_FRACT);
		reg [31:0] rs;
		reg flt;
		always @(*) begin
			flt = 1'b1;
			rs = 32'd0;
			if (fma)
				rs = fr;
			else begin
				case (op)
				OP_FSGNJ:   rs = {b[31], a[30:0]};
				OP_FMIN:    rs = f_minmax(a, b, 1'b0);
				OP_FMAX:    rs = f_minmax(a, b, 1'b1);
				OP_FCVTWS, OP_FCVTWUS: rs = ri;
				OP_FCVTSW, OP_FCVTSWU: rs = iv;
				OP_FEQ:     rs = {32{f_cmp(a, b, 2'd0)}};
				OP_FLT:     rs = {32{f_cmp(a, b, 2'd1)}};
				OP_FLE:     rs = {32{f_cmp(a, b, 2'd2)}};
				OP_FNE:     rs = {32{f_cmp(a, b, 2'd3)}};
				OP_FROUND:  rs = fl;
				OP_MUL:     rs = pr[31:0];
				OP_MULH, OP_MULHSU, OP_MULHU: rs = pr[63:32];
				default: ;
				endcase
			end
			case (op)
			OP_FCVTWS, OP_FCVTWUS, OP_FEQ, OP_FLT, OP_FLE, OP_FNE,
			OP_MUL, OP_MULH, OP_MULHSU, OP_MULHU: flt = 1'b0;
			default: ;
			endcase
		end

		assign res = (sat && flt) ? f_sat(rs) : rs;
		wire unused_c0 = &{1'b0, carry_unused, pr[65:64], clk, rst_n};
	end else begin : g_lat4
		/*
		 * Real 4-Stage Physical Pipeline:
		 * Stage 1 (Cycle 1): Front-End Operands (Register 1)
		 * Stage 2 (Cycle 2): Multiplier AREG/BREG (Register 2)
		 * Stage 3 (Cycle 3): Multiplier MREG Cascade (Register 3)
		 * Stage 4 (Cycle 4): Multiplier PREG Output arrives, Post-Addition, Normalization, Rounding (Register 4)
		 */

		/* --- Stage 1: Front-end operands (Register 1) --- */
		wire        mo_use_b = (op == OP_FMUL || op == OP_FMADD || op == OP_FMSUB || op == OP_FNMSUB || op == OP_FNMADD);
		wire        mo_is_fp = (op <= OP_FNMADD || op == OP_FRACT);
		wire        mo_a_nz  = (a[30:23] != 8'd0);
		wire        mo_b_nz  = (b[30:23] != 8'd0);
		wire [23:0] mo_sig_a = mo_a_nz ? {1'b1, a[22:0]} : 24'd0;
		wire [23:0] mo_sig_b = mo_use_b ? (mo_b_nz ? {1'b1, b[22:0]} : 24'd0) : 24'h800000;
		wire        mo_hi_sgn = (op == OP_MUL || op == OP_MULH) && b[31];
		wire        mo_lo_sgn = (op != OP_MULHU) && a[31];
		wire [65:0] mo_s0 = mo_is_fp ?
			{9'd0, mo_sig_b, 9'd0, mo_sig_a} :
			{mo_hi_sgn, b, mo_lo_sgn, a};

		(* equivalent_register_removal = "no", max_fanout = 16 *) reg [31:0] s1_a;
		(* equivalent_register_removal = "no" *) reg [31:0] s1_b, s1_c;
		reg        s1_rint_en;
		reg [4:0]  s1_rint_sh;
		reg        s1_rint_e_ge150;
		reg [3:0]  s1_rint_st4;
		wire       s0r_e_ge150 = a[30] && (|a[29:28] || (a[27] && (a[26] || (a[25] && a[24]))));
		wire       s0r_in_range = !s0r_e_ge150 && (a[30] || (&a[29:24]));
		wire [4:0] s0r_sh;
		wire       carry_unused0_rsh;
		am_sub #(.W(5)) u_s0r_sh (.a(5'd21), .b(a[27:23]), .bi(1'b0), .d(s0r_sh), .bo(carry_unused0_rsh));
		wire       s0r_e_lt126 = !a[30] && !(&a[29:24]);
		wire       s0r_e_hi011 = (a[30:28] == 3'b011) && (&a[27:24]);
		wire       s0r_e_hi100 = (a[30:28] == 3'b100);
		wire [22:0] s0r_st_bits;
		genvar g_rku0;
		for (g_rku0 = 0; g_rku0 <= 20; g_rku0 = g_rku0 + 1) begin : g_s0r_st
			localparam [4:0] MAX_E5_0 = 20 - g_rku0;
			assign s0r_st_bits[g_rku0] = a[g_rku0] && (s0r_e_hi011 || (s0r_e_hi100 && (a[27:23] <= MAX_E5_0)));
		end
		assign s0r_st_bits[21] = a[21] && s0r_e_hi011;
		assign s0r_st_bits[22] = a[22] && s0r_e_hi011 && !a[23];
		wire [3:0] s0r_st4 = {
			(s0r_e_lt126 && (a[30:23] != 8'd0)) || (|s0r_st_bits[22:18]),
			|s0r_st_bits[17:12],
			|s0r_st_bits[11:6],
			|s0r_st_bits[5:0]
		};
		reg [4:0]  s1_op;
		reg [2:0]  s1_rm;
		reg        s1_sat;
		reg [65:0] s1_mo;

		always @(posedge clk) begin
			if (en) begin
				s1_a            <= a;
				s1_rint_en      <= s0r_in_range;
				s1_rint_sh      <= s0r_sh;
				s1_rint_e_ge150 <= s0r_e_ge150;
				s1_rint_st4     <= s0r_st4;
				s1_b            <= b;
				s1_c            <= c;
				s1_op           <= op;
				s1_rm           <= rm;
				s1_sat          <= sat;
				s1_mo           <= mo_s0;
			end
		end

		/* 33x33 multiplier with LAT=3 (Stage 1 -> Stage 4) */
		wire [65:0] pr_s4;
		am_mul_us #(.AW(33), .BW(33), .SIGNED(1), .LAT(3)) u_mul4 (
			.clk(clk),
			.en(en),
			.a(s1_mo[32:0]),
			.b(s1_mo[65:33]),
			.p(pr_s4)
		);

		/* Early rounding & negation in Stage 1 -> latched into Stage 2 */
		wire        s1r_enz = (s1_a[30:23] != 8'd0);
		wire        s1r_xs  = s1r_enz && s1_a[31];
		wire [23:0] s1r_m   = {s1r_enz, s1_a[22:0]};
		wire        s1r_st  = |s1_rint_st4;

		/* Two-stage right shift of significand for integer rounding (s1_rint_sh is 0..23 when s1_rint_en is set). */
		wire [26:0] s1r_pad = {3'd0, 1'b1, s1_a[22:0]};
		wire [23:0] s1r_sh1;
		genvar g_rsh1;
		for (g_rsh1 = 0; g_rsh1 < 24; g_rsh1 = g_rsh1 + 1) begin : g_s1r_sh1
			assign s1r_sh1[g_rsh1] =
				(s1_rint_sh[1:0] == 2'd0) ? s1r_pad[g_rsh1]     :
				(s1_rint_sh[1:0] == 2'd1) ? s1r_pad[g_rsh1 + 1] :
				(s1_rint_sh[1:0] == 2'd2) ? s1r_pad[g_rsh1 + 2] :
				                            s1r_pad[g_rsh1 + 3];
		end
		wire [43:0] s1r_sh1_pad = {20'd0, s1r_sh1};
		wire        s1r_en_lo   = s1_rint_en && !s1_rint_sh[4];
		wire        s1r_en_hi   = s1_rint_en && s1_rint_sh[4] && !s1_rint_sh[3];
		wire [23:0] s1r_sh_raw;
		genvar g_rsh2;
		for (g_rsh2 = 0; g_rsh2 < 24; g_rsh2 = g_rsh2 + 1) begin : g_s1r_sh2
			if (g_rsh2 >= 12) begin : g_hi12
				assign s1r_sh_raw[g_rsh2] = s1r_en_lo ? (
					(s1_rint_sh[3:2] == 2'd0) ? s1r_sh1_pad[g_rsh2]     :
					(s1_rint_sh[3:2] == 2'd1) ? s1r_sh1_pad[g_rsh2 + 4] :
					(s1_rint_sh[3:2] == 2'd2) ? s1r_sh1_pad[g_rsh2 + 8] :
					                            1'b0) : 1'b0;
			end else if (g_rsh2 >= 8) begin : g_mid4
				wire lo4 =
					(s1_rint_sh[3:2] == 2'd0) ? s1r_sh1_pad[g_rsh2]      :
					(s1_rint_sh[3:2] == 2'd1) ? s1r_sh1_pad[g_rsh2 + 4]  :
					(s1_rint_sh[3:2] == 2'd2) ? s1r_sh1_pad[g_rsh2 + 8]  :
					                            s1r_sh1_pad[g_rsh2 + 12];
				assign s1r_sh_raw[g_rsh2] = s1r_en_lo && lo4;
			end else begin : g_lo8
				wire lo4 =
					(s1_rint_sh[3:2] == 2'd0) ? s1r_sh1_pad[g_rsh2]      :
					(s1_rint_sh[3:2] == 2'd1) ? s1r_sh1_pad[g_rsh2 + 4]  :
					(s1_rint_sh[3:2] == 2'd2) ? s1r_sh1_pad[g_rsh2 + 8]  :
					                            s1r_sh1_pad[g_rsh2 + 12];
				wire hi2 = s1r_en_hi && (s1_rint_sh[2] ? s1r_sh1_pad[g_rsh2 + 20] : s1r_sh1_pad[g_rsh2 + 16]);
				assign s1r_sh_raw[g_rsh2] = (s1r_en_lo && lo4) || hi2;
			end
		end

		/* Precompute rounded-up integer magnitude in parallel with rounding decision. */
		wire [22:0] s1r_q = s1r_sh_raw[23:1];
		wire [23:0] s1r_q_p1;
		wire        carry_unused1_rint;
		am_add #(.W(24)) u_s1r_inc (
			.a({1'b0, s1r_q}),
			.b(24'd0),
			.ci(1'b1),
			.s(s1r_q_p1),
			.co(carry_unused1_rint)
		);

		wire [31:0] s1_nega;
		wire carry_unused1_neg;
		am_sub #(.W(32)) u_neg1 (
			.a(32'd0),
			.b(s1_a),
			.bi(1'b0),
			.d(s1_nega),
			.bo(carry_unused1_neg)
		);

		/* FRACT: exact fractional bits for 127 <= exp <= 149 via i2f normalizer;
		 * negative -1 < x < 0 routes through FMA with c = +1.0. */
		wire s1_op_neg_s  = (s1_op == OP_FCVTSW);
		wire s1_op_negu   = (s1_op == OP_FCVTSWU);
		wire s1_is_fround = (s1_op == OP_FROUND);
		wire s1_is_fract  = (s1_op == OP_FRACT);
		wire s1_a_exp0_w  = (s1_a[30:23] == 8'd0);
		wire s1_e_lt127   = !s1_a[30] && !(&s1_a[29:23]);
		wire s1_e_ge150_w = (s1_a[30:23] >= 8'd150);
		wire s1_e_ff_w    = (s1_a[30:23] == 8'hFF);
		wire s1_fract_fma_w = s1_is_fract && s1_a[31] && !s1_a_exp0_w && s1_e_lt127;

		/* Two's complement commutes with left shift mod 2^23, reusing u_neg1 */
		wire [22:0] s1_frac_m   = s1_a[31] ? s1_nega[22:0] : s1_a[22:0];
		wire [22:0] s1_frac_src = s1_a[30] ? {s1_frac_m[21:0], 1'b0} : s1_frac_m;
		wire [4:0]  s1_frac_amt = s1_a[30] ? s1_a[27:23] : 5'd0;
		wire [22:0] s1_frac_val;
		am_shift #(.W(23), .SW(5), .DIR(2)) u_frac1_sh (
			.a(s1_frac_src),
			.amt(s1_frac_amt),
			.left(1'b1),
			.arith(1'b0),
			.y(s1_frac_val)
		);

		wire        s1_is_i2f   = s1_op_neg_s || s1_op_negu || s1_is_fract;
		wire        s1_s_val    = s1_op_neg_s ? s1_a[31] : (s1_op_negu || s1_is_fract) ? 1'b0 : s1_a[31];
		wire [31:0] s1_i2f_base = (s1_op_neg_s && s1_a[31]) ? s1_nega : s1_a;

		/* Round-up select from the rounding mode, sign, guard, sticky and LSB bits. */
		wire s1r_g       = s1r_sh_raw[0];
		wire s1r_rm_dir  = (s1_rm == 3'd2 && s1r_xs) || (s1_rm == 3'd3 && !s1r_xs);
		wire s1r_rm_rne  = (s1_rm != 3'd1) && (s1_rm != 3'd2) && (s1_rm != 3'd3) && (s1_rm != 3'd4);
		wire s1r_pick_en = !s1_is_i2f && !s1_rint_e_ge150;
		wire s1r_pick_st = s1r_pick_en && s1r_rm_dir && s1r_st;
		wire s1r_pick_g1 = s1r_pick_en && (s1r_rm_dir || (s1_rm == 3'd4) || (s1r_rm_rne && s1r_st));
		wire s1r_pick_rn = s1r_pick_en && s1r_rm_rne;
		wire s1_pick_qp1 = s1r_pick_st || (s1r_g && (s1r_pick_g1 || (s1r_pick_rn && s1r_q[0])));

		wire [22:0] s1_norm_fast   = s1_is_i2f ? s1_i2f_base[22:0] : (s1_rint_e_ge150 ? s1r_m[22:0] : s1r_q);
		wire        s1_norm23_fast = s1_is_fract ? 1'b0 : s1_is_i2f ? s1_i2f_base[23] : (s1_rint_e_ge150 && s1r_m[23]);
		wire [31:0] s1_norm_in;
		assign s1_norm_in[31:24] = (!s1_is_fract && s1_is_i2f) ? s1_i2f_base[31:24] : 8'd0;
		assign s1_norm_in[23]    = s1_pick_qp1 ? s1r_q_p1[23] : s1_norm23_fast;
		genvar g_nin;
		for (g_nin = 0; g_nin < 23; g_nin = g_nin + 1) begin : g_s1_norm_in
			assign s1_norm_in[g_nin] = s1_is_fract ? s1_frac_val[g_nin] :
			                           s1_pick_qp1 ? s1r_q_p1[g_nin] :
			                                         s1_norm_fast[g_nin];
		end

		wire s1_a_nan_w    = s1_e_ff_w && (s1_a[22:0] != 23'd0);
		wire s1_fl_ov_nan  = s1_is_fract ? s1_e_ff_w : (s1_is_fround && s1_a_nan_w);
		wire s1_fl_ov_pass = s1_is_fract ? (!s1_a[31] && !s1_a_exp0_w && s1_e_lt127) :
		                     (s1_is_fround && !s1_a_nan_w && (s1_e_ge150_w || s1_a_exp0_w));
		wire s1_fl_ov_zero = s1_is_fract && (s1_a_exp0_w || (s1_e_ge150_w && !s1_e_ff_w));

		wire s1_fy_b_w   = (s1_op == OP_FMUL || s1_op == OP_FMADD || s1_op == OP_FMSUB || s1_op == OP_FNMSUB || s1_op == OP_FNMADD);
		wire s1_fz_c_w   = (s1_op == OP_FMADD || s1_op == OP_FMSUB || s1_op == OP_FNMSUB || s1_op == OP_FNMADD);
		wire s1_fx_neg_w = (s1_op == OP_FNMSUB || s1_op == OP_FNMADD);
		wire s1_fz_neg_w = (s1_op == OP_FSUB || s1_op == OP_FMSUB || s1_op == OP_FNMADD);
		wire s1_fz_z_w   = (s1_op == OP_FMUL);
		wire s1_noc_w    = (s1_op == OP_FMUL);
		wire s1_rr_z_w   = s1_is_fract;
		wire s1_b_exp0_w = (s1_b[30:23] == 8'd0);
		wire s1_c_exp0_w = (s1_c[30:23] == 8'd0);
		wire s1_b_nan_w  = (s1_b[30:23] == 8'hFF) && (s1_b[22:0] != 23'd0);
		wire s1_c_nan_w  = (s1_c[30:23] == 8'hFF) && (s1_c[22:0] != 23'd0);
		wire s1_a_inf_w  = s1_e_ff_w && (s1_a[22:0] == 23'd0);
		wire s1_b_inf_w  = (s1_b[30:23] == 8'hFF) && (s1_b[22:0] == 23'd0);
		wire s1_c_inf_w  = (s1_c[30:23] == 8'hFF) && (s1_c[22:0] == 23'd0);

		/* Precompute FMA exponent sums in Stage 1 (FRACT uses c = +1.0, exp = 127) */
		wire [7:0]  s1_ey = s1_fy_b_w ? s1_b[30:23] : 8'd127;
		wire [7:0]  s1_ez = s1_noc_w  ? 8'd0 : s1_is_fract ? 8'd127 : s1_fz_c_w ? s1_c[30:23] : s1_b[30:23];
		wire [11:0] s1_fma_ab, s1_fma_c150, s1_fma_c152;
		wire [2:0]  s1_fma_carry_unused;
		am_add #(.W(12)) u_fma1_ab   (.a({4'd0, s1_a[30:23]}), .b({4'd0, s1_ey}), .ci(1'b0), .s(s1_fma_ab),   .co(s1_fma_carry_unused[0]));
		am_add #(.W(12)) u_fma1_c150 (.a({4'd0, s1_ez}),      .b(12'd150),        .ci(1'b0), .s(s1_fma_c150), .co(s1_fma_carry_unused[1]));
		am_add #(.W(12)) u_fma1_c152 (.a({4'd0, s1_ez}),      .b(12'd152),        .ci(1'b0), .s(s1_fma_c152), .co(s1_fma_carry_unused[2]));

		/* Precompute Stage 1 byte-wise compare flags on s1_a, s1_b (combined in Stage 2) */
		wire [30:0] s1_am = s1_a_exp0_w ? 31'd0 : s1_a[30:0];
		wire [30:0] s1_bm = s1_b_exp0_w ? 31'd0 : s1_b[30:0];
		wire [3:0]  s1_eq_b = {
			(s1_am[30:24] == s1_bm[30:24]),
			(s1_am[23:16] == s1_bm[23:16]),
			(s1_am[15:8]  == s1_bm[15:8]),
			(s1_am[7:0]   == s1_bm[7:0])
		};
		wire [3:0]  s1_lt_b = {
			(s1_am[30:24] < s1_bm[30:24]),
			(s1_am[23:16] < s1_bm[23:16]),
			(s1_am[15:8]  < s1_bm[15:8]),
			(s1_am[7:0]   < s1_bm[7:0])
		};

		/* --- Stage 2: Pipeline match & unified normalizer / compare (Register 2) --- */
		reg [31:0] s2_a, s2_b, s2_c;
		reg [4:0]  s2_op;
		reg [2:0]  s2_rm;
		reg        s2_sat;
		reg [31:0] s2_norm_in;
		reg        s2_is_i2f, s2_is_fract, s2_fract_fma;
		reg        s2_s_val;
		reg        s2_fl_ov_nan, s2_fl_ov_pass, s2_fl_ov_zero;
		reg [3:0]  s2_eq_b, s2_lt_b;
		reg [11:0] s2_fma_ab, s2_fma_c150, s2_fma_c152;
		reg        s2_fy_b, s2_fz_c, s2_fx_neg, s2_fz_neg, s2_fz_z, s2_noc_r, s2_rr_z;
		reg        s2_a_exp0, s2_b_exp0, s2_c_exp0;
		reg        s2_a_nan,  s2_b_nan,  s2_c_nan;
		reg        s2_a_inf,  s2_b_inf,  s2_c_inf;

		always @(posedge clk) begin
			if (en) begin
				s2_a          <= s1_a;
				s2_b          <= s1_b;
				s2_c          <= s1_c;
				s2_op         <= s1_op;
				s2_rm         <= s1_rm;
				s2_sat        <= s1_sat;
				s2_norm_in    <= s1_norm_in;
				s2_is_i2f     <= s1_is_i2f;
				s2_is_fract   <= s1_is_fract;
				s2_fract_fma  <= s1_fract_fma_w;
				s2_s_val      <= s1_s_val;
				s2_fl_ov_nan  <= s1_fl_ov_nan;
				s2_fl_ov_pass <= s1_fl_ov_pass;
				s2_fl_ov_zero <= s1_fl_ov_zero;
				s2_eq_b       <= s1_eq_b;
				s2_lt_b       <= s1_lt_b;
				s2_fma_ab     <= s1_fma_ab;
				s2_fma_c150   <= s1_fma_c150;
				s2_fma_c152   <= s1_fma_c152;
				s2_fy_b       <= s1_fy_b_w;
				s2_fz_c       <= s1_fz_c_w;
				s2_fx_neg     <= s1_fx_neg_w;
				s2_fz_neg     <= s1_fz_neg_w;
				s2_fz_z       <= s1_fz_z_w;
				s2_noc_r      <= s1_noc_w;
				s2_rr_z       <= s1_rr_z_w;
				s2_a_exp0     <= s1_a_exp0_w;
				s2_b_exp0     <= s1_b_exp0_w;
				s2_c_exp0     <= s1_c_exp0_w;
				s2_a_nan      <= s1_a_nan_w;
				s2_b_nan      <= s1_b_nan_w;
				s2_c_nan      <= s1_c_nan_w;
				s2_a_inf      <= s1_a_inf_w;
				s2_b_inf      <= s1_b_inf_w;
				s2_c_inf      <= s1_c_inf_w;
			end
		end

		/* Stage 2: unified 32-bit normalizer shared by i2f, fround, and fract */
		wire [31:0] s2_xf = s2_a_exp0 ? {s2_a[31], 31'd0} : s2_a;
		wire [31:0] s2_bf = s2_b_exp0 ? {s2_b[31], 31'd0} : s2_b;
		wire [4:0]  s2_msb;
		wire        s2_nz;
		am_msb #(.W(32), .SW(5)) u_s2_msb (
			.a(s2_norm_in),
			.n(s2_msb),
			.nz(s2_nz)
		);
		wire [31:0] s2_w;
		am_shift #(.W(32), .SW(5), .DIR(2)) u_s2_norm_sh (
			.a(s2_norm_in),
			.amt(~s2_msb),
			.left(1'b1),
			.arith(1'b0),
			.y(s2_w)
		);
		wire [7:0] s2_e;
		wire       carry_unused2_e;
		am_add #(.W(8)) u_s2_exp (
			.a(s2_is_fract ? 8'd104 : 8'd127),
			.b({3'd0, s2_msb}),
			.ci(1'b0),
			.s(s2_e),
			.co(carry_unused2_e)
		);

		wire [31:0] s3_ri;
		am_fp_f2i #(.LAT(1)) u_f2i2 (
			.clk(clk),
			.rst_n(rst_n),
			.en(en),
			.x(s2_xf),
			.n(s2_norm_in[24:0]),
			.uns(s2_op == OP_FCVTWUS),
			.r(s3_ri)
		);

		/* Stage 2 FMA operand & special-case formation (FRACT uses constant c = +1.0) */
		wire [31:0] s2_fx = {s2_a[31] ^ s2_fx_neg, s2_a[30:0]};
		wire [31:0] s2_fy = s2_fy_b ? s2_b : 32'h3F800000;
		wire [31:0] s2_fz_src  = s2_fz_c ? s2_c : s2_b;
		wire [31:0] s2_fz_norm = s2_fz_z ? 32'd0 : {s2_fz_src[31] ^ s2_fz_neg, s2_fz_src[30:0]};
		wire [31:0] s2_fz = s2_is_fract ? 32'h3F800000 : s2_fz_norm;
		wire [2:0]  s2_rr = s2_rr_z ? 3'd0 : s2_rm;
		wire        s2_noc = s2_noc_r;

		wire        s2_fz_exp0 = s2_fz_z ? 1'b1 : s2_is_fract ? 1'b0 : s2_fz_c ? s2_c_exp0 : s2_b_exp0;
		wire [31:0] s2_fma_c = s2_fz_exp0 ? {s2_fz[31], 31'd0} : s2_fz;

		wire s2_fma_nan_a = s2_a_nan;
		wire s2_fma_nan_b = s2_fy_b && s2_b_nan;
		wire s2_fma_nan_c = !s2_noc && !s2_is_fract && (s2_fz_c ? s2_c_nan : s2_b_nan);
		wire s2_fma_inf_a = s2_a_inf;
		wire s2_fma_inf_b = s2_fy_b && s2_b_inf;
		wire s2_fma_inf_c = !s2_noc && !s2_is_fract && (s2_fz_c ? s2_c_inf : s2_b_inf);
		wire s2_fma_za    = s2_a_exp0;
		wire s2_fma_zb    = s2_fy_b && s2_b_exp0;
		wire s2_fma_sp_w  = s2_fx[31] ^ s2_fy[31];
		wire s2_fma_sc_w  = s2_fz[31];
		wire s2_fma_spec_nan_w    = s2_fma_nan_a || s2_fma_nan_b || s2_fma_nan_c || (s2_fma_inf_a && s2_fma_zb) || (s2_fma_inf_b && s2_fma_za) || ((s2_fma_inf_a || s2_fma_inf_b) && s2_fma_inf_c && (s2_fma_sp_w != s2_fma_sc_w));
		wire s2_fma_spec_inf_ab_w = (s2_fma_inf_a || s2_fma_inf_b) && !s2_fma_spec_nan_w;
		wire s2_fma_spec_inf_c_w  = s2_fma_inf_c && !s2_fma_spec_nan_w && !s2_fma_spec_inf_ab_w;
		wire s2_fma_spec_hit_w    = s2_fma_nan_a || s2_fma_nan_b || s2_fma_nan_c || s2_fma_inf_a || s2_fma_inf_b || s2_fma_inf_c || s2_fma_za || s2_fma_zb;

		wire [11:0] s2_fma_k, s2_fma_kp2;
		wire [1:0]  s2_fma_sub_carry_unused;
		am_sub #(.W(12)) u_fma2_k   (.a(s2_fma_c150), .b(s2_fma_ab), .bi(1'b0), .d(s2_fma_k),   .bo(s2_fma_sub_carry_unused[0]));
		am_sub #(.W(12)) u_fma2_kp2 (.a(s2_fma_c152), .b(s2_fma_ab), .bi(1'b0), .d(s2_fma_kp2), .bo(s2_fma_sub_carry_unused[1]));

		/* Unified Stage 2 compare, fmin/fmax, and fsgnj precompute (muxed in Stage 3) */
		wire s2_cmp_un     = s2_a_nan || s2_b_nan;
		wire s2_mag_eq     = &s2_eq_b;
		wire s2_mag_lt     = s2_lt_b[3] | (s2_eq_b[3] & (s2_lt_b[2] | (s2_eq_b[2] & (s2_lt_b[1] | (s2_eq_b[1] & s2_lt_b[0])))));
		wire s2_a_lt_b     = (s2_a[31] && !s2_b[31]) || (!s2_a[31] && !s2_b[31] && s2_mag_lt) || (s2_a[31] && s2_b[31] && !s2_mag_lt && !s2_mag_eq);
		wire s2_b_lt_a     = (s2_b[31] && !s2_a[31]) || (!s2_b[31] && !s2_a[31] && !s2_mag_lt && !s2_mag_eq) || (s2_b[31] && s2_a[31] && s2_mag_lt);
		wire s2_cmp_both_n = s2_a_nan && s2_b_nan;
		wire s2_fc_eq      = ((s2_a[31] == s2_b[31]) && s2_mag_eq) || (s2_a_exp0 && s2_b_exp0);
		wire s2_fc_lt      = !s2_fc_eq && s2_a_lt_b;

		/* Stage 2 FMA alignment shift controls */
		function [7:0] f_st_msk8;
			input [2:0] k3;
			begin
				case (k3)
				3'd0: f_st_msk8 = 8'hFF;
				3'd1: f_st_msk8 = 8'h7F;
				3'd2: f_st_msk8 = 8'h3F;
				3'd3: f_st_msk8 = 8'h1F;
				3'd4: f_st_msk8 = 8'h0F;
				3'd5: f_st_msk8 = 8'h07;
				3'd6: f_st_msk8 = 8'h03;
				default: f_st_msk8 = 8'h01;
				endcase
			end
		endfunction
		wire [7:0] s2_st_msk8_w = f_st_msk8(s2_fma_kp2[2:0]);
		wire signed [11:0] s2_fma_ks = s2_fma_k;
		wire s2_fma_kbig_w   = (s2_fma_ks > 12'sd49);
		wire s2_fma_kright_w = (s2_fma_ks > -12'sd26);
		wire s2_fma_zc       = s2_noc || s2_fz_exp0;
		wire s2_kbig_act_w   = !s2_fma_zc && s2_fma_kbig_w;
		wire s2_def_en_sh    = !s2_fma_zc && (s2_fma_kp2[11:6] == {6{s2_fma_kp2[11]}});
		wire [3:0] s2_def_kh_v = s2_fma_kp2[6:3];
		wire [9:0] s2_kp2_hi_oh_w = s2_def_en_sh ? {
			(s2_def_kh_v == 4'b0110), (s2_def_kh_v == 4'b0101), (s2_def_kh_v == 4'b0100), (s2_def_kh_v == 4'b0011),
			(s2_def_kh_v == 4'b0010), (s2_def_kh_v == 4'b0001), (s2_def_kh_v == 4'b0000),
			(s2_def_kh_v == 4'b1111), (s2_def_kh_v == 4'b1110), (s2_def_kh_v == 4'b1101)
		} : 10'd0;
		wire [23:0] s2_fma_mc_w = {1'b1, s2_fma_c[22:0]};
		wire        s2_fl_ov_w     = s2_fl_ov_nan || s2_fl_ov_pass || s2_fl_ov_zero || !s2_nz;
		wire [31:0] s2_fl_ov_val_w = s2_fl_ov_nan ? 32'h7FC00000 : s2_fl_ov_pass ? s2_xf : {s2_s_val, 31'd0};

		/* --- Stage 3: Rounding, FMA alignment & non-mul mux (Register 3) --- */
		reg [4:0]  s3_op;
		reg [2:0]  s3_rm;
		reg        s3_sat, s3_is_i2f, s3_fract_fma;
		reg        s3_s;
		reg [7:0]  s3_e;
		reg [31:0] s3_w;
		reg        s3_fl_ov;
		reg [31:0] s3_fl_ov_val;
		reg [31:0] s3_xf, s3_bf;
		reg [30:0] s3_a_lo;
		reg        s3_b_sgn, s3_a_nan, s3_b_nan;
		reg        s3_a_lt_b, s3_b_lt_a, s3_cmp_un, s3_cmp_both_n, s3_fc_eq, s3_fc_lt;
		reg        s3_is_flt;

		/* Precomputed FMA operands latched into Stage 3 */
		reg [31:0] s3_fx, s3_fy, s3_fz;
		reg [2:0]  s3_rr;
		reg        s3_noc;
		reg [31:0] s3_fma_c;
		reg [11:0] s3_fma_ab;
		reg [9:0]  s3_kp2_hi_oh;
		reg [2:0]  s3_kp2_lo;
		reg [7:0]  s3_st_msk8;
		reg        s3_kp2_sgn;
		reg        s3_zc, s3_kbig_act, s3_kright;
		reg        s3_fma_spec_nan, s3_fma_spec_inf_ab, s3_fma_spec_inf_c;
		reg        s3_fma_spec_hit, s3_fma_sp, s3_fma_sc;
		reg [23:0] s3_fma_mc;

		always @(posedge clk) begin
			if (en) begin
				s3_op              <= s2_op;
				s3_rm              <= s2_rm;
				s3_sat             <= s2_sat;
				s3_is_i2f          <= s2_is_i2f;
				s3_fract_fma       <= s2_fract_fma;
				s3_s               <= s2_s_val;
				s3_e               <= s2_e;
				s3_w               <= s2_w;
				s3_fl_ov           <= s2_fl_ov_w;
				s3_fl_ov_val       <= s2_fl_ov_val_w;
				s3_xf              <= s2_xf;
				s3_bf              <= s2_bf;
				s3_a_lo            <= s2_a[30:0];
				s3_b_sgn           <= s2_b[31];
				s3_a_nan           <= s2_a_nan;
				s3_b_nan           <= s2_b_nan;
				s3_a_lt_b          <= s2_a_lt_b;
				s3_b_lt_a          <= s2_b_lt_a;
				s3_cmp_un          <= s2_cmp_un;
				s3_cmp_both_n      <= s2_cmp_both_n;
				s3_fc_eq           <= s2_fc_eq;
				s3_fc_lt           <= s2_fc_lt;
				s3_fx              <= s2_fx;
				s3_fy              <= s2_fy;
				s3_fz              <= s2_fz;
				s3_rr              <= s2_rr;
				s3_noc             <= s2_noc;
				s3_fma_c           <= s2_fma_c;
				s3_fma_ab          <= s2_fma_ab;
				s3_kp2_hi_oh       <= s2_kp2_hi_oh_w;
				s3_kp2_lo          <= s2_fma_kp2[2:0];
				s3_st_msk8         <= s2_st_msk8_w;
				s3_kp2_sgn         <= s2_fma_kp2[11];
				s3_zc              <= s2_fma_zc;
				s3_kbig_act        <= s2_kbig_act_w;
				s3_kright          <= s2_fma_kright_w;
				s3_fma_spec_nan    <= s2_fma_spec_nan_w;
				s3_fma_spec_inf_ab <= s2_fma_spec_inf_ab_w;
				s3_fma_spec_inf_c  <= s2_fma_spec_inf_c_w;
				s3_fma_spec_hit    <= s2_fma_spec_hit_w;
				s3_fma_sp          <= s2_fma_sp_w;
				s3_fma_sc          <= s2_fma_sc_w;
				s3_fma_mc          <= s2_fma_mc_w;
				s3_is_flt          <= !((s2_op == OP_FCVTWS) || (s2_op == OP_FCVTWUS) ||
				                        (s2_op == OP_FEQ)    || (s2_op == OP_FLT)     ||
				                        (s2_op == OP_FLE)    || (s2_op == OP_FNE)     ||
				                        (s2_op == OP_MUL)    || (s2_op == OP_MULH)    ||
				                        (s2_op == OP_MULHSU) || (s2_op == OP_MULHU));
			end
		end

		/* Stage 3: Rounding for i2f / fround / fract using CARRY8 am_add */
		wire s3_g  = s3_w[7];
		wire s3_st = |s3_w[6:0];
		reg  s3_up;
		always @(*) begin
			case (s3_is_i2f ? s3_rm : 3'd0)
			3'd1, 3'd5, 3'd6: s3_up = 1'b0;
			3'd2: s3_up = s3_s && (s3_g || s3_st);
			3'd3: s3_up = !s3_s && (s3_g || s3_st);
			3'd4: s3_up = s3_g;
			default: s3_up = s3_g && (s3_st || s3_w[8]);
			endcase
		end
		wire [30:0] s3_em_inc;
		wire        carry_unused3_mr;
		am_add #(.W(31)) u_s3_em_inc (
			.a({s3_e, s3_w[30:8]}),
			.b(31'd0),
			.ci(s3_up),
			.s(s3_em_inc),
			.co(carry_unused3_mr)
		);
		wire        s3_bit0_odd = ((s3_rm == 3'd5 || s3_rm == 3'd6) && s3_is_i2f && (s3_g || s3_st));
		wire [31:0] s3_rnd      = {s3_s, s3_em_inc[30:1], s3_em_inc[0] | s3_bit0_odd};
		wire [31:0] s3_i2f_res  = s3_fl_ov ? s3_fl_ov_val : s3_rnd;

		wire s3_sel_i2f_w = (s3_op == OP_FCVTSW) || (s3_op == OP_FCVTSWU) ||
		                    (s3_op == OP_FROUND) || ((s3_op == OP_FRACT) && !s3_fract_fma);
		wire s3_sel_f2i_w = (s3_op == OP_FCVTWS) || (s3_op == OP_FCVTWUS);
		wire s3_sel_mlo_w = (s3_op == OP_MUL);
		wire s3_sel_mhi_w = (s3_op == OP_MULH) || (s3_op == OP_MULHSU) || (s3_op == OP_MULHU);
		wire s3_fma_w     = (s3_op <= OP_FNMADD) || ((s3_op == OP_FRACT) && s3_fract_fma);
		wire s3_mm_pick_b = s3_a_nan || (!s3_b_nan && ((s3_op == OP_FMAX) ? s3_a_lt_b : s3_b_lt_a));
		wire [31:0] s3_fminmax_w = s3_cmp_both_n ? 32'h7FC00000 : (s3_mm_pick_b ? s3_bf : s3_xf);
		wire s3_cmp_bit_w =
			((s3_op == OP_FEQ) && !s3_cmp_un && s3_fc_eq) ||
			((s3_op == OP_FLT) && !s3_cmp_un && s3_fc_lt) ||
			((s3_op == OP_FLE) && !s3_cmp_un && (s3_fc_lt || s3_fc_eq)) ||
			((s3_op == OP_FNE) && (s3_cmp_un || !s3_fc_eq));
		wire [31:0] s3_misc =
			(s3_op == OP_FSGNJ) ? {s3_b_sgn, s3_a_lo} :
			(s3_op == OP_FMIN || s3_op == OP_FMAX) ? s3_fminmax_w :
			{32{s3_cmp_bit_w}};
		wire [31:0] s3_nonmul = s3_sel_i2f_w ? s3_i2f_res : s3_sel_f2i_w ? s3_ri : s3_misc;

		/* --- Stage 3: FMA Alignment Precomputation for LAT >= 6 --- */
		wire [31:0] fma3_c   = s3_fma_c;
		wire        fma3_sp  = s3_fma_sp;
		wire        fma3_sc  = s3_fma_sc;
		wire        fma3_rdn = (s3_rr == 3'd2 || s3_rr == 3'd6);
		wire [23:0] fma3_mc  = s3_fma_mc;

		wire [30:0] fma3_pre;
		am_shift #(.W(31), .SW(3), .DIR(2)) u_fma3_pre (
			.a({7'd0, fma3_mc}),
			.amt(s3_kp2_lo),
			.left(1'b1),
			.arith(1'b0),
			.y(fma3_pre)
		);

		wire [7:0] st_msk8 = s3_st_msk8;
		wire mc_b0 = |fma3_mc[7:0];
		wire mc_b1 = |fma3_mc[15:8];
		wire m_lo8 = |(fma3_mc[7:0]   & st_msk8);
		wire m_md8 = |(fma3_mc[15:8]  & st_msk8);
		wire m_hi8 = |(fma3_mc[23:16] & st_msk8);
		wire fma3_cst =
			(s3_kp2_hi_oh[0] & (mc_b0 | mc_b1 | m_hi8)) |
			(s3_kp2_hi_oh[1] & (mc_b0 | m_md8)) |
			(s3_kp2_hi_oh[2] & m_lo8);

		wire [76:0] fma3_cs       = f_fma3_cs_oh(s3_kp2_hi_oh, fma3_pre);
		wire [76:0] fma3_kbig_val = {2'b00, fma3_mc, 51'd0};
		wire        fma3_cw0_base = fma3_cs[0] | (s3_kp2_sgn & (fma3_cst | !s3_kright));
		wire [76:0] fma3_cw       = s3_kbig_act ? fma3_kbig_val : {fma3_cs[76:1], !s3_zc && fma3_cw0_base};
		wire        fma3_same     = s3_zc || (s3_fma_sp == s3_fma_sc);

		/* Exponent base: ab - 175 normally, or c_exp - 74 when kbig_act */
		wire [11:0] fma3_exp_base;
		wire        fma3_exp_bo_unused;
		am_sub #(.W(12)) u_fma3_exp_base (
			.a(s3_kbig_act ? {4'd0, fma3_c[30:23]} : s3_fma_ab),
			.b(s3_kbig_act ? 12'd74 : 12'd175),
			.bi(1'b0),
			.d(fma3_exp_base),
			.bo(fma3_exp_bo_unused)
		);

		wire        fma3_spec_hit = s3_fma_spec_hit;
		wire [31:0] fma3_zero_res = s3_noc ? {fma3_sp, 31'd0} : {fma3_rdn ? (fma3_sp | fma3_sc) : (fma3_sp & fma3_sc), 31'd0};
		wire [31:0] fma3_nz_res   = !s3_zc ? fma3_c : fma3_zero_res;
		wire [31:0] fma3_spec_res =
			s3_fma_spec_nan    ? 32'h7FC00000 :
			s3_fma_spec_inf_ab ? {fma3_sp, 8'hFF, 23'd0} :
			s3_fma_spec_inf_c  ? fma3_c :
			                     fma3_nz_res;

		/* --- Stage 4: Multiplier Output arrives in sync with Register 4 --- */
		reg [2:0]  s4_rr;
		reg        s4_sat, s4_fma, s4_is_flt;
		reg        s4_sel_mlo, s4_sel_mhi;
		reg [31:0] s4_fx, s4_fy, s4_fz;
		reg        s4_noc;
		reg [31:0] s4_nonmul;

		/* FMA alignment registers for LAT >= 6 */
		reg [76:0] s4_cw;
		reg [11:0] s4_exp_base;
		reg        s4_same, s4_sp, s4_sc, s4_rdn, s4_pw_clr;
		reg        s4_spec_hit;
		reg [31:0] s4_spec_res;

		always @(posedge clk) begin
			if (en) begin
				s4_sat      <= s3_sat;
				s4_sel_mlo  <= s3_sel_mlo_w;
				s4_sel_mhi  <= s3_sel_mhi_w;
				s4_fma      <= s3_fma_w;
				s4_fx       <= s3_fx;
				s4_fy       <= s3_fy;
				s4_fz       <= s3_fz;
				s4_rr       <= s3_rr;
				s4_noc      <= s3_noc;
				s4_nonmul   <= s3_nonmul;
				s4_is_flt   <= s3_is_flt;
				s4_cw       <= fma3_cw;
				s4_exp_base <= fma3_exp_base;
				s4_same     <= fma3_same;
				s4_sp       <= fma3_sp;
				s4_sc       <= fma3_sc;
				s4_rdn      <= fma3_rdn;
				s4_pw_clr   <= s3_kbig_act;
				s4_spec_hit <= fma3_spec_hit;
				s4_spec_res <= fma3_spec_res;
			end
		end

		/* Legacy FMA instance for LAT < 6 */
		wire [31:0] fma_r;
		if (LAT < 6) begin : g_legacy_fma
			am_fp_fma_p #(.LAT(LAT >= 5 ? 1 : 0)) u_fma4 (
				.clk(clk),
				.rst_n(rst_n),
				.en(en),
				.a0(s4_fx),
				.b0(s4_fy),
				.c0(s4_fz),
				.rm(s4_rr),
				.noc(s4_noc),
				.p(pr_s4[47:0]),
				.r(fma_r)
			);
		end else begin : g_no_legacy_fma
			assign fma_r = 32'd0;
		end

		/* Stage 4: Split 50b parallel add/sub + shared 27b upper carry/borrow */
		wire [49:0] s4_pw_lo     = {s4_pw_clr ? 48'd0 : pr_s4[47:0], 1'b0, s4_pw_clr};
		wire [49:0] s4_cw_sub_lo = s4_cw[49:0] ^ {50{!s4_same}};
		wire [49:0] s4_sum_p_c_lo, s4_sum_c_p_lo;
		wire [76:50] s4_sum_hi;
		wire s4_co_50, s4_bo_50, carry_unused_hi;

		am_add #(.W(50)) u_fma_p_c_lo (
			.a(s4_pw_lo), .b(s4_cw_sub_lo), .ci(!s4_same), .s(s4_sum_p_c_lo),
			.co(s4_co_50)
		);
		am_sub #(.W(50)) u_fma_c_p_lo (
			.a(s4_cw[49:0]), .b(s4_pw_lo), .bi(1'b0), .d(s4_sum_c_p_lo),
			.bo(s4_bo_50)
		);
		am_add #(.W(27)) u_fma_hi (
			.a(s4_cw[76:50]), .b({27{!s4_same}}), .ci(s4_same ? s4_co_50 : !s4_bo_50), .s(s4_sum_hi),
			.co(carry_unused_hi)
		);

		wire        s4_cw_hi_nz = |s4_cw[76:50];
		wire        s4_pick_p_c = s4_same || (!s4_cw_hi_nz && s4_co_50);
		wire [76:0] s4_sum = {
			(s4_same || s4_cw_hi_nz) ? s4_sum_hi : 27'd0,
			s4_pick_p_c ? s4_sum_p_c_lo : s4_sum_c_p_lo
		};
		wire        s4_sr = s4_pick_p_c ? s4_sp : s4_sc;
		wire [31:0] s4_other = s4_sel_mlo ? pr_s4[31:0] : s4_sel_mhi ? pr_s4[63:32] : s4_nonmul;

		/* --- Stage 5: Pipeline match & LOD/Norm for LAT >= 6 --- */
		reg [31:0] s5_rs_other;
		reg        s5_fma, s5_flt;
		reg        s5_sat;
		reg [76:0] s5_sum;
		reg        s5_sr;
		reg [11:0] s5_exp_base;
		reg [2:0]  s5_rm;
		reg        s5_rdn;
		reg        s5_spec_hit;
		reg [31:0] s5_spec_res;

		always @(posedge clk) begin
			if (en) begin
				s5_rs_other <= s4_other;
				s5_fma      <= s4_fma;
				s5_sat      <= s4_sat;
				s5_flt      <= s4_is_flt;
				s5_sum      <= s4_sum;
				s5_sr       <= s4_sr;
				s5_exp_base <= s4_exp_base;
				s5_rm       <= s4_rr;
				s5_rdn      <= s4_rdn;
				s5_spec_hit <= s4_spec_hit;
				s5_spec_res <= s4_spec_res;
			end
		end

		/* Stage 5: Single 77-bit LOD (am_msb) driving nibble shift, exponent, and sticky */
		wire [6:0] s5_msb;
		wire       s5_sum_nz;
		am_msb #(.W(77), .SW(7)) u_s5_msb (
			.a(s5_sum),
			.n(s5_msb),
			.nz(s5_sum_nz)
		);

		wire        s5_blk_nz4    = |s5_sum[76:64];
		wire [3:0]  s5_blk_nz_lo  = {|s5_sum[63:48], |s5_sum[47:32], |s5_sum[31:16], |s5_sum[15:0]};
		wire        s5_blk_hi_sel = s5_blk_nz4 | s5_blk_nz_lo[3];

		wire [39:0] s5_win_hi  = s5_blk_nz4 ? {3'b000, s5_sum[76:40]} : s5_sum[63:24];
		wire [39:0] s5_win_lo  = s5_blk_nz_lo[2] ? s5_sum[47:8] :
		                         s5_blk_nz_lo[1] ? {s5_sum[31:0], 8'd0} : {s5_sum[15:0], 24'd0};
		wire [39:0] s5_win_blk = s5_blk_hi_sel ? s5_win_hi : s5_win_lo;
		wire [27:0] s5_win_med =
			(s5_msb[3:2] == 2'd3) ? s5_win_blk[39:12] :
			(s5_msb[3:2] == 2'd2) ? s5_win_blk[35:8]  :
			(s5_msb[3:2] == 2'd1) ? s5_win_blk[31:4]  :
			                        s5_win_blk[27:0];

		wire [11:0] s5_er;
		wire [1:0]  fma_carry_unused5;
		am_add #(.W(12)) u_s5_er (
			.a(s5_exp_base),
			.b({5'd0, s5_msb}),
			.ci(1'b0),
			.s(s5_er),
			.co(fma_carry_unused5[0])
		);

		/* Prefix-OR sticky computation over 4x 16-bit blocks; fine 4:1 in Stage 6 */
		wire [15:0] st_pfx [0:3];
		genvar gb5;
		for (gb5 = 0; gb5 < 4; gb5 = gb5 + 1) begin : g_st_pfx5
			wire [15:0] sin = s5_sum[gb5*16 +: 16];
			wire [15:0] sp1 = sin | {sin[14:0], 1'b0};
			wire [15:0] sp2 = sp1 | {sp1[13:0], 2'd0};
			wire [15:0] sp3 = sp2 | {sp2[11:0], 4'd0};
			assign st_pfx[gb5] = sp3 | {sp3[7:0], 8'd0};
		end
		wire [15:0] st_vec1 = {st_pfx[0][6:0], 9'd0};
		wire [15:0] st_vec2 = {{7{s5_blk_nz_lo[0]}} | st_pfx[1][6:0], st_pfx[0][15:7]};
		wire [15:0] st_vec3 = {{7{|s5_blk_nz_lo[1:0]}} | st_pfx[2][6:0], {9{s5_blk_nz_lo[0]}} | st_pfx[1][15:7]};
		wire [15:0] st_vec4 = {3'd0, {4{s5_blk_nz_lo[2]}} | st_pfx[3][3:0], st_pfx[2][15:7]} | {16{|s5_blk_nz_lo[1:0]}};
		wire [15:0] st_vec_hi  = s5_blk_nz4 ? st_vec4 : st_vec3;
		wire [15:0] st_vec_lo  = s5_blk_nz_lo[2] ? st_vec2 : (s5_blk_nz_lo[1] ? st_vec1 : 16'd0);
		wire [15:0] st_vec_blk = s5_blk_hi_sel ? st_vec_hi : st_vec_lo;
		wire [3:0]  s5_st4 =
			(s5_msb[3:2] == 2'd3) ? st_vec_blk[15:12] :
			(s5_msb[3:2] == 2'd2) ? st_vec_blk[11:8]  :
			(s5_msb[3:2] == 2'd1) ? st_vec_blk[7:4]   :
			                        st_vec_blk[3:0];

		/* --- Stage 6: Fine 4:1 shift, exponent flags & Rounding for LAT >= 6 --- */
		reg        s6_byp, s6_sat;
		reg [31:0] s6_bypass_val;
		reg [27:0] s6_win_med;
		reg [1:0]  s6_msb_lo;
		reg [3:0]  s6_st4;
		reg [11:0] s6_er;
		reg        s6_sr, s6_up_need_gst, s6_up_need_g, s6_up_rne, s6_odd, s6_ovf_inf;

		wire        s5_bypass_rnd = !s5_fma || s5_spec_hit || !s5_sum_nz;
		wire [31:0] s5_z_val      = {s5_sat ? 1'b0 : s5_rdn, 31'd0};
		wire [31:0] s5_bypass_raw = !s5_fma ? s5_rs_other : s5_spec_hit ? s5_spec_res : s5_z_val;
		wire [31:0] s5_bypass_val = (s5_sat && s5_flt) ? f_sat(s5_bypass_raw) : s5_bypass_raw;
		wire s5_up_need_gst = (s5_rm == 3'd2 && s5_sr) || (s5_rm == 3'd3 && !s5_sr);
		wire s5_up_need_g   = (s5_rm == 3'd4);
		wire s5_up_rne      = (s5_rm == 3'd0) || (s5_rm == 3'd7);
		wire s5_odd         = (s5_rm == 3'd5 || s5_rm == 3'd6);
		wire s5_ovf_inf     = (s5_rm == 3'd1 || s5_rm == 3'd5 || s5_rm == 3'd6 ||
		                       (s5_rm == 3'd2 && !s5_sr) || (s5_rm == 3'd3 && s5_sr));

		always @(posedge clk) begin
			if (en) begin
				s6_byp         <= s5_bypass_rnd;
				s6_bypass_val  <= s5_bypass_val;
				s6_sat         <= s5_sat;
				s6_win_med     <= s5_win_med;
				s6_msb_lo      <= s5_msb[1:0];
				s6_st4         <= s5_st4;
				s6_er          <= s5_er;
				s6_sr          <= s5_sr;
				s6_up_need_gst <= s5_up_need_gst;
				s6_up_need_g   <= s5_up_need_g;
				s6_up_rne      <= s5_up_rne;
				s6_odd         <= s5_odd;
				s6_ovf_inf     <= s5_ovf_inf;
			end
		end

		/* Stage 6 fine shift + parallel exponent flags + non-speculative rounding */
		wire [24:0] s6_win_top =
			(s6_msb_lo == 2'd3) ? s6_win_med[27:3] :
			(s6_msb_lo == 2'd2) ? s6_win_med[26:2] :
			(s6_msb_lo == 2'd1) ? s6_win_med[25:1] :
			                      s6_win_med[24:0];
		wire [23:0] s6_m  = s6_win_top[24:1];
		wire        s6_g  = s6_win_top[0];
		wire        s6_st = s6_st4[s6_msb_lo];

		wire [7:0]  s6_er_p1;
		am_add #(.W(8)) u_s6_er_p1 (.a(s6_er[7:0]), .b(8'd1), .ci(1'b0), .s(s6_er_p1), .co(fma_carry_unused5[1]));
		wire s6_ge1_0 = !s6_er[11] && (|s6_er[10:7] || (&s6_er[6:0]));
		wire s6_ge1_1 = !s6_er[11] && (|s6_er[10:7] || (&s6_er[6:1]));
		wire s6_ovf_0 = !s6_er[11] && (|s6_er[10:8] || (&s6_er[7:0]));
		wire s6_ovf_1 = !s6_er[11] && (|s6_er[10:8] || (&s6_er[7:1]));
		wire s6_udf_0 =  s6_er[11] || (s6_er[10:0] == 11'd0);
		wire s6_udf_1 =  s6_er[11];
		wire s6_os_c0 = s6_sat && !s6_sr && s6_ge1_0;
		wire s6_os_c1 = s6_sat && !s6_sr && s6_ge1_1;
		wire s6_on_c0 = !s6_sat && s6_ovf_0;
		wire s6_on_c1 = !s6_sat && s6_ovf_1;
		wire s6_za_c0 = (s6_sat && s6_sr) || s6_udf_0;
		wire s6_za_c1 = (s6_sat && s6_sr) || s6_udf_1;

		wire [24:0] s6_m_p1;
		wire        s6_inc_co_unused;
		am_add #(.W(25)) u_s6_inc (.a({1'b0, s6_m}), .b(25'd1), .ci(1'b0), .s(s6_m_p1), .co(s6_inc_co_unused));
		wire s6_m_all1 = s6_m_p1[24];

		wire s6_up     = (s6_up_need_gst & (s6_g | s6_st)) | (s6_up_need_g & s6_g) | (s6_up_rne & s6_g & (s6_st | s6_m[0]));
		wire s6_mc     = s6_m_all1 & s6_up;
		wire s6_os     = s6_mc ? s6_os_c1 : s6_os_c0;
		wire s6_on     = s6_mc ? s6_on_c1 : s6_on_c0;
		wire s6_za     = s6_mc ? s6_za_c1 : s6_za_c0;
		wire [7:0] s6_er_fin = s6_mc ? s6_er_p1 : s6_er[7:0];
		wire [23:0] s6_mr = {
			s6_up ? s6_m_p1[23:1] : s6_m[23:1],
			s6_mc ? 1'b0 : s6_odd ? (s6_m[0] | s6_g | s6_st) : (s6_up ? s6_m_p1[0] : s6_m[0])
		};
		wire [31:0] s6_fma_res =
			s6_on ? {s6_sr, s6_ovf_inf ? 31'h7F7FFFFF : 31'h7F800000} :
			s6_os ? 32'h3F800000 :
			s6_za ? {(s6_sat ? 1'b0 : s6_sr), 31'd0} :
			{(s6_sat ? 1'b0 : s6_sr), s6_er_fin, s6_mr[22:0]};
		reg        s7_byp, s7_sat, s7_sr, s7_odd, s7_ovf_inf;
		reg        s7_g, s7_st, s7_m_all1, s7_up;
		reg        s7_os_c0, s7_os_c1, s7_on_c0, s7_on_c1, s7_za_c0, s7_za_c1;
		reg [31:0] s7_bypass_val;
		reg [23:0] s7_m, s7_m_p1;
		reg [7:0]  s7_er, s7_er_p1;

		always @(posedge clk) begin
			if (en) begin
				s7_byp        <= s6_byp;
				s7_bypass_val <= s6_bypass_val;
				s7_sat        <= s6_sat;
				s7_sr         <= s6_sr;
				s7_odd        <= s6_odd;
				s7_ovf_inf    <= s6_ovf_inf;
				s7_m          <= s6_m;
				s7_g          <= s6_g;
				s7_st         <= s6_st;
				s7_m_p1       <= s6_m_p1[23:0];
				s7_m_all1     <= s6_m_all1;
				s7_er         <= s6_er[7:0];
				s7_er_p1      <= s6_er_p1;
				s7_os_c0      <= s6_os_c0;
				s7_os_c1      <= s6_os_c1;
				s7_on_c0      <= s6_on_c0;
				s7_on_c1      <= s6_on_c1;
				s7_za_c0      <= s6_za_c0;
				s7_za_c1      <= s6_za_c1;
				s7_up         <= s6_up;
			end
		end

		wire s7_mc = s7_m_all1 & s7_up;
		wire s7_os = s7_mc ? s7_os_c1 : s7_os_c0;
		wire s7_on = s7_mc ? s7_on_c1 : s7_on_c0;
		wire s7_za = s7_mc ? s7_za_c1 : s7_za_c0;
		wire [7:0] s7_er_fin = s7_mc ? s7_er_p1 : s7_er;
		wire [23:0] s7_mr = {
			s7_up ? s7_m_p1[23:1] : s7_m[23:1],
			s7_mc ? 1'b0 : s7_odd ? (s7_m[0] | s7_g | s7_st) : (s7_up ? s7_m_p1[0] : s7_m[0])
		};
		wire [31:0] s7_fma_res =
			s7_on ? {s7_sr, s7_ovf_inf ? 31'h7F7FFFFF : 31'h7F800000} :
			s7_os ? 32'h3F800000 :
			s7_za ? {(s7_sat ? 1'b0 : s7_sr), 31'd0} :
			{(s7_sat ? 1'b0 : s7_sr), s7_er_fin, s7_mr[22:0]};
		wire [31:0] s7_res_w = s7_byp ? s7_bypass_val : s7_fma_res;

		wire [31:0] cur_rs = (LAT >= 7) ? s7_res_w :
		                     (LAT >= 6) ? (s6_byp ? s6_bypass_val : s6_fma_res) :
		                     (LAT >= 5) ? (s5_fma ? fma_r : s5_rs_other) :
		                     s4_fma ? fma_r : s4_other;
		wire        cur_sat = (LAT >= 5) ? s5_sat : s4_sat;
		wire        cur_flt = (LAT >= 5) ? s5_flt : s4_is_flt;

		assign res = (LAT >= 6) ? cur_rs : ((cur_sat && cur_flt) ? f_sat(cur_rs) : cur_rs);
		wire unused_c4 = &{1'b0, carry_unused0_rsh, carry_unused1_rint, carry_unused1_neg, carry_unused2_e,
			s1_fma_carry_unused, s2_fma_sub_carry_unused, carry_unused3_mr, fma3_exp_bo_unused,
			carry_unused_hi, fma_carry_unused5, s3_w[31], pr_s4[65:64], s6_inc_co_unused, s6_mr[23], s7_mr[23], s6_m_p1[24],
			s4_fx, s4_fy, s4_fz, s4_noc};
	end
	endgenerate

endmodule

`default_nettype wire
