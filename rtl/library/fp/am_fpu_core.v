/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fpu_core: unified single-lane floating-point / integer FPU core.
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
 * See spec/library/fp/am_fpu_core.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fpu_core #(
	parameter LAT = 0	/* latency: 0 = combinational, 4 = 4-stage pipelined */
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

	/* Pre-encode signed 12-bit s5_msb threshold into {always1, always0, hi_mask[4:0], eq_blk[4:0], mask16[15:0]} */
	function [27:0] f_enc_thr;
		input [11:0] thr;
		reg        always1, always0;
		reg [2:0]  blk;
		reg [4:0]  hi_mask, eq_blk;
		reg [15:0] mask16;
		begin
			always1 = thr[11] || (thr == 12'd0);
			always0 = !thr[11] && (thr > 12'd76);
			blk     = thr[6:4];
			case (blk)
			3'd0: {hi_mask, eq_blk} = {5'b11110, 5'b00001};
			3'd1: {hi_mask, eq_blk} = {5'b11100, 5'b00010};
			3'd2: {hi_mask, eq_blk} = {5'b11000, 5'b00100};
			3'd3: {hi_mask, eq_blk} = {5'b10000, 5'b01000};
			3'd4: {hi_mask, eq_blk} = {5'b00000, 5'b10000};
			default: {hi_mask, eq_blk} = {5'b00000, 5'b00000};
			endcase
			case (thr[3:0])
			4'd0:  mask16 = 16'hFFFF;
			4'd1:  mask16 = 16'hFFFE;
			4'd2:  mask16 = 16'hFFFC;
			4'd3:  mask16 = 16'hFFF8;
			4'd4:  mask16 = 16'hFFF0;
			4'd5:  mask16 = 16'hFFE0;
			4'd6:  mask16 = 16'hFFC0;
			4'd7:  mask16 = 16'hFF80;
			4'd8:  mask16 = 16'hFF00;
			4'd9:  mask16 = 16'hFE00;
			4'd10: mask16 = 16'hFC00;
			4'd11: mask16 = 16'hF800;
			4'd12: mask16 = 16'hF000;
			4'd13: mask16 = 16'hE000;
			4'd14: mask16 = 16'hC000;
			default: mask16 = 16'h8000;
			endcase
			f_enc_thr = {always1, always0, hi_mask, eq_blk, mask16};
		end
	endfunction

	/* Compare 77-bit s5_sum MSB position directly via pre-decoded 16-bit thermometer mask */
	function f_msb_ge_td;
		input [27:0] td;
		input [4:0]  blk_nz;
		input [79:0] blk_all;
		reg        always1, always0;
		reg [4:0]  hi_mask, eq_blk;
		reg [15:0] mask16;
		reg [4:0]  eq_hit_v;
		reg        any_above, eq_hit;
		begin
			{always1, always0, hi_mask, eq_blk, mask16} = td;
			any_above   = |(blk_nz & hi_mask);
			eq_hit_v[0] = |(blk_all[15:0]  & mask16);
			eq_hit_v[1] = |(blk_all[31:16] & mask16);
			eq_hit_v[2] = |(blk_all[47:32] & mask16);
			eq_hit_v[3] = |(blk_all[63:48] & mask16);
			eq_hit_v[4] = |(blk_all[79:64] & mask16);
			eq_hit      = |(eq_blk & eq_hit_v);
			f_msb_ge_td = always1 | (!always0 & (any_above | eq_hit));
		end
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

	/* Low-fanout sliced [0, 1] saturation (max 7 loads per control slice bit) */
	function [31:0] f_sat_sl;
		input [31:0] x;
		input [4:0]  sat_en;
		reg z_cond, o_cond, zo_cond;
		begin
			z_cond  = ((x[30:23] == 8'hFF) && (x[22:0] != 23'd0)) || x[31];
			o_cond  = x[30] || ((x[29:23] == 7'h7F) && (|x[22:0]));
			zo_cond = x[31] || o_cond;
			f_sat_sl = {
				(sat_en[4] & z_cond) ? 7'd0 : (sat_en[4] & o_cond) ? 7'h1F : x[31:25],
				(sat_en[3] & z_cond) ? 7'd0 : (sat_en[3] & o_cond) ? 7'h60 : x[24:18],
				(sat_en[2] & zo_cond) ? 6'd0 : x[17:12],
				(sat_en[1] & zo_cond) ? 6'd0 : x[11:6],
				(sat_en[0] & zo_cond) ? 6'd0 : x[5:0]
			};
		end
	endfunction

	/* Byte-wise 1-hot FMA C alignment shifter (<= 3 cmos3 after pre-decoded Stage 2 hi_oh) */
	function [76:0] f_fma3_cs_oh;
		input [9:0]  oh0, oh1, oh2, oh3, oh4;
		input [30:0] pre;
		integer bj, bk, pidx;
		reg [9:0] oh_cur;
		reg bval;
		begin
			for (bj = 0; bj < 77; bj = bj + 1) begin
				oh_cur = (bj < 16) ? oh0 : (bj < 32) ? oh1 : (bj < 48) ? oh2 : (bj < 64) ? oh3 : oh4;
				bval = 1'b0;
				for (bk = 0; bk < 10; bk = bk + 1) begin
					pidx = bj + 24 - 8 * bk;
					if (pidx >= 0 && pidx <= 30)
						bval = bval | (oh_cur[bk] & pre[pidx]);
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
		am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(0)) u_mul (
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
		/* Slice mulops control signals so no internal gate exceeds FO=16 */
		wire [1:0]  mo_use_b = {2{(op == OP_FMUL || op == OP_FMADD || op == OP_FMSUB || op == OP_FNMSUB || op == OP_FNMADD)}};
		wire [4:0]  mo_is_fp = {5{(op <= OP_FNMADD || op == OP_FRACT)}};
		wire        mo_a_nz  = (a[30:23] != 8'd0);
		wire        mo_b_nz0 = (b[30:23] != 8'd0);
		wire        mo_b_nz1 = (b[30:23] != 8'd0);
		wire [23:0] mo_sig_a = mo_a_nz ? {1'b1, a[22:0]} : 24'd0;
		wire [23:0] mo_sig_b = {
			mo_use_b[1] ? {mo_b_nz1, (mo_b_nz1 ? b[22:12] : 11'd0)} : 12'h800,
			mo_use_b[0] ? (mo_b_nz0 ? b[11:0] : 12'd0) : 12'd0
		};
		wire        mo_hi_sgn = (op == OP_MUL || op == OP_MULH) && b[31];
		wire        mo_lo_sgn = (op != OP_MULHU) && a[31];
		wire [65:0] mo_s0 = {
			mo_is_fp[4] ? {9'd0, mo_sig_b[23:19]} : {mo_hi_sgn, b[31:19]},
			mo_is_fp[3] ? mo_sig_b[18:5]         : b[18:5],
			mo_is_fp[2] ? {mo_sig_b[4:0], 9'd0}  : {b[4:0], mo_lo_sgn, a[31:24]},
			mo_is_fp[1] ? mo_sig_a[23:12]        : a[23:12],
			mo_is_fp[0] ? mo_sig_a[11:0]         : a[11:0]
		};

		reg [31:0] s1_a, s1_b, s1_c;
		(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] s1_a_rint, s1_a_cmp, s1_a_cmp_xf, s1_a_cmp_off, s1_a_cmp_off2, s1_a_cmp_off3, s1_a_cmp_off4, s1_a_cmp_off5, s1_a_neg, s1_a_i2f, s1_b_cmp;
`ifdef SYNTH_KINTEX_ULTRASCALE
		(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] s1_a_rint_st;
		(* keep = "true", equivalent_register_removal = "no" *) reg [6:0]  s1_rint_hi_oh_a, s1_rint_hi_oh_b;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s1_rint_e_ge150, s1_rint_e_lt126, s1_rint_e_hi011, s1_rint_e_hi100;
`endif
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s1_op, s1_op_b, s1_op_d, s1_op_neg, s1_a_i2f_sgn;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s1_op_neg_s, s1_op_negu;
		(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]  s1_rm;
		(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]  s1_rint_rm;
		reg        s1_sat;
		(* keep = "true" *) reg [65:0] s1_mo;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s1_a         <= 32'd0;
				s1_a_rint    <= 32'd0;
`ifdef SYNTH_KINTEX_ULTRASCALE
				s1_a_rint_st <= 32'd0;
				s1_rint_hi_oh_a <= 7'd0;
				s1_rint_hi_oh_b <= 7'd0;
				s1_rint_e_ge150 <= 1'b0;
				s1_rint_e_lt126 <= 1'b0;
				s1_rint_e_hi011 <= 1'b0;
				s1_rint_e_hi100 <= 1'b0;
`endif
				s1_a_cmp     <= 32'd0;
				s1_a_cmp_xf   <= 32'd0;
				s1_a_cmp_off  <= 32'd0;
				s1_a_cmp_off2 <= 32'd0;
				s1_a_cmp_off3 <= 32'd0;
				s1_a_cmp_off4 <= 32'd0;
				s1_a_cmp_off5 <= 32'd0;
				s1_a_neg      <= 32'd0;
				s1_a_i2f      <= 32'd0;
				s1_a_i2f_sgn  <= 5'd0;
				s1_b          <= 32'd0;
				s1_b_cmp      <= 32'd0;
				s1_c          <= 32'd0;
				s1_op         <= 5'd0;
				s1_op_b       <= 5'd0;
				s1_op_d       <= 5'd0;
				s1_op_neg    <= 5'd0;
				s1_op_neg_s  <= 1'b0;
				s1_op_negu   <= 1'b0;
				s1_rm        <= 3'd0;
				s1_rint_rm   <= 3'd0;
				s1_sat       <= 1'b0;
				s1_mo        <= 66'd0;
			end else if (en) begin
				s1_a         <= a;
				s1_a_rint    <= a;
`ifdef SYNTH_KINTEX_ULTRASCALE
				s1_a_rint_st <= a;
				s1_rint_hi_oh_a <= {
					(a[30:25] == 6'd31), (a[30:25] == 6'd32), (a[30:25] == 6'd33),
					(a[30:25] == 6'd34), (a[30:25] == 6'd35), (a[30:25] == 6'd36), (a[30:25] == 6'd37)
				};
				s1_rint_hi_oh_b <= {
					(a[30:25] == 6'd31), (a[30:25] == 6'd32), (a[30:25] == 6'd33),
					(a[30:25] == 6'd34), (a[30:25] == 6'd35), (a[30:25] == 6'd36), (a[30:25] == 6'd37)
				};
				s1_rint_e_ge150 <= a[30] && (|a[29:28] || (a[27] && (a[26] || (a[25] && a[24]))));
				s1_rint_e_lt126 <= !a[30] && !(&a[29:24]);
				s1_rint_e_hi011 <= (a[30:28] == 3'b011) && (&a[27:24]);
				s1_rint_e_hi100 <= (a[30:28] == 3'b100);
`endif
				s1_a_cmp     <= a;
				s1_a_cmp_xf   <= a;
				s1_a_cmp_off  <= a;
				s1_a_cmp_off2 <= a;
				s1_a_cmp_off3 <= a;
				s1_a_cmp_off4 <= a;
				s1_a_cmp_off5 <= a;
				s1_a_neg      <= a;
				s1_a_i2f      <= a;
				s1_a_i2f_sgn  <= {5{a[31]}};
				s1_b          <= b;
				s1_b_cmp      <= b;
				s1_c          <= c;
				s1_op         <= op;
				s1_op_b       <= op;
				s1_op_d       <= op;
				s1_op_neg    <= {5{(op == OP_FCVTSW)}};
				s1_op_neg_s  <= (op == OP_FCVTSW);
				s1_op_negu   <= (op == OP_FCVTSWU);
				s1_rm        <= rm;
				s1_rint_rm   <= (op == OP_FRACT) ? 3'd2 : rm;
				s1_sat       <= sat;
				s1_mo        <= mo_s0;
			end
		end

`ifdef SYNTH_ASIC
		/* 33x33 multiplier with LAT=3 (CSA split across Stage 1/2 + CPA Stage 3, 3 edges total) */
		wire [65:0] pr_mul;
		am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(3)) u_mul4 (
			.clk(clk),
			.en(en),
			.a(s1_mo[32:0]),
			.b(s1_mo[65:33]),
			.p(pr_mul)
		);
		wire [65:0] pr_s4 = pr_mul;
`else
		/* 33x33 multiplier with LAT=2: 2 internal DSP48E1 pipeline registers */
		wire [65:0] pr_mul;
		am_mul #(.AW(33), .BW(33), .SIGNED(1), .LAT(2)) u_mul4 (
			.clk(clk),
			.en(en),
			.a(s1_mo[32:0]),
			.b(s1_mo[65:33]),
			.p(pr_mul)
		);

		/* Multiplier pipeline register (Stage 4) */
		reg [65:0] pr_s4;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				pr_s4 <= 66'd0;
			else if (en)
				pr_s4 <= pr_mul;
		end
`endif

		/* Early rounding & negation in Stage 1 -> latched into Stage 2 */
		wire [31:0] s1_xf = f_flush(s1_a_cmp_xf);
		wire [24:0] s1_n;
`ifdef SYNTH_KINTEX_ULTRASCALE
		wire        s1r_enz    = (s1_a_rint[30:23] != 8'd0);
		wire        s1r_xs     = s1r_enz && s1_a_rint[31];
		wire [23:0] s1r_m      = {s1r_enz, s1_a_rint[22:0]};
		wire [23:0] s1r_m_st   = {1'b1, s1_a_rint_st[22:0]};
		wire [22:0] s1r_st_bits;
		genvar g_rku;
		for (g_rku = 0; g_rku <= 20; g_rku = g_rku + 1) begin : g_s1r_st
			localparam [4:0] MAX_E5 = 20 - g_rku;
			assign s1r_st_bits[g_rku] = s1r_m_st[g_rku] && (s1_rint_e_hi011 || (s1_rint_e_hi100 && (s1_a_rint_st[27:23] <= MAX_E5)));
		end
		assign s1r_st_bits[21] = s1r_m_st[21] && s1_rint_e_hi011;
		assign s1r_st_bits[22] = s1r_m_st[22] && s1_rint_e_hi011 && !s1_a_rint_st[23];
		wire s1r_st = (s1_rint_e_lt126 && (s1_a_rint_st[30:23] != 8'd0)) || (|s1r_st_bits);
		wire [28:0] s1r_pre_sh = {3'd0, s1r_m, 2'd0};
		wire [25:0] s1r_s1_sh;
		wire [49:0] s1r_s1_shp = {24'd0, s1r_s1_sh};
		wire [25:0] s1r_sh_out;
		for (g_rku = 0; g_rku < 26; g_rku = g_rku + 1) begin : g_s1r_sh
			assign s1r_s1_sh[g_rku] =
				(s1_a_rint[24:23] == 2'd3) ? s1r_pre_sh[g_rku]     :
				(s1_a_rint[24:23] == 2'd2) ? s1r_pre_sh[g_rku + 1] :
				(s1_a_rint[24:23] == 2'd1) ? s1r_pre_sh[g_rku + 2] :
				                             s1r_pre_sh[g_rku + 3];
			if (g_rku < 13) begin : g_oh_a
				assign s1r_sh_out[g_rku] =
					(s1_rint_hi_oh_a[0] & s1r_s1_shp[g_rku])      | (s1_rint_hi_oh_a[1] & s1r_s1_shp[g_rku + 4])  |
					(s1_rint_hi_oh_a[2] & s1r_s1_shp[g_rku + 8])  | (s1_rint_hi_oh_a[3] & s1r_s1_shp[g_rku + 12]) |
					(s1_rint_hi_oh_a[4] & s1r_s1_shp[g_rku + 16]) | (s1_rint_hi_oh_a[5] & s1r_s1_shp[g_rku + 20]) |
					(s1_rint_hi_oh_a[6] & s1r_s1_shp[g_rku + 24]);
			end else begin : g_oh_b
				assign s1r_sh_out[g_rku] =
					(s1_rint_hi_oh_b[0] & s1r_s1_shp[g_rku])      | (s1_rint_hi_oh_b[1] & s1r_s1_shp[g_rku + 4])  |
					(s1_rint_hi_oh_b[2] & s1r_s1_shp[g_rku + 8])  | (s1_rint_hi_oh_b[3] & s1r_s1_shp[g_rku + 12]) |
					(s1_rint_hi_oh_b[4] & s1r_s1_shp[g_rku + 16]) | (s1_rint_hi_oh_b[5] & s1r_s1_shp[g_rku + 20]) |
					(s1_rint_hi_oh_b[6] & s1r_s1_shp[g_rku + 24]);
			end
		end
		wire [24:0] s1r_shm = s1r_sh_out[25:1];
		wire        s1r_g   = s1r_sh_out[0];
		reg         s1r_up;
		always @(*) begin
			case (s1_rint_rm)
			3'd1: s1r_up = 1'b0;
			3'd2: s1r_up = s1r_xs && (s1r_g || s1r_st);
			3'd3: s1r_up = !s1r_xs && (s1r_g || s1r_st);
			3'd4: s1r_up = s1r_g;
			default: s1r_up = s1r_g && (s1r_st || s1r_shm[0]);
			endcase
		end
		wire [5:0]  s1r_inc_g4;
		wire [6:0]  s1r_inc_p4;
		wire [24:0] s1r_inc_raw;
		assign s1r_inc_p4[0] = 1'b1;
		for (g_rku = 0; g_rku < 6; g_rku = g_rku + 1) begin : g_s1r_inc
			assign s1r_inc_g4[g_rku] = &s1r_shm[g_rku*4 +: 4];
			assign s1r_inc_p4[g_rku + 1] = &s1r_inc_g4[g_rku:0];
			assign s1r_inc_raw[g_rku*4 + 0] = s1r_inc_p4[g_rku];
			assign s1r_inc_raw[g_rku*4 + 1] = s1r_inc_p4[g_rku] & s1r_shm[g_rku*4 + 0];
			assign s1r_inc_raw[g_rku*4 + 2] = s1r_inc_p4[g_rku] & (&s1r_shm[g_rku*4 + 1 : g_rku*4 + 0]);
			assign s1r_inc_raw[g_rku*4 + 3] = s1r_inc_p4[g_rku] & (&s1r_shm[g_rku*4 + 2 : g_rku*4 + 0]);
		end
		assign s1r_inc_raw[24] = s1r_inc_p4[6];
		assign s1_n = s1_rint_e_ge150 ? {1'b0, s1r_m} : (s1r_shm ^ ({25{s1r_up}} & s1r_inc_raw));
		wire unused_s1r_ku = ^s1_a_rint_st[31:28];
`else
		am_fp_rint #(.LAT(0)) u_rint1 (
			.x(s1_a_rint),
			.rm(s1_rint_rm),
			.n(s1_n)
		);
`endif

		wire [31:0] s1_nega;
		wire carry_unused1_neg;
		am_sub #(.W(32)) u_neg1 (
			.a(32'd0),
			.b(s1_a_neg),
			.bi(1'b0),
			.d(s1_nega),
			.bo(carry_unused1_neg)
		);

		wire s1_is_i2f = s1_op_neg_s || s1_op_negu;
		wire s1_s_val = s1_op_neg_s ? s1_a_i2f[31] : s1_op_negu ? 1'b0 : s1_xf[31];
		wire [4:0] s1_neg_sel = s1_op_neg & s1_a_i2f_sgn;
		wire [31:0] s1_i2f_in = {
			s1_neg_sel[4] ? s1_nega[31:25] : s1_a_i2f[31:25],
			s1_neg_sel[3] ? s1_nega[24:18] : s1_a_i2f[24:18],
			s1_neg_sel[2] ? s1_nega[17:12] : s1_a_i2f[17:12],
			s1_neg_sel[1] ? s1_nega[11:6]  : s1_a_i2f[11:6],
			s1_neg_sel[0] ? s1_nega[5:0]   : s1_a_i2f[5:0]
		};
		/* Precompute i2f nibble LOD flags in Stage 1 (depth <= 9 cmos3) */
		wire [7:0] s1_i2f_nib_nz, s1_i2f_nib_b1, s1_i2f_nib_b0;
		genvar g_i1n;
		for (g_i1n = 0; g_i1n < 8; g_i1n = g_i1n + 1) begin : g_s1_i2f_nib
			wire [3:0] nb = s1_i2f_in[g_i1n*4 +: 4];
			assign s1_i2f_nib_nz[g_i1n] = |nb;
			assign s1_i2f_nib_b1[g_i1n] = nb[3] | nb[2];
			assign s1_i2f_nib_b0[g_i1n] = nb[3] | (~nb[2] & nb[1]);
		end
		wire s1_fl_nan     = (s1_a_cmp[30:23] == 8'hFF && s1_a_cmp[22:0] != 23'd0);
		wire s1_fl_pass_a  = (s1_a_cmp[30:23] >= 8'd150 || s1_a_cmp[30:23] == 8'd0);
		wire s1_fl_pass_oa = (s1_a_cmp_xf[30:23] >= 8'd150 || s1_a_cmp_xf[30:23] == 8'd0);
		wire s1_fl_pass_b1 = (s1_a_cmp_off[30:23]  >= 8'd150 || s1_a_cmp_off[30:23]  == 8'd0);
		wire s1_fl_pass_b2 = (s1_a_cmp_off2[30:23] >= 8'd150 || s1_a_cmp_off2[30:23] == 8'd0);
		wire s1_fl_exp0_a  = (s1_a_cmp[30:23] == 8'd0);
		wire s1_fl_exp0_b  = (s1_a_cmp_off[30:23] == 8'd0);
		wire s1_fl_direct_o = (s1_a_cmp_off[30:23] >= 8'd150 || s1_a_cmp_off[30:23] == 8'd0);
		wire s1_fl_direct_z = (s1_a_cmp[30:23] >= 8'd150 || s1_a_cmp[30:23] == 8'd0);
		wire [11:0] s1_exp_a_o  = {4'd0, s1_a_cmp_off[30:23]};
		wire [11:0] s1_exp_a_o2 = {4'd0, s1_a_cmp_off2[30:23]};
		wire [11:0] s1_exp_a_o3 = {4'd0, s1_a_cmp_off3[30:23]};
		wire [11:0] s1_exp_a_o4 = {4'd0, s1_a_cmp_off4[30:23]};
		wire [11:0] s1_exp_a_z  = {4'd0, s1_a_cmp[30:23]};
		wire [11:0] s1_off150_raw, s1_off152_raw, s1_off101_raw;
		wire [11:0] s1_z150_raw,   s1_z152_raw,   s1_z101_raw, s1_f_t50_w;
		wire [11:0] s1_o153_raw, s1_o154_raw, s1_o155_raw;
		wire [9:0]  s1_fract_bo_unused;
		am_sub #(.W(12)) u_f1_o150 (.a(12'd150), .b(s1_exp_a_o),  .bi(1'b0), .d(s1_off150_raw), .bo(s1_fract_bo_unused[0]));
		am_sub #(.W(12)) u_f1_o152 (.a(12'd152), .b(s1_exp_a_o2), .bi(1'b0), .d(s1_off152_raw), .bo(s1_fract_bo_unused[1]));
		am_sub #(.W(12)) u_f1_o153 (.a(12'd160), .b(s1_exp_a_o3), .bi(1'b0), .d(s1_o153_raw),   .bo(s1_fract_bo_unused[7]));
		am_sub #(.W(12)) u_f1_o154 (.a(12'd168), .b(s1_exp_a_o3), .bi(1'b0), .d(s1_o154_raw),   .bo(s1_fract_bo_unused[8]));
		am_sub #(.W(12)) u_f1_o155 (.a(12'd176), .b(s1_exp_a_o3), .bi(1'b0), .d(s1_o155_raw),   .bo(s1_fract_bo_unused[9]));
		am_sub #(.W(12)) u_f1_o101 (.a(12'd101), .b(s1_exp_a_o4), .bi(1'b0), .d(s1_off101_raw), .bo(s1_fract_bo_unused[2]));
		am_sub #(.W(12)) u_f1_z150 (.a(12'd23),  .b(s1_exp_a_z),  .bi(1'b0), .d(s1_z150_raw),   .bo(s1_fract_bo_unused[3]));
		am_sub #(.W(12)) u_f1_z152 (.a(12'd25),  .b(s1_exp_a_z),  .bi(1'b0), .d(s1_z152_raw),   .bo(s1_fract_bo_unused[4]));
		am_sub #(.W(12)) u_f1_z101 (.a(12'hFE6), .b(s1_exp_a_z),  .bi(1'b0), .d(s1_z101_raw),   .bo(s1_fract_bo_unused[5]));
		am_sub #(.W(12)) u_f1_t50  (.a(s1_exp_a_o3), .b(12'd100), .bi(1'b0), .d(s1_f_t50_w),    .bo(s1_fract_bo_unused[6]));
		wire [11:0] s1_f_off150 = s1_fl_direct_o ? 12'd23   : s1_off150_raw;
		wire [11:0] s1_f_off152 = s1_fl_direct_o ? 12'd25   : s1_off152_raw;
		wire [11:0] s1_f_off101 = s1_fl_direct_o ? 12'hFE6  : s1_off101_raw;
		wire [11:0] s1_f_z150   = s1_fl_direct_z ? 12'd23   : s1_z150_raw;
		wire [11:0] s1_f_z152   = s1_fl_direct_z ? 12'd25   : s1_z152_raw;
		wire [11:0] s1_f_z101   = s1_fl_direct_z ? 12'hFE6  : s1_z101_raw;
		wire        s1_fz_kright_w = s1_fl_direct_z || (s1_a_cmp[30:23] <= 8'd48);

		/* Stage 1 pre-decoded FRACT sticky masks, carry-out bits, and shifted 1-hot kh tables (<= 11 cmos3) */
		wire [2:0] s1_m3_a, s1_m3_b;
		wire [2:0] s1_m3_a_p1, s1_m3_b_p2, s1_m3_b_p3, s1_m3_a_p4, s1_m3_a_p5, s1_m3_b_p6, s1_m3_b_p7;
		wire [8:0] s1_m3_co_u;
		am_sub #(.W(3)) u_m3_a  (.a(3'd0), .b(s1_a_cmp_off[25:23]),  .bi(1'b0), .d(s1_m3_a), .bo(s1_m3_co_u[0]));
		am_sub #(.W(3)) u_m3_b  (.a(3'd0), .b(s1_a_cmp_off5[25:23]), .bi(1'b0), .d(s1_m3_b), .bo(s1_m3_co_u[1]));
		am_sub #(.W(3)) u_m3_p1 (.a(3'd1), .b(s1_a_cmp_off[25:23]),  .bi(1'b0), .d(s1_m3_a_p1), .bo(s1_m3_co_u[2]));
		am_sub #(.W(3)) u_m3_p2 (.a(3'd2), .b(s1_a_cmp_off5[25:23]), .bi(1'b0), .d(s1_m3_b_p2), .bo(s1_m3_co_u[3]));
		am_sub #(.W(3)) u_m3_p3 (.a(3'd3), .b(s1_a_cmp_off5[25:23]), .bi(1'b0), .d(s1_m3_b_p3), .bo(s1_m3_co_u[4]));
		am_sub #(.W(3)) u_m3_p4 (.a(3'd4), .b(s1_a_cmp_off[25:23]),  .bi(1'b0), .d(s1_m3_a_p4), .bo(s1_m3_co_u[5]));
		am_sub #(.W(3)) u_m3_p5 (.a(3'd5), .b(s1_a_cmp_off[25:23]),  .bi(1'b0), .d(s1_m3_a_p5), .bo(s1_m3_co_u[6]));
		am_sub #(.W(3)) u_m3_p6 (.a(3'd6), .b(s1_a_cmp_off5[25:23]), .bi(1'b0), .d(s1_m3_b_p6), .bo(s1_m3_co_u[7]));
		am_sub #(.W(3)) u_m3_p7 (.a(3'd7), .b(s1_a_cmp_off5[25:23]), .bi(1'b0), .d(s1_m3_b_p7), .bo(s1_m3_co_u[8]));
		wire       unused_s1_off5 = (^s1_a_cmp_off5[31:26]) ^ (^s1_a_cmp_off5[22:0]) ^ (^s1_m3_co_u);
		function [7:0] f_mk_msk8;
			input [2:0] k3;
			begin
				case (k3)
				3'd0: f_mk_msk8 = 8'hFF;
				3'd1: f_mk_msk8 = 8'h7F;
				3'd2: f_mk_msk8 = 8'h3F;
				3'd3: f_mk_msk8 = 8'h1F;
				3'd4: f_mk_msk8 = 8'h0F;
				3'd5: f_mk_msk8 = 8'h07;
				3'd6: f_mk_msk8 = 8'h03;
				default: f_mk_msk8 = 8'h01;
				endcase
			end
		endfunction
		wire [7:0] s1_off_msk_e0 = f_mk_msk8(s1_m3_a);
		wire [7:0] s1_off_msk_e1 = f_mk_msk8(s1_m3_a_p1);
		wire [7:0] s1_off_msk_e2 = f_mk_msk8(s1_m3_b_p2);
		wire [7:0] s1_off_msk_e3 = f_mk_msk8(s1_m3_b_p3);
		wire [7:0] s1_off_msk_o0 = f_mk_msk8(s1_m3_a_p4);
		wire [7:0] s1_off_msk_o1 = f_mk_msk8(s1_m3_a_p5);
		wire [7:0] s1_off_msk_o2 = f_mk_msk8(s1_m3_b_p6);
		wire [7:0] s1_off_msk_o3 = f_mk_msk8(s1_m3_b_p7);
		wire [7:0] s1_c3_m_w = {
			(s1_m3_b > 3'd0), (s1_m3_b > 3'd1), (s1_m3_b > 3'd2), (s1_m3_b > 3'd3),
			(s1_m3_a > 3'd4), (s1_m3_a > 3'd5), (s1_m3_a > 3'd6), 1'b0
		};
		function [9:0] f_enc_kh10;
			input [11:0] v12;
			reg zhi;
			reg [3:0] h4;
			begin
				zhi = (v12[11:7] == 5'd0);
				h4  = v12[6:3];
				f_enc_kh10 = zhi ? {
					(h4 == 4'b0110), (h4 == 4'b0101), (h4 == 4'b0100), (h4 == 4'b0011),
					(h4 == 4'b0010), (h4 == 4'b0001), (h4 == 4'b0000), 3'b000
				} : 10'd0;
			end
		endfunction
		wire [9:0] s1_koh_d0_w = f_enc_kh10(s1_off152_raw);
		wire [9:0] s1_koh_d1_w = f_enc_kh10(s1_o153_raw);
		wire [9:0] s1_koh_d2_w = f_enc_kh10(s1_o154_raw);
		wire [9:0] s1_koh_d3_w = f_enc_kh10(s1_o155_raw);

		/* Stage 1 FRACT threshold bitmask precompute + FMA control decodes & operand flags */
		wire [24:0] s1_t50_bmask_w;
		genvar g_tm1;
		for (g_tm1 = 0; g_tm1 < 25; g_tm1 = g_tm1 + 1) begin : g_s1_t50m
			localparam [4:0] G_TM5 = g_tm1;
			assign s1_t50_bmask_w[g_tm1] = s1_f_t50_w[11] || (!s1_f_t50_w[11] && (s1_f_t50_w[10:5] == 6'd0) && (s1_f_t50_w[4:0] <= G_TM5));
		end
		wire s1_is_fract_w_a = (s1_op == OP_FRACT);
		wire s1_is_fract_w_b = (s1_op_d == OP_FRACT);

		wire s1_fy_b_w   = (s1_op == OP_FMUL || s1_op == OP_FMADD || s1_op == OP_FMSUB || s1_op == OP_FNMSUB || s1_op == OP_FNMADD);
		wire s1_fz_c_w   = (s1_op == OP_FMADD || s1_op == OP_FMSUB || s1_op == OP_FNMSUB || s1_op == OP_FNMADD);
		wire s1_fz_c_w_d = (s1_op_d == OP_FMADD || s1_op_d == OP_FMSUB || s1_op_d == OP_FNMSUB || s1_op_d == OP_FNMADD);
		wire s1_fx_neg_w = (s1_op == OP_FNMSUB || s1_op == OP_FNMADD);
		wire s1_fz_neg_w = (s1_op == OP_FSUB || s1_op == OP_FMSUB || s1_op == OP_FNMADD);
		wire s1_fz_z_w   = (s1_op == OP_FMUL || s1_op == OP_FRACT);
		wire s1_noc_w    = (s1_op == OP_FMUL);
		wire s1_rr_z_w   = (s1_op == OP_FRACT);
		wire s1_a_exp0_w = (s1_a[30:23] == 8'd0);
		wire s1_b_exp0_w = (s1_b[30:23] == 8'd0);
		wire s1_c_exp0_w = (s1_c[30:23] == 8'd0);
		wire s1_a_nan_w  = (s1_a[30:23] == 8'hFF) && (s1_a[22:0] != 23'd0);
		wire s1_b_nan_w  = (s1_b[30:23] == 8'hFF) && (s1_b[22:0] != 23'd0);
		wire s1_c_nan_w  = (s1_c[30:23] == 8'hFF) && (s1_c[22:0] != 23'd0);
		wire s1_a_inf_w  = (s1_a[30:23] == 8'hFF) && (s1_a[22:0] == 23'd0);
		wire s1_b_inf_w  = (s1_b[30:23] == 8'hFF) && (s1_b[22:0] == 23'd0);
		wire s1_c_inf_w  = (s1_c[30:23] == 8'hFF) && (s1_c[22:0] == 23'd0);

		/* Precompute FMA exponent sums in Stage 1 from s1_op, s1_a, s1_b, s1_c */
		wire [7:0] s1_ey = s1_fy_b_w ? s1_b[30:23] : 8'd127;
		wire [7:0] s1_ez = s1_noc_w  ? 8'd0 : s1_fz_c_w ? s1_c[30:23] : s1_b[30:23];
		wire [11:0] s1_fma_ab, s1_fma_c150, s1_fma_c152, s1_fma_c101;
		wire [3:0]  s1_fma_carry_unused;
		am_add #(.W(12)) u_fma1_ab   (.a({4'd0, s1_a[30:23]}), .b({4'd0, s1_ey}), .ci(1'b0), .s(s1_fma_ab),   .co(s1_fma_carry_unused[0]));
		am_add #(.W(12)) u_fma1_c150 (.a({4'd0, s1_ez}),      .b(12'd150),        .ci(1'b0), .s(s1_fma_c150), .co(s1_fma_carry_unused[1]));
		am_add #(.W(12)) u_fma1_c152 (.a({4'd0, s1_ez}),      .b(12'd152),        .ci(1'b0), .s(s1_fma_c152), .co(s1_fma_carry_unused[2]));
		am_add #(.W(12)) u_fma1_c101 (.a({4'd0, s1_ez}),      .b(12'd101),        .ci(1'b0), .s(s1_fma_c101), .co(s1_fma_carry_unused[3]));

		/* Precompute Stage 1 byte-wise compare flags on s1_a_cmp, s1_b_cmp (byte combine runs in Stage 2) */
		wire [31:0] s1_bf = f_flush(s1_b_cmp);
		wire        s1_cmp_na = (s1_xf[30:23] == 8'hFF) && (s1_xf[22:0] != 23'd0);
		wire        s1_cmp_nb = (s1_bf[30:23] == 8'hFF) && (s1_bf[22:0] != 23'd0);
		wire [3:0]  s1_eq_b = {
			(s1_xf[30:24] == s1_bf[30:24]),
			(s1_xf[23:16] == s1_bf[23:16]),
			(s1_xf[15:8]  == s1_bf[15:8]),
			(s1_xf[7:0]   == s1_bf[7:0])
		};
		wire [3:0]  s1_lt_b = {
			(s1_xf[30:24] < s1_bf[30:24]),
			(s1_xf[23:16] < s1_bf[23:16]),
			(s1_xf[15:8]  < s1_bf[15:8]),
			(s1_xf[7:0]   < s1_bf[7:0])
		};
		wire        s1_az      = (s1_xf[30:0] == 31'd0);
		wire        s1_bz      = (s1_bf[30:0] == 31'd0);
		wire        s1_bf_exp0 = (s1_bf[30:23] == 8'd0);

		/* --- Stage 2: Pipeline match & LOD/Shift (Register 2) --- */
		reg [31:0] s2_a, s2_b, s2_c;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s2_op, s2_op_b, s2_op_c;
		(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]  s2_rm;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s2_sat, s2_sat_b, s2_sat_c;
		reg [24:0] s2_n, s2_n_hi, s2_n_hi_b, s2_n_hi_ctl, s2_n_hi_ctl2, s2_n_lo, s2_n_lo_b, s2_n_f2i, s2_n_t50;
		(* keep = "true", equivalent_register_removal = "no" *) reg s2_n24_w6, s2_n24_oh, s2_n24_oh_e, s2_n24_oh_m, s2_n24_oh_k, s2_n24_oh_k2, s2_n24_oh_ctl, s2_n24_hi_a, s2_n24_hi_b;
		reg [31:0] s2_i2f_in;
		(* keep = "true", equivalent_register_removal = "no" *) reg [7:0]  s2_i2f_nib_nz, s2_i2f_nib_nz_s0, s2_i2f_nib_nz_s1, s2_i2f_nib_nz_hi, s2_i2f_nib_nz_hi_b, s2_i2f_nib_nz_lo;
		(* keep = "true", equivalent_register_removal = "no" *) reg [7:0]  s2_i2f_nib_b1, s2_i2f_nib_b1_b, s2_i2f_nib_b0, s2_i2f_nib_b0_b;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s2_is_i2f, s2_is_i2f_e;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s2_is_i2f_w;
		reg        s2_s_val;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s2_fl_nan_v, s2_fl_pass_ov_v, s2_fl_pass_r_v, s2_fl_exp0_r_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  s2_fl_pass_fk_v, s2_fl_exp0_f2i_v, s2_fl_exp0_fk_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s2_fl_nan_r, s2_fl_pass_r, s2_fl_pass_fk, s2_fl_pass_ov;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s2_fl_exp0_r, s2_fl_exp0_zc;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  s2_fl_exp0_cmp_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]  s2_bf_exp0_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  s2_eq_b, s2_lt_b, s2_eq_b1, s2_lt_b1, s2_eq_b2, s2_lt_b2, s2_eq_b3, s2_lt_b3;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s2_cmp_na, s2_cmp_nb, s2_az, s2_bz, s2_as, s2_bs;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s2_cmp_na1, s2_cmp_nb1, s2_az1, s2_bz1, s2_as1, s2_bs1;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s2_cmp_na2, s2_cmp_nb2, s2_az2, s2_bz2, s2_as2, s2_bs2;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s2_cmp_na3, s2_cmp_nb3, s2_az3, s2_bz3, s2_as3, s2_bs3;
		reg [11:0] s2_f_off150, s2_f_off152, s2_f_off101;
		reg [11:0] s2_f_z150,   s2_f_z152,   s2_f_z101;
		(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] s2_off_msk_e0, s2_off_msk_e1, s2_off_msk_e2, s2_off_msk_e3;
		(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] s2_off_msk_o0, s2_off_msk_o1, s2_off_msk_o2, s2_off_msk_o3;
		(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] s2_koh_d0, s2_koh_d1, s2_koh_d2, s2_koh_d3;
		(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] s2_c3_m;
		reg [24:0] s2_t50_bmask;
		reg        s2_fz_kright;
		reg [11:0] s2_fma_ab,   s2_fma_c150, s2_fma_c152, s2_fma_c101;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s2_fy_b, s2_fz_c, s2_fx_neg, s2_fz_neg, s2_fz_z, s2_noc_r, s2_rr_z;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  s2_fz_z_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s2_fz_c_v, s2_is_fract_fz, s2_is_fract_c;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  s2_is_fract_mc;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s2_fc_sel_fma_v, s2_fc_sel_xf_v, s2_fc_sel_rn_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  s2_fmc_sel_fma_v, s2_fmc_sel_xf_v, s2_fmc_sel_rn_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  s2_is_fract_k, s2_is_fract_ka, s2_is_fract_kp;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s2_is_fract_ctl;
		reg        s2_a_exp0, s2_b_exp0, s2_c_exp0;
		reg        s2_a_nan,  s2_b_nan,  s2_c_nan;
		reg        s2_a_inf,  s2_b_inf,  s2_c_inf;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s2_a           <= 32'd0;
				s2_b           <= 32'd0;
				s2_c           <= 32'd0;
				s2_op          <= 5'd0;
				s2_op_b        <= 5'd0;
				s2_op_c        <= 5'd0;
				s2_rm          <= 3'd0;
				s2_sat         <= 1'b0;
				s2_sat_b       <= 1'b0;
				s2_sat_c       <= 1'b0;
				s2_n           <= 25'd0;
				s2_n_hi        <= 25'd0;
				s2_n_hi_b      <= 25'd0;
				s2_n_hi_ctl    <= 25'd0;
				s2_n_hi_ctl2   <= 25'd0;
				s2_n_lo        <= 25'd0;
				s2_n_lo_b      <= 25'd0;
				s2_n_f2i       <= 25'd0;
				s2_n_t50       <= 25'd0;
				s2_n24_w6      <= 1'b0;
				s2_n24_oh      <= 1'b0;
				s2_n24_oh_e    <= 1'b0;
				s2_n24_oh_m    <= 1'b0;
				s2_n24_oh_k    <= 1'b0;
				s2_n24_oh_k2   <= 1'b0;
				s2_n24_oh_ctl  <= 1'b0;
				s2_n24_hi_a    <= 1'b0;
				s2_n24_hi_b    <= 1'b0;
				s2_i2f_in      <= 32'd0;
				s2_i2f_nib_nz    <= 8'd0;
				s2_i2f_nib_nz_s0 <= 8'd0;
				s2_i2f_nib_nz_s1 <= 8'd0;
				s2_i2f_nib_nz_hi <= 8'd0;
				s2_i2f_nib_nz_hi_b <= 8'd0;
				s2_i2f_nib_nz_lo <= 8'd0;
				s2_i2f_nib_b1    <= 8'd0;
				s2_i2f_nib_b1_b  <= 8'd0;
				s2_i2f_nib_b0    <= 8'd0;
				s2_i2f_nib_b0_b  <= 8'd0;
				s2_is_i2f      <= 1'b0;
				s2_is_i2f_e    <= 1'b0;
				s2_is_i2f_w    <= 5'd0;
				s2_s_val       <= 1'b0;
				s2_fl_nan_v    <= 5'd0;
				s2_fl_pass_ov_v<= 5'd0;
				s2_fl_pass_r_v <= 5'd0;
				s2_fl_exp0_r_v <= 5'd0;
				s2_fl_pass_fk_v<= 4'd0;
				s2_fl_exp0_f2i_v<= 4'd0;
				s2_fl_exp0_fk_v<= 4'd0;
				s2_fl_nan_r    <= 1'b0;
				s2_fl_pass_r   <= 1'b0;
				s2_fl_pass_fk  <= 1'b0;
				s2_fl_pass_ov  <= 1'b0;
				s2_fl_exp0_r   <= 1'b0;
				s2_fl_exp0_zc  <= 1'b0;
				s2_fl_exp0_cmp_v <= 4'd0;
				s2_bf_exp0_v   <= 3'd0;
				s2_eq_b        <= 4'd0; s2_lt_b        <= 4'd0;
				s2_eq_b1       <= 4'd0; s2_lt_b1       <= 4'd0;
				s2_eq_b2       <= 4'd0; s2_lt_b2       <= 4'd0;
				s2_eq_b3       <= 4'd0; s2_lt_b3       <= 4'd0;
				s2_cmp_na      <= 1'b0; s2_cmp_nb      <= 1'b0; s2_az  <= 1'b0; s2_bz  <= 1'b0; s2_as  <= 1'b0; s2_bs  <= 1'b0;
				s2_cmp_na1     <= 1'b0; s2_cmp_nb1     <= 1'b0; s2_az1 <= 1'b0; s2_bz1 <= 1'b0; s2_as1 <= 1'b0; s2_bs1 <= 1'b0;
				s2_cmp_na2     <= 1'b0; s2_cmp_nb2     <= 1'b0; s2_az2 <= 1'b0; s2_bz2 <= 1'b0; s2_as2 <= 1'b0; s2_bs2 <= 1'b0;
				s2_cmp_na3     <= 1'b0; s2_cmp_nb3     <= 1'b0; s2_az3 <= 1'b0; s2_bz3 <= 1'b0; s2_as3 <= 1'b0; s2_bs3 <= 1'b0;
				s2_f_off150    <= 12'd0;
				s2_f_off152    <= 12'd0;
				s2_f_off101    <= 12'd0;
				s2_f_z150      <= 12'd0;
				s2_f_z152      <= 12'd0;
				s2_f_z101      <= 12'd0;
				s2_off_msk_e0  <= 8'd0; s2_off_msk_e1  <= 8'd0; s2_off_msk_e2  <= 8'd0; s2_off_msk_e3  <= 8'd0;
				s2_off_msk_o0  <= 8'd0; s2_off_msk_o1  <= 8'd0; s2_off_msk_o2  <= 8'd0; s2_off_msk_o3  <= 8'd0;
				s2_koh_d0      <= 10'd0; s2_koh_d1     <= 10'd0; s2_koh_d2     <= 10'd0; s2_koh_d3     <= 10'd0;
				s2_c3_m        <= 8'd0;
				s2_t50_bmask   <= 25'd0;
				s2_fz_kright   <= 1'b0;
				s2_fma_ab      <= 12'd0;
				s2_fma_c150    <= 12'd0;
				s2_fma_c152    <= 12'd0;
				s2_fma_c101    <= 12'd0;
				s2_fy_b        <= 1'b0;
				s2_fz_c        <= 1'b0;
				s2_fz_c_v      <= 5'd0;
				s2_is_fract_fz <= 5'd0;
				s2_is_fract_c  <= 5'd0;
				s2_is_fract_mc <= 4'd0;
				s2_fc_sel_fma_v <= 5'd0;
				s2_fc_sel_xf_v  <= 5'd0;
				s2_fc_sel_rn_v  <= 5'd0;
				s2_fmc_sel_fma_v<= 4'd0;
				s2_fmc_sel_xf_v <= 4'd0;
				s2_fmc_sel_rn_v <= 4'd0;
				s2_is_fract_k  <= 2'd0;
				s2_is_fract_ka <= 2'd0;
				s2_is_fract_kp <= 2'd0;
				s2_is_fract_ctl<= 1'b0;
				s2_fx_neg      <= 1'b0;
				s2_fz_neg      <= 1'b0;
				s2_fz_z        <= 1'b0;
				s2_fz_z_v      <= 4'd0;
				s2_noc_r       <= 1'b0;
				s2_rr_z        <= 1'b0;
				s2_a_exp0      <= 1'b0;
				s2_b_exp0      <= 1'b0;
				s2_c_exp0      <= 1'b0;
				s2_a_nan       <= 1'b0;
				s2_b_nan       <= 1'b0;
				s2_c_nan       <= 1'b0;
				s2_a_inf       <= 1'b0;
				s2_b_inf       <= 1'b0;
				s2_c_inf       <= 1'b0;
			end else if (en) begin
				s2_a           <= s1_a;
				s2_b           <= s1_b;
				s2_c           <= s1_c;
				s2_op          <= s1_op;
				s2_op_b        <= s1_op_b;
				s2_op_c        <= s1_op;
				s2_rm          <= s1_rm;
				s2_sat         <= s1_sat;
				s2_sat_b       <= s1_sat;
				s2_sat_c       <= s1_sat;
				s2_n           <= s1_n;
				s2_n_hi        <= s1_n;
				s2_n_hi_b      <= s1_n;
				s2_n_hi_ctl    <= s1_n;
				s2_n_hi_ctl2   <= s1_n;
				s2_n_lo        <= s1_n;
				s2_n_lo_b      <= s1_n;
				s2_n_f2i       <= s1_n;
				s2_n_t50       <= s1_n;
				s2_n24_w6      <= s1_n[24];
				s2_n24_oh      <= s1_n[24];
				s2_n24_oh_e    <= s1_n[24];
				s2_n24_oh_m    <= s1_n[24];
				s2_n24_oh_k    <= s1_n[24];
				s2_n24_oh_k2   <= s1_n[24];
				s2_n24_oh_ctl  <= s1_n[24];
				s2_n24_hi_a    <= s1_n[24];
				s2_n24_hi_b    <= s1_n[24];
				s2_i2f_in      <= s1_i2f_in;
				s2_i2f_nib_nz    <= s1_i2f_nib_nz;
				s2_i2f_nib_nz_s0 <= s1_i2f_nib_nz;
				s2_i2f_nib_nz_s1 <= s1_i2f_nib_nz;
				s2_i2f_nib_nz_hi <= s1_i2f_nib_nz;
				s2_i2f_nib_nz_hi_b <= s1_i2f_nib_nz;
				s2_i2f_nib_nz_lo <= s1_i2f_nib_nz;
				s2_i2f_nib_b1    <= s1_i2f_nib_b1;
				s2_i2f_nib_b1_b  <= s1_i2f_nib_b1;
				s2_i2f_nib_b0    <= s1_i2f_nib_b0;
				s2_i2f_nib_b0_b  <= s1_i2f_nib_b0;
				s2_is_i2f      <= s1_is_i2f;
				s2_is_i2f_e    <= s1_is_i2f;
				s2_is_i2f_w    <= {5{s1_is_i2f}};
				s2_s_val       <= s1_s_val;
				s2_fl_nan_v    <= {5{s1_fl_nan}};
				s2_fl_pass_ov_v<= {5{s1_fl_pass_oa}};
				s2_fl_pass_r_v <= {5{s1_fl_pass_a}};
				s2_fl_exp0_r_v <= {5{s1_fl_exp0_a}};
				s2_fl_pass_fk_v<= {4{s1_fl_pass_b2}};
				s2_fl_exp0_f2i_v<= {4{s1_fl_exp0_a}};
				s2_fl_exp0_fk_v<= {4{s1_fl_exp0_b}};
				s2_fl_nan_r    <= s1_fl_nan;
				s2_fl_pass_r   <= s1_fl_pass_a;
				s2_fl_pass_fk  <= s1_fl_pass_b2;
				s2_fl_pass_ov  <= s1_fl_pass_oa;
				s2_fl_exp0_r   <= s1_fl_exp0_a;
				s2_fl_exp0_zc  <= s1_fl_exp0_a;
				s2_fl_exp0_cmp_v <= {4{s1_fl_exp0_b}};
				s2_bf_exp0_v   <= {3{s1_bf_exp0}};
				s2_eq_b        <= s1_eq_b; s2_lt_b  <= s1_lt_b;
				s2_eq_b1       <= s1_eq_b; s2_lt_b1 <= s1_lt_b;
				s2_eq_b2       <= s1_eq_b; s2_lt_b2 <= s1_lt_b;
				s2_eq_b3       <= s1_eq_b; s2_lt_b3 <= s1_lt_b;
				s2_cmp_na      <= s1_cmp_na; s2_cmp_nb  <= s1_cmp_nb; s2_az  <= s1_az; s2_bz  <= s1_bz; s2_as  <= s1_xf[31]; s2_bs  <= s1_bf[31];
				s2_cmp_na1     <= s1_cmp_na; s2_cmp_nb1 <= s1_cmp_nb; s2_az1 <= s1_az; s2_bz1 <= s1_bz; s2_as1 <= s1_xf[31]; s2_bs1 <= s1_bf[31];
				s2_cmp_na2     <= s1_cmp_na; s2_cmp_nb2 <= s1_cmp_nb; s2_az2 <= s1_az; s2_bz2 <= s1_bz; s2_as2 <= s1_xf[31]; s2_bs2 <= s1_bf[31];
				s2_cmp_na3     <= s1_cmp_na; s2_cmp_nb3 <= s1_cmp_nb; s2_az3 <= s1_az; s2_bz3 <= s1_bz; s2_as3 <= s1_xf[31]; s2_bs3 <= s1_bf[31];
				s2_f_off150    <= s1_f_off150;
				s2_f_off152    <= s1_f_off152;
				s2_f_off101    <= s1_f_off101;
				s2_f_z150      <= s1_f_z150;
				s2_f_z152      <= s1_f_z152;
				s2_f_z101      <= s1_f_z101;
				s2_off_msk_e0  <= s1_off_msk_e0; s2_off_msk_e1 <= s1_off_msk_e1; s2_off_msk_e2 <= s1_off_msk_e2; s2_off_msk_e3 <= s1_off_msk_e3;
				s2_off_msk_o0  <= s1_off_msk_o0; s2_off_msk_o1 <= s1_off_msk_o1; s2_off_msk_o2 <= s1_off_msk_o2; s2_off_msk_o3 <= s1_off_msk_o3;
				s2_koh_d0      <= s1_koh_d0_w;   s2_koh_d1     <= s1_koh_d1_w;   s2_koh_d2     <= s1_koh_d2_w;   s2_koh_d3     <= s1_koh_d3_w;
				s2_c3_m        <= s1_c3_m_w;
				s2_t50_bmask   <= s1_t50_bmask_w;
				s2_fz_kright   <= s1_fz_kright_w;
				s2_fma_ab      <= s1_fma_ab;
				s2_fma_c150    <= s1_fma_c150;
				s2_fma_c152    <= s1_fma_c152;
				s2_fma_c101    <= s1_fma_c101;
				s2_fy_b        <= s1_fy_b_w;
				s2_fz_c        <= s1_fz_c_w;
				s2_fz_c_v      <= {5{s1_fz_c_w_d}};
				s2_is_fract_fz <= {5{s1_is_fract_w_a}};
				s2_is_fract_c  <= {5{s1_is_fract_w_a}};
				s2_is_fract_mc <= {4{s1_is_fract_w_a}};
				s2_fc_sel_fma_v <= {5{!s1_is_fract_w_b}};
				s2_fc_sel_xf_v  <= {5{s1_is_fract_w_b && !s1_fl_exp0_b && !s1_fl_nan && s1_fl_pass_b1}};
				s2_fc_sel_rn_v  <= {5{s1_is_fract_w_b && !s1_fl_exp0_b && !s1_fl_nan && !s1_fl_pass_b1}};
				s2_fmc_sel_fma_v<= {4{!s1_is_fract_w_b}};
				s2_fmc_sel_xf_v <= {4{s1_is_fract_w_b && (s1_fl_nan || s1_fl_pass_b1)}};
				s2_fmc_sel_rn_v <= {4{s1_is_fract_w_b && !s1_fl_nan && !s1_fl_pass_b1}};
				s2_is_fract_k  <= {2{s1_is_fract_w_a}};
				s2_is_fract_ka <= {2{s1_is_fract_w_a}};
				s2_is_fract_kp <= {2{s1_is_fract_w_b}};
				s2_is_fract_ctl<= s1_is_fract_w_b;
				s2_fx_neg      <= s1_fx_neg_w;
				s2_fz_neg      <= s1_fz_neg_w;
				s2_fz_z        <= s1_fz_z_w;
				s2_fz_z_v      <= {4{s1_fz_z_w}};
				s2_noc_r       <= s1_noc_w;
				s2_rr_z        <= s1_rr_z_w;
				s2_a_exp0      <= s1_a_exp0_w;
				s2_b_exp0      <= s1_b_exp0_w;
				s2_c_exp0      <= s1_c_exp0_w;
				s2_a_nan       <= s1_a_nan_w;
				s2_b_nan       <= s1_b_nan_w;
				s2_c_nan       <= s1_c_nan_w;
				s2_a_inf       <= s1_a_inf_w;
				s2_b_inf       <= s1_b_inf_w;
				s2_c_inf       <= s1_c_inf_w;
			end
		end

		/* Stage 2: pre-computed nibble i2f LOD + 1-hot parallel rint LOD/shift (<= 12 cmos3) */
		wire [31:0] s2_xf = s2_fl_exp0_r ? {s2_a[31], 31'd0} : s2_a;
		wire s2_s = s2_s_val;

		wire [7:0] i2f_nib_nz = s2_i2f_nib_nz;
		wire [7:0] i2f_nib_b1 = s2_i2f_nib_b1;
		wire [7:0] i2f_nib_b0 = s2_i2f_nib_b0;
		wire i2f_hi_nz = |i2f_nib_nz[7:4];
		wire i2f_lo_nz = |i2f_nib_nz[3:0];
		wire [3:0] i2f_hw_1h = {
			i2f_nib_nz[7],
			i2f_nib_nz[6] & ~i2f_nib_nz[7],
			i2f_nib_nz[5] & ~|i2f_nib_nz[7:6],
			i2f_nib_nz[4] & ~|i2f_nib_nz[7:5]
		};
		wire [3:0] i2f_lw_1h = {
			i2f_nib_nz[3],
			i2f_nib_nz[2] & ~i2f_nib_nz[3],
			i2f_nib_nz[1] & ~|i2f_nib_nz[3:2],
			i2f_nib_nz[0] & ~|i2f_nib_nz[3:1]
		};
		wire [1:0] i2f_hw_idx = {i2f_nib_nz[7] | i2f_nib_nz[6], i2f_nib_nz[7] | (~i2f_nib_nz[6] & i2f_nib_nz[5])};
		wire [1:0] i2f_lw_idx = {i2f_nib_nz[3] | i2f_nib_nz[2], i2f_nib_nz[3] | (~i2f_nib_nz[2] & i2f_nib_nz[1])};
		wire i2f_hi_b1 = |(i2f_hw_1h & i2f_nib_b1[7:4]);
		wire i2f_lo_b1 = |(i2f_lw_1h & i2f_nib_b1[3:0]);
		wire i2f_hi_b0 = |(i2f_hw_1h & i2f_nib_b0[7:4]);
		wire i2f_lo_b0 = |(i2f_lw_1h & i2f_nib_b0[3:0]);
		wire s2_i2f_nz = i2f_hi_nz | i2f_lo_nz;
		wire [4:0] s2_i2f_msb = {
			i2f_hi_nz,
			i2f_hi_nz ? i2f_hw_idx[1] : i2f_lw_idx[1],
			i2f_hi_nz ? i2f_hw_idx[0] : i2f_lw_idx[0],
			i2f_hi_nz ? i2f_hi_b1 : i2f_lo_b1,
			i2f_hi_nz ? i2f_hi_b0 : i2f_lo_b0
		};
		wire [3:0] i2f_hw_1h_hib = {
			s2_i2f_nib_nz_hi_b[7],
			s2_i2f_nib_nz_hi_b[6] & ~s2_i2f_nib_nz_hi_b[7],
			s2_i2f_nib_nz_hi_b[5] & ~|s2_i2f_nib_nz_hi_b[7:6],
			s2_i2f_nib_nz_hi_b[4] & ~|s2_i2f_nib_nz_hi_b[7:5]
		};
		wire [3:0] i2f_lw_1h_hib = {
			s2_i2f_nib_nz_hi_b[3],
			s2_i2f_nib_nz_hi_b[2] & ~s2_i2f_nib_nz_hi_b[3],
			s2_i2f_nib_nz_hi_b[1] & ~|s2_i2f_nib_nz_hi_b[3:2],
			s2_i2f_nib_nz_hi_b[0] & ~|s2_i2f_nib_nz_hi_b[3:1]
		};
		wire [3:0] i2f_hw_1h_hi = {
			s2_i2f_nib_nz_hi[7],
			s2_i2f_nib_nz_hi[6] & ~s2_i2f_nib_nz_hi[7],
			s2_i2f_nib_nz_hi[5] & ~|s2_i2f_nib_nz_hi[7:6],
			s2_i2f_nib_nz_hi[4] & ~|s2_i2f_nib_nz_hi[7:5]
		};
		wire [3:0] i2f_lw_1h_hi = {
			s2_i2f_nib_nz_hi[3],
			s2_i2f_nib_nz_hi[2] & ~s2_i2f_nib_nz_hi[3],
			s2_i2f_nib_nz_hi[1] & ~|s2_i2f_nib_nz_hi[3:2],
			s2_i2f_nib_nz_hi[0] & ~|s2_i2f_nib_nz_hi[3:1]
		};
		wire [3:0] i2f_hw_1h_lo = {
			s2_i2f_nib_nz_lo[7],
			s2_i2f_nib_nz_lo[6] & ~s2_i2f_nib_nz_lo[7],
			s2_i2f_nib_nz_lo[5] & ~|s2_i2f_nib_nz_lo[7:6],
			s2_i2f_nib_nz_lo[4] & ~|s2_i2f_nib_nz_lo[7:5]
		};
		wire [3:0] i2f_lw_1h_lo = {
			s2_i2f_nib_nz_lo[3],
			s2_i2f_nib_nz_lo[2] & ~s2_i2f_nib_nz_lo[3],
			s2_i2f_nib_nz_lo[1] & ~|s2_i2f_nib_nz_lo[3:2],
			s2_i2f_nib_nz_lo[0] & ~|s2_i2f_nib_nz_lo[3:1]
		};
		wire [59:0] i2f_in_p = {s2_i2f_in, 28'd0};
		wire [31:0] i2f_sh_hi, i2f_sh_lo_n, s2_w_i2f_hi_w, s2_w_i2f_lo_w;
		wire [34:0] i2f_sh_hi_p = {i2f_sh_hi, 3'd0};
		wire [34:0] i2f_sh_lo_p = {i2f_sh_lo_n, 3'd0};
		genvar gi2f;
		for (gi2f = 0; gi2f < 32; gi2f = gi2f + 1) begin : g_i2f_sh1
			wire [3:0] hw_sel = (gi2f >= 24) ? i2f_hw_1h_hib : (gi2f >= 16) ? i2f_hw_1h_hi : i2f_hw_1h_lo;
			wire [3:0] lw_sel = (gi2f >= 24) ? i2f_lw_1h_hib : (gi2f >= 16) ? i2f_lw_1h_hi : i2f_lw_1h_lo;
			assign i2f_sh_hi[gi2f] =
				(hw_sel[3] & i2f_in_p[gi2f + 28]) |
				(hw_sel[2] & i2f_in_p[gi2f + 24]) |
				(hw_sel[1] & i2f_in_p[gi2f + 20]) |
				(hw_sel[0] & i2f_in_p[gi2f + 16]);
			assign i2f_sh_lo_n[gi2f] =
				(lw_sel[3] & i2f_in_p[gi2f + 12]) |
				(lw_sel[2] & i2f_in_p[gi2f + 8])  |
				(lw_sel[1] & i2f_in_p[gi2f + 4])  |
				(lw_sel[0] & i2f_in_p[gi2f]);
		end
		wire       i2f_hi_s0 = |s2_i2f_nib_nz_s0[7:4];
		wire [1:0] i2f_amt_hi_s0 = ~{
			(s2_i2f_nib_nz_s0[7] & s2_i2f_nib_b1[7]) | (~s2_i2f_nib_nz_s0[7] & ((s2_i2f_nib_nz_s0[6] & s2_i2f_nib_b1[6]) | (~s2_i2f_nib_nz_s0[6] & ((s2_i2f_nib_nz_s0[5] & s2_i2f_nib_b1[5]) | (~s2_i2f_nib_nz_s0[5] & s2_i2f_nib_b1[4]))))),
			(s2_i2f_nib_nz_s0[7] & s2_i2f_nib_b0[7]) | (~s2_i2f_nib_nz_s0[7] & ((s2_i2f_nib_nz_s0[6] & s2_i2f_nib_b0[6]) | (~s2_i2f_nib_nz_s0[6] & ((s2_i2f_nib_nz_s0[5] & s2_i2f_nib_b0[5]) | (~s2_i2f_nib_nz_s0[5] & s2_i2f_nib_b0[4])))))
		};
		wire [1:0] i2f_amt_lo_s0 = ~{
			(s2_i2f_nib_nz_s0[3] & s2_i2f_nib_b1[3]) | (~s2_i2f_nib_nz_s0[3] & ((s2_i2f_nib_nz_s0[2] & s2_i2f_nib_b1[2]) | (~s2_i2f_nib_nz_s0[2] & ((s2_i2f_nib_nz_s0[1] & s2_i2f_nib_b1[1]) | (~s2_i2f_nib_nz_s0[1] & s2_i2f_nib_b1[0]))))),
			(s2_i2f_nib_nz_s0[3] & s2_i2f_nib_b0[3]) | (~s2_i2f_nib_nz_s0[3] & ((s2_i2f_nib_nz_s0[2] & s2_i2f_nib_b0[2]) | (~s2_i2f_nib_nz_s0[2] & ((s2_i2f_nib_nz_s0[1] & s2_i2f_nib_b0[1]) | (~s2_i2f_nib_nz_s0[1] & s2_i2f_nib_b0[0])))))
		};
		wire       i2f_hi_s1 = |s2_i2f_nib_nz_s1[7:4];
		wire [1:0] i2f_amt_hi_s1 = ~{
			(s2_i2f_nib_nz_s1[7] & s2_i2f_nib_b1_b[7]) | (~s2_i2f_nib_nz_s1[7] & ((s2_i2f_nib_nz_s1[6] & s2_i2f_nib_b1_b[6]) | (~s2_i2f_nib_nz_s1[6] & ((s2_i2f_nib_nz_s1[5] & s2_i2f_nib_b1_b[5]) | (~s2_i2f_nib_nz_s1[5] & s2_i2f_nib_b1_b[4]))))),
			(s2_i2f_nib_nz_s1[7] & s2_i2f_nib_b0_b[7]) | (~s2_i2f_nib_nz_s1[7] & ((s2_i2f_nib_nz_s1[6] & s2_i2f_nib_b0_b[6]) | (~s2_i2f_nib_nz_s1[6] & ((s2_i2f_nib_nz_s1[5] & s2_i2f_nib_b0_b[5]) | (~s2_i2f_nib_nz_s1[5] & s2_i2f_nib_b0_b[4])))))
		};
		wire [1:0] i2f_amt_lo_s1 = ~{
			(s2_i2f_nib_nz_s1[3] & s2_i2f_nib_b1_b[3]) | (~s2_i2f_nib_nz_s1[3] & ((s2_i2f_nib_nz_s1[2] & s2_i2f_nib_b1_b[2]) | (~s2_i2f_nib_nz_s1[2] & ((s2_i2f_nib_nz_s1[1] & s2_i2f_nib_b1_b[1]) | (~s2_i2f_nib_nz_s1[1] & s2_i2f_nib_b1_b[0]))))),
			(s2_i2f_nib_nz_s1[3] & s2_i2f_nib_b0_b[3]) | (~s2_i2f_nib_nz_s1[3] & ((s2_i2f_nib_nz_s1[2] & s2_i2f_nib_b0_b[2]) | (~s2_i2f_nib_nz_s1[2] & ((s2_i2f_nib_nz_s1[1] & s2_i2f_nib_b0_b[1]) | (~s2_i2f_nib_nz_s1[1] & s2_i2f_nib_b0_b[0])))))
		};

		for (gi2f = 0; gi2f < 32; gi2f = gi2f + 1) begin : g_i2f_sh2
			wire [1:0] amt_hi = (gi2f >= 16) ? i2f_amt_hi_s1 : i2f_amt_hi_s0;
			wire [1:0] amt_lo = (gi2f >= 16) ? i2f_amt_lo_s1 : i2f_amt_lo_s0;
			assign s2_w_i2f_hi_w[gi2f] = amt_hi[1] ?
				(amt_hi[0] ? i2f_sh_hi_p[gi2f]     : i2f_sh_hi_p[gi2f + 1]) :
				(amt_hi[0] ? i2f_sh_hi_p[gi2f + 2] : i2f_sh_hi_p[gi2f + 3]);
			assign s2_w_i2f_lo_w[gi2f] = amt_lo[1] ?
				(amt_lo[0] ? i2f_sh_lo_p[gi2f]     : i2f_sh_lo_p[gi2f + 1]) :
				(amt_lo[0] ? i2f_sh_lo_p[gi2f + 2] : i2f_sh_lo_p[gi2f + 3]);
		end
		wire [4:0] s2_i2f_sel_hi_v = {
			s2_is_i2f_w[4] &  i2f_hi_s1,
			s2_is_i2f_w[3] &  i2f_hi_s1,
			s2_is_i2f_w[2] &  i2f_hi_s1,
			s2_is_i2f_w[1] &  i2f_hi_s0,
			s2_is_i2f_w[0] &  i2f_hi_s0
		};
		wire [4:0] s2_i2f_sel_lo_v = {
			s2_is_i2f_w[4] & ~i2f_hi_s1,
			s2_is_i2f_w[3] & ~i2f_hi_s1,
			s2_is_i2f_w[2] & ~i2f_hi_s1,
			s2_is_i2f_w[1] & ~i2f_hi_s0,
			s2_is_i2f_w[0] & ~i2f_hi_s0
		};
		wire [4:0] s2_rn_sel_v = ~s2_is_i2f_w;

		/* rint 25-bit speculative intra-nibble shift + direct 1-hot winner mux, hi/lo byte FF-isolated */
		wire [5:0] rn_nib_nz, rn_nib_b1, rn_nib_b0;
		wire [55:0] rn_in56_hi  = {s2_n_hi,   31'd0};
		wire [55:0] rn_in56_hib = {s2_n_hi_b, 31'd0};
		wire [55:0] rn_in56_lo  = {s2_n_lo,   31'd0};
		wire [55:0] rn_in56_lob = {s2_n_lo_b, 31'd0};
		wire [15:0] rn_win_hi [0:5];
		wire [15:0] rn_win_lo [0:5];
		wire [7:0]  rn_nib_msk [0:5];
		wire [5:0]  rn_c3_nib;
		genvar g_rn_n;
		for (g_rn_n = 0; g_rn_n < 6; g_rn_n = g_rn_n + 1) begin : g_rn_nib
			wire [3:0] rnb_ctl = s2_n[g_rn_n*4 +: 4];
			wire [3:0] rnb_hi  = s2_n_hi[g_rn_n*4 +: 4];
			wire [3:0] rnb_hib = s2_n_hi_b[g_rn_n*4 +: 4];
			wire [3:0] rnb_lo  = s2_n_lo[g_rn_n*4 +: 4];
			wire [3:0] rnb_lob = s2_n_lo_b[g_rn_n*4 +: 4];
			wire [3:0] loh_ctl = {rnb_ctl[3], !rnb_ctl[3] & rnb_ctl[2], !rnb_ctl[3] & !rnb_ctl[2] & rnb_ctl[1], !rnb_ctl[3] & !rnb_ctl[2] & !rnb_ctl[1] & rnb_ctl[0]};
			wire [3:0] loh_hi  = {rnb_hi[3],  !rnb_hi[3]  & rnb_hi[2],  !rnb_hi[3]  & !rnb_hi[2]  & rnb_hi[1],  !rnb_hi[3]  & !rnb_hi[2]  & !rnb_hi[1]  & rnb_hi[0]};
			wire [3:0] loh_hib = {rnb_hib[3], !rnb_hib[3] & rnb_hib[2], !rnb_hib[3] & !rnb_hib[2] & rnb_hib[1], !rnb_hib[3] & !rnb_hib[2] & !rnb_hib[1] & rnb_hib[0]};
			wire [3:0] loh_lo  = {rnb_lo[3],  !rnb_lo[3]  & rnb_lo[2],  !rnb_lo[3]  & !rnb_lo[2]  & rnb_lo[1],  !rnb_lo[3]  & !rnb_lo[2]  & !rnb_lo[1]  & rnb_lo[0]};
			wire [3:0] loh_lob = {rnb_lob[3], !rnb_lob[3] & rnb_lob[2], !rnb_lob[3] & !rnb_lob[2] & rnb_lob[1], !rnb_lob[3] & !rnb_lob[2] & !rnb_lob[1] & rnb_lob[0]};
			assign rn_nib_nz[g_rn_n] = |rnb_ctl;
			assign rn_nib_b1[g_rn_n] = rnb_ctl[3] | rnb_ctl[2];
			assign rn_nib_b0[g_rn_n] = rnb_ctl[3] | (~rnb_ctl[2] & rnb_ctl[1]);
			wire [7:0] m_n3 = ((g_rn_n & 1) != 0) ? s2_off_msk_o3 : s2_off_msk_e3;
			wire [7:0] m_n2 = ((g_rn_n & 1) != 0) ? s2_off_msk_o2 : s2_off_msk_e2;
			wire [7:0] m_n1 = ((g_rn_n & 1) != 0) ? s2_off_msk_o1 : s2_off_msk_e1;
			wire [7:0] m_n0 = ((g_rn_n & 1) != 0) ? s2_off_msk_o0 : s2_off_msk_e0;
			assign rn_nib_msk[g_rn_n] =
				({8{loh_ctl[3]}} & m_n3) | ({8{loh_ctl[2]}} & m_n2) |
				({8{loh_ctl[1]}} & m_n1) | ({8{loh_ctl[0]}} & m_n0);
			wire [3:0] c3_v = ((g_rn_n & 1) != 0) ? s2_c3_m[7:4] : s2_c3_m[3:0];
			assign rn_c3_nib[g_rn_n] = |(loh_ctl & c3_v);

			assign rn_win_hi[g_rn_n][15:8] =
				({8{loh_hi[3]}}  & rn_in56_hi[g_rn_n*4 + 27 +: 8]) |
				({8{loh_hi[2]}}  & rn_in56_hi[g_rn_n*4 + 26 +: 8]) |
				({8{loh_hi[1]}}  & rn_in56_hi[g_rn_n*4 + 25 +: 8]) |
				({8{loh_hi[0]}}  & rn_in56_hi[g_rn_n*4 + 24 +: 8]);
			assign rn_win_hi[g_rn_n][7:0] =
				({8{loh_hib[3]}} & rn_in56_hib[g_rn_n*4 + 19 +: 8]) |
				({8{loh_hib[2]}} & rn_in56_hib[g_rn_n*4 + 18 +: 8]) |
				({8{loh_hib[1]}} & rn_in56_hib[g_rn_n*4 + 17 +: 8]) |
				({8{loh_hib[0]}} & rn_in56_hib[g_rn_n*4 + 16 +: 8]);
			assign rn_win_lo[g_rn_n][15:8] =
				({8{loh_lo[3]}}  & rn_in56_lo[g_rn_n*4 + 11 +: 8]) |
				({8{loh_lo[2]}}  & rn_in56_lo[g_rn_n*4 + 10 +: 8]) |
				({8{loh_lo[1]}}  & rn_in56_lo[g_rn_n*4 + 9  +: 8]) |
				({8{loh_lo[0]}}  & rn_in56_lo[g_rn_n*4 + 8  +: 8]);
			assign rn_win_lo[g_rn_n][7:0] =
				({8{loh_lob[3]}} & rn_in56_lob[g_rn_n*4 + 3 +: 8]) |
				({8{loh_lob[2]}} & rn_in56_lob[g_rn_n*4 + 2 +: 8]) |
				({8{loh_lob[1]}} & rn_in56_lob[g_rn_n*4 + 1 +: 8]) |
				({8{loh_lob[0]}} & rn_in56_lob[g_rn_n*4 + 0 +: 8]);
		end
		wire unused_s2_n24w6 = s2_n24_w6 ^ (^s2_n_hi_b[24:24]) ^ (^s2_n_lo_b[24:24]);
		wire [15:0] rn_win_6_lo = rn_in56_lo[24 +: 16];
		wire rn_g54 = rn_nib_nz[5] | rn_nib_nz[4];
		wire rn_g32 = rn_nib_nz[3] | rn_nib_nz[2];
		wire [6:0] rn_win_oh = {
			s2_n24_oh,
			!s2_n24_oh & rn_nib_nz[5],
			!s2_n24_oh & !rn_nib_nz[5] & rn_nib_nz[4],
			!s2_n24_oh & !rn_g54 & rn_nib_nz[3],
			!s2_n24_oh & !rn_g54 & !rn_nib_nz[3] & rn_nib_nz[2],
			!s2_n24_oh & !rn_g54 & !rn_g32 & rn_nib_nz[1],
			!s2_n24_oh & !rn_g54 & !rn_g32 & !rn_nib_nz[1] & rn_nib_nz[0]
		};
		wire [5:0] rn_hi_nz = {|s2_n_hi_ctl[23:20], |s2_n_hi_ctl[19:16], |s2_n_hi_ctl[15:12], |s2_n_hi_ctl[11:8], |s2_n_hi_ctl[7:4], |s2_n_hi_ctl[3:0]};
		wire rn_hi_g54 = rn_hi_nz[5] | rn_hi_nz[4];
		wire rn_hi_g32 = rn_hi_nz[3] | rn_hi_nz[2];
		wire [5:0] rn_win_oh_hi = {
			!s2_n_hi_ctl2[24] & rn_hi_nz[5],
			!s2_n_hi_ctl2[24] & !rn_hi_nz[5] & rn_hi_nz[4],
			!s2_n_hi_ctl2[24] & !rn_hi_g54 & rn_hi_nz[3],
			!s2_n_hi_ctl2[24] & !rn_hi_g54 & !rn_hi_nz[3] & rn_hi_nz[2],
			!s2_n_hi_ctl2[24] & !rn_hi_g54 & !rn_hi_g32 & rn_hi_nz[1],
			!s2_n_hi_ctl2[24] & !rn_hi_g54 & !rn_hi_g32 & !rn_hi_nz[1] & rn_hi_nz[0]
		};
		wire unused_s2_nhc2 = ^s2_n_hi_ctl[24] ^ (^s2_n_hi_ctl2[23:0]);
		wire [5:0] rn_lo_nz = {|s2_n_lo[23:20], |s2_n_lo[19:16], |s2_n_lo[15:12], |s2_n_lo[11:8], |s2_n_lo[7:4], |s2_n_lo[3:0]};
		wire rn_lo_g54 = rn_lo_nz[5] | rn_lo_nz[4];
		wire rn_lo_g32 = rn_lo_nz[3] | rn_lo_nz[2];
		wire [6:0] rn_win_oh_lo = {
			s2_n_lo[24],
			!s2_n_lo[24] & rn_lo_nz[5],
			!s2_n_lo[24] & !rn_lo_nz[5] & rn_lo_nz[4],
			!s2_n_lo[24] & !rn_lo_g54 & rn_lo_nz[3],
			!s2_n_lo[24] & !rn_lo_g54 & !rn_lo_nz[3] & rn_lo_nz[2],
			!s2_n_lo[24] & !rn_lo_g54 & !rn_lo_g32 & rn_lo_nz[1],
			!s2_n_lo[24] & !rn_lo_g54 & !rn_lo_g32 & !rn_lo_nz[1] & rn_lo_nz[0]
		};
		wire s2_rint_nz = s2_n24_oh_ctl | (|rn_nib_nz);
`ifdef SYNTH_KINTEX_ULTRASCALE
		wire ku_msb_g54 = rn_nib_nz[5] | rn_nib_nz[4];
		wire ku_msb_g32 = rn_nib_nz[3] | rn_nib_nz[2];
		wire ku_p54_b1  = rn_nib_nz[5] ? rn_nib_b1[5] : rn_nib_b1[4];
		wire ku_p32_b1  = rn_nib_nz[3] ? rn_nib_b1[3] : rn_nib_b1[2];
		wire ku_p10_b1  = rn_nib_nz[1] ? rn_nib_b1[1] : rn_nib_b1[0];
		wire ku_p54_b0  = rn_nib_nz[5] ? rn_nib_b0[5] : rn_nib_b0[4];
		wire ku_p32_b0  = rn_nib_nz[3] ? rn_nib_b0[3] : rn_nib_b0[2];
		wire ku_p10_b0  = rn_nib_nz[1] ? rn_nib_b0[1] : rn_nib_b0[0];
		wire [4:0] s2_rint_msb = {
			s2_n24_oh_ctl | ku_msb_g54,
			!s2_n24_oh_ctl & !ku_msb_g54 & ku_msb_g32,
			!s2_n24_oh_ctl & (rn_nib_nz[5] | (!rn_nib_nz[4] & (rn_nib_nz[3] | (!rn_nib_nz[2] & rn_nib_nz[1])))),
			!s2_n24_oh_ctl & (ku_msb_g54 ? ku_p54_b1 : ku_msb_g32 ? ku_p32_b1 : ku_p10_b1),
			!s2_n24_oh_ctl & (ku_msb_g54 ? ku_p54_b0 : ku_msb_g32 ? ku_p32_b0 : ku_p10_b0)
		};
`else
		wire [4:0] s2_rint_msb = {
			s2_n24_oh_ctl | rn_win_oh[5] | rn_win_oh[4],
			s2_n24_oh_ctl | rn_win_oh[3] | rn_win_oh[2],
			rn_win_oh[5] | rn_win_oh[3] | rn_win_oh[1],
			|(rn_win_oh[5:0] & rn_nib_b1),
			|(rn_win_oh[5:0] & rn_nib_b0)
		};
`endif
		wire [15:0] rn_hp54 = rn_hi_nz[5] ? rn_win_hi[5] : rn_win_hi[4];
		wire [15:0] rn_hp32 = rn_hi_nz[3] ? rn_win_hi[3] : rn_win_hi[2];
		wire [15:0] rn_hp10 = rn_hi_nz[1] ? rn_win_hi[1] : rn_win_hi[0];
		wire [15:0] rn_h_lo = rn_hi_g32   ? rn_hp32      : rn_hp10;
		wire [15:0] rn_h_w  = rn_hi_g54   ? rn_hp54      : rn_h_lo;
		wire [15:0] s2_w_rint_hi = {
			s2_n24_hi_a ? {1'b1, s2_n_hi[23:17]} : rn_h_w[15:8],
			s2_n24_hi_b ? s2_n_hi[16:9]          : rn_h_w[7:0]
		};
		wire        unused_s2_whi = ^rn_win_oh_hi;
		wire [15:0] s2_w_rint_lo =
			({16{rn_win_oh_lo[6]}} & rn_win_6_lo) |
			({16{rn_win_oh_lo[5]}} & rn_win_lo[5]) |
			({16{rn_win_oh_lo[4]}} & rn_win_lo[4]) |
			({16{rn_win_oh_lo[3]}} & rn_win_lo[3]) |
			({16{rn_win_oh_lo[2]}} & rn_win_lo[2]) |
			({16{rn_win_oh_lo[1]}} & rn_win_lo[1]) |
			({16{rn_win_oh_lo[0]}} & rn_win_lo[0]);
		wire [31:0] s2_w_rint = {s2_w_rint_hi, s2_w_rint_lo};

		wire s2_nz = s2_is_i2f ? s2_i2f_nz : s2_rint_nz;

		/* Exponent = 127 + msb: 2-level binary pair tree for both i2f and rint (<= 11 cmos3) */
		wire carry_unused2_e = 1'b0, carry_unused2_er = 1'b0;
		wire [4:0] i2f_e5 [0:7];
		genvar g_ei2;
		for (g_ei2 = 0; g_ei2 < 8; g_ei2 = g_ei2 + 1) begin : g_ei2f
			localparam [2:0] GE3 = g_ei2;
			wire b1 = s2_i2f_nib_b1[g_ei2];
			wire b0 = s2_i2f_nib_b0[g_ei2];
			wire [4:0] e_hi = (g_ei2 == 0) ? 5'd0 : {GE3 - 3'd1, 2'b11};
			wire [4:0] e_lo = {GE3, (b1 ? (b0 ? 2'b10 : 2'b01) : 2'b00)};
			assign i2f_e5[g_ei2] = (b1 || b0) ? e_lo : e_hi;
		end
		wire [4:0] i2f_e5_p0 = i2f_nib_nz[1] ? i2f_e5[1] : i2f_e5[0];
		wire [4:0] i2f_e5_p1 = i2f_nib_nz[3] ? i2f_e5[3] : i2f_e5[2];
		wire [4:0] i2f_e5_p2 = i2f_nib_nz[5] ? i2f_e5[5] : i2f_e5[4];
		wire [4:0] i2f_e5_p3 = i2f_nib_nz[7] ? i2f_e5[7] : i2f_e5[6];
		wire       i2f_nz_p1 = i2f_nib_nz[3] | i2f_nib_nz[2];
		wire       i2f_nz_p3 = i2f_nib_nz[7] | i2f_nib_nz[6];
		wire [4:0] i2f_e5_lo = i2f_nz_p1 ? i2f_e5_p1 : i2f_e5_p0;
		wire [4:0] i2f_e5_hi = i2f_nz_p3 ? i2f_e5_p3 : i2f_e5_p2;
		wire [4:0] i2f_e5_w  = i2f_hi_nz ? i2f_e5_hi : i2f_e5_lo;
		wire       s2_i2f_is127 = !i2f_hi_nz && !(|i2f_nib_nz[3:1]) && !s2_i2f_nib_b1[0] && !s2_i2f_nib_b0[0];

		wire [4:0] rn_e5 [0:5];
		wire [7:0] rn_erint_n [0:5];
		genvar g_ern;
		for (g_ern = 0; g_ern < 6; g_ern = g_ern + 1) begin : g_erint
			localparam [2:0] G_ERN3 = g_ern;
			wire [3:0] erb = s2_n[g_ern*4 +: 4];
			wire er_b3 = erb[3];
			wire er_b2 = !erb[3] && erb[2];
			wire er_b1 = !erb[3] && !erb[2] && erb[1];
			wire [4:0] er_hi_5 = (g_ern == 0) ? 5'd0 : {G_ERN3 - 3'd1, 2'b11};
			wire [4:0] er_lo_5 = {G_ERN3, {er_b3, er_b2}};
			assign rn_e5[g_ern] = (er_b3 || er_b2 || er_b1) ? er_lo_5 : er_hi_5;
			assign rn_erint_n[g_ern] = (g_ern == 0 && !er_b3 && !er_b2 && !er_b1) ? 8'd127 : {1'b1, 2'b00, rn_e5[g_ern]};
		end
		wire [4:0] rn_e5_p0 = rn_nib_nz[1] ? rn_e5[1] : rn_e5[0];
		wire [4:0] rn_e5_p1 = rn_nib_nz[3] ? rn_e5[3] : rn_e5[2];
		wire [4:0] rn_e5_p2 = rn_nib_nz[5] ? rn_e5[5] : rn_e5[4];
		wire [4:0] rn_e5_lo = rn_g32 ? rn_e5_p1 : rn_e5_p0;
		wire [4:0] rn_e5_w  = s2_n24_oh_e ? 5'd23 : (rn_g54 ? rn_e5_p2 : rn_e5_lo);
		wire       rn_is127 = !s2_n24_oh_e && !rn_g54 && !rn_g32 && !rn_nib_nz[1] && !s2_n[3] && !s2_n[2] && !s2_n[1];
		wire [7:0] s2_e_rint_z =
			({8{s2_n24_oh_e}}   & 8'd151) |
			({8{rn_win_oh[5]}} & rn_erint_n[5]) |
			({8{rn_win_oh[4]}} & rn_erint_n[4]) |
			({8{rn_win_oh[3]}} & rn_erint_n[3]) |
			({8{rn_win_oh[2]}} & rn_erint_n[2]) |
			({8{rn_win_oh[1]}} & rn_erint_n[1]) |
			({8{rn_win_oh[0]}} & rn_erint_n[0]);
		wire [4:0] s2_e5_sel   = s2_is_i2f_e ? i2f_e5_w     : rn_e5_w;
		wire       s2_e127_sel = s2_is_i2f_e ? s2_i2f_is127 : rn_is127;
		wire [7:0] s2_e_rint   = rn_is127 ? 8'd127 : {1'b1, 2'd0, rn_e5_w};
		wire [11:0] s2_e       = {4'd0, !s2_e127_sel, {2{s2_e127_sel}}, s2_e5_sel | {5{s2_e127_sel}}};
		wire unused_s2_erz = ^s2_e_rint_z;
		wire [31:0] s2_w      = {
			({7{s2_i2f_sel_hi_v[4]}} & s2_w_i2f_hi_w[31:25]) | ({7{s2_i2f_sel_lo_v[4]}} & s2_w_i2f_lo_w[31:25]) | ({7{s2_rn_sel_v[4]}} & s2_w_rint[31:25]),
			({7{s2_i2f_sel_hi_v[3]}} & s2_w_i2f_hi_w[24:18]) | ({7{s2_i2f_sel_lo_v[3]}} & s2_w_i2f_lo_w[24:18]) | ({7{s2_rn_sel_v[3]}} & s2_w_rint[24:18]),
			({6{s2_i2f_sel_hi_v[2]}} & s2_w_i2f_hi_w[17:12]) | ({6{s2_i2f_sel_lo_v[2]}} & s2_w_i2f_lo_w[17:12]) | ({6{s2_rn_sel_v[2]}} & s2_w_rint[17:12]),
			({6{s2_i2f_sel_hi_v[1]}} & s2_w_i2f_hi_w[11:6])  | ({6{s2_i2f_sel_lo_v[1]}} & s2_w_i2f_lo_w[11:6])  | ({6{s2_rn_sel_v[1]}} & s2_w_rint[11:6]),
			({6{s2_i2f_sel_hi_v[0]}} & s2_w_i2f_hi_w[5:0])   | ({6{s2_i2f_sel_lo_v[0]}} & s2_w_i2f_lo_w[5:0])   | ({6{s2_rn_sel_v[0]}} & s2_w_rint[5:0])
		};

		wire [31:0] s2_xf_f2i = {
			s2_a[31],
			s2_fl_exp0_f2i_v[3] ? 7'd0 : s2_a[30:24],
			s2_fl_exp0_f2i_v[2] ? 8'd0 : s2_a[23:16],
			s2_fl_exp0_f2i_v[1] ? 8'd0 : s2_a[15:8],
			s2_fl_exp0_f2i_v[0] ? 8'd0 : s2_a[7:0]
		};
		wire [31:0] s3_ri;
		am_fp_f2i #(.LAT(1)) u_f2i2 (
			.clk(clk),
			.rst_n(rst_n),
			.en(en),
			.x(s2_xf_f2i),
			.n(s2_n_f2i),
			.uns(s2_op_b == OP_FCVTWUS),
			.r(s3_ri)
		);

		wire s2_fl_nan = s2_fl_nan_r;
		wire s2_fl_pass = s2_fl_pass_r;

		/* Fast Stage 2 FMA operand & special-case formation from Stage 1 pre-decodes (<= 7 cmos3) */
		wire [31:0] s2_fx = {s2_a[31] ^ s2_fx_neg, s2_a[30:0]};
		wire [31:0] s2_fy = s2_fy_b ? s2_b : 32'h3F800000;
		wire [31:0] s2_fz_src = {
			s2_fz_c_v[4] ? s2_c[31:25] : s2_b[31:25],
			s2_fz_c_v[3] ? s2_c[24:18] : s2_b[24:18],
			s2_fz_c_v[2] ? s2_c[17:12] : s2_b[17:12],
			s2_fz_c_v[1] ? s2_c[11:6]  : s2_b[11:6],
			s2_fz_c_v[0] ? s2_c[5:0]   : s2_b[5:0]
		};
		wire [31:0] s2_fz = {
			s2_fz_z_v[3] ? 8'd0 : {s2_fz_src[31] ^ s2_fz_neg, s2_fz_src[30:24]},
			s2_fz_z_v[2] ? 8'd0 : s2_fz_src[23:16],
			s2_fz_z_v[1] ? 8'd0 : s2_fz_src[15:8],
			s2_fz_z_v[0] ? 8'd0 : s2_fz_src[7:0]
		};
		wire [2:0]  s2_rr = s2_rr_z ? 3'd0 : s2_rm;
		wire        s2_noc = s2_noc_r;

		wire [31:0] s2_fma_a = s2_a_exp0 ? {s2_fx[31], 31'd0} : s2_fx;
		wire [31:0] s2_fma_b = (s2_fy_b && s2_b_exp0) ? {s2_fy[31], 31'd0} : s2_fy;
		wire        s2_fz_exp0 = s2_fz_z ? 1'b1 : s2_fz_c ? s2_c_exp0 : s2_b_exp0;
		wire [31:0] s2_fma_c = s2_fz_exp0 ? {s2_fz[31], 31'd0} : s2_fz;

		wire s2_fma_nan_a = s2_a_nan;
		wire s2_fma_nan_b = s2_fy_b && s2_b_nan;
		wire s2_fma_nan_c = !s2_noc && (s2_fz_z ? 1'b0 : s2_fz_c ? s2_c_nan : s2_b_nan);
		wire s2_fma_inf_a = s2_a_inf;
		wire s2_fma_inf_b = s2_fy_b && s2_b_inf;
		wire s2_fma_inf_c = !s2_noc && (s2_fz_z ? 1'b0 : s2_fz_c ? s2_c_inf : s2_b_inf);
		wire s2_fma_za    = s2_a_exp0;
		wire s2_fma_zb    = s2_fy_b && s2_b_exp0;
		wire s2_fma_zc_s  = s2_noc || s2_fz_exp0;
		wire s2_fma_sp_w  = s2_fx[31] ^ s2_fy[31];
		wire s2_fma_sc_w  = s2_fz[31];
		wire s2_fma_spec_nan_w    = s2_fma_nan_a || s2_fma_nan_b || s2_fma_nan_c || (s2_fma_inf_a && s2_fma_zb) || (s2_fma_inf_b && s2_fma_za) || (s2_is_fract_ctl && s2_fma_inf_a) || ((s2_fma_inf_a || s2_fma_inf_b) && s2_fma_inf_c && (s2_fma_sp_w != s2_fma_sc_w));
		wire s2_fma_spec_inf_ab_w = (s2_fma_inf_a || s2_fma_inf_b) && !s2_fma_spec_nan_w;
		wire s2_fma_spec_inf_c_w  = s2_fma_inf_c && !s2_fma_spec_nan_w && !s2_fma_spec_inf_ab_w;
		wire s2_fma_spec_zero_w   = (s2_fma_za || s2_fma_zb) && !s2_fma_spec_nan_w && !s2_fma_spec_inf_ab_w && !s2_fma_spec_inf_c_w;
		wire s2_fma_spec_hit_w    = s2_fma_nan_a || s2_fma_nan_b || s2_fma_nan_c || s2_fma_inf_a || s2_fma_inf_b || s2_fma_inf_c || s2_fma_za || s2_fma_zb;

		wire [11:0] s2_fma_k, s2_fma_kadj, s2_fma_kp2;
		wire [2:0]  s2_fma_sub_carry_unused;
		am_sub #(.W(12)) u_fma2_k    (.a(s2_fma_c150), .b(s2_fma_ab), .bi(1'b0), .d(s2_fma_k),    .bo(s2_fma_sub_carry_unused[0]));
		am_sub #(.W(12)) u_fma2_kadj (.a(s2_fma_c101), .b(s2_fma_ab), .bi(1'b0), .d(s2_fma_kadj), .bo(s2_fma_sub_carry_unused[1]));
		am_sub #(.W(12)) u_fma2_kp2  (.a(s2_fma_c152), .b(s2_fma_ab), .bi(1'b0), .d(s2_fma_kp2),  .bo(s2_fma_sub_carry_unused[2]));

		/* Balanced Stage 2 f_minmax / f_cmp combine (4x16-bit FF-isolated banks keep FO <= 16) */
		wire s2_cmp_un0 = s2_cmp_na || s2_cmp_nb;
		wire s2_mag_eq0 = &s2_eq_b;
		wire s2_mag_lt0 = s2_lt_b[3] | (s2_eq_b[3] & s2_lt_b[2]) | (s2_eq_b[3] & s2_eq_b[2] & s2_lt_b[1]) | (s2_eq_b[3] & s2_eq_b[2] & s2_eq_b[1] & s2_lt_b[0]);
		wire s2_a_lt_b0 = (s2_as && !s2_bs) || (!s2_as && !s2_bs && s2_mag_lt0) || (s2_as && s2_bs && !s2_mag_lt0 && !s2_mag_eq0);
		wire s2_b_lt_a0 = (s2_bs && !s2_as) || (!s2_bs && !s2_as && !s2_mag_lt0 && !s2_mag_eq0) || (s2_bs && s2_as && s2_mag_lt0);
		wire s2_cmp_both_n0 = s2_cmp_na && s2_cmp_nb;
		wire s2_fmin_use_b0 = !s2_cmp_both_n0 && (s2_cmp_na || (!s2_cmp_nb && s2_b_lt_a0));
		wire s2_fmin_use_a0 = !s2_cmp_both_n0 && !s2_fmin_use_b0;
		wire s2_fc_eq = ((s2_as == s2_bs) && s2_mag_eq0) || (s2_az && s2_bz);
		wire s2_fc_lt = !s2_fc_eq && s2_a_lt_b0;
		wire [3:0] s2_fcmp_w = {s2_cmp_un0 || !s2_fc_eq, !s2_cmp_un0 && (s2_fc_lt || s2_fc_eq), !s2_cmp_un0 && s2_fc_lt, !s2_cmp_un0 && s2_fc_eq};

		wire s2_mag_eq1 = &s2_eq_b1;
		wire s2_mag_lt1 = s2_lt_b1[3] | (s2_eq_b1[3] & s2_lt_b1[2]) | (s2_eq_b1[3] & s2_eq_b1[2] & s2_lt_b1[1]) | (s2_eq_b1[3] & s2_eq_b1[2] & s2_eq_b1[1] & s2_lt_b1[0]);
		wire s2_b_lt_a1 = (s2_bs1 && !s2_as1) || (!s2_bs1 && !s2_as1 && !s2_mag_lt1 && !s2_mag_eq1) || (s2_bs1 && s2_as1 && s2_mag_lt1);
		wire s2_cmp_both_n1 = s2_cmp_na1 && s2_cmp_nb1;
		wire s2_fmin_use_b1 = !s2_cmp_both_n1 && (s2_cmp_na1 || (!s2_cmp_nb1 && s2_b_lt_a1));
		wire s2_fmin_use_a1 = !s2_cmp_both_n1 && !s2_fmin_use_b1;
		wire unused_s2_az1 = s2_az1 ^ s2_bz1;

		wire s2_mag_eq2 = &s2_eq_b2;
		wire s2_mag_lt2 = s2_lt_b2[3] | (s2_eq_b2[3] & s2_lt_b2[2]) | (s2_eq_b2[3] & s2_eq_b2[2] & s2_lt_b2[1]) | (s2_eq_b2[3] & s2_eq_b2[2] & s2_eq_b2[1] & s2_lt_b2[0]);
		wire s2_a_lt_b2 = (s2_as2 && !s2_bs2) || (!s2_as2 && !s2_bs2 && s2_mag_lt2) || (s2_as2 && s2_bs2 && !s2_mag_lt2 && !s2_mag_eq2);
		wire s2_cmp_both_n2 = s2_cmp_na2 && s2_cmp_nb2;
		wire s2_fmax_use_b2 = !s2_cmp_both_n2 && (s2_cmp_na2 || (!s2_cmp_nb2 && s2_a_lt_b2));
		wire s2_fmax_use_a2 = !s2_cmp_both_n2 && !s2_fmax_use_b2;
		wire unused_s2_az2 = s2_az2 ^ s2_bz2;

		wire s2_mag_eq3 = &s2_eq_b3;
		wire s2_mag_lt3 = s2_lt_b3[3] | (s2_eq_b3[3] & s2_lt_b3[2]) | (s2_eq_b3[3] & s2_eq_b3[2] & s2_lt_b3[1]) | (s2_eq_b3[3] & s2_eq_b3[2] & s2_eq_b3[1] & s2_lt_b3[0]);
		wire s2_a_lt_b3 = (s2_as3 && !s2_bs3) || (!s2_as3 && !s2_bs3 && s2_mag_lt3) || (s2_as3 && s2_bs3 && !s2_mag_lt3 && !s2_mag_eq3);
		wire s2_cmp_both_n3 = s2_cmp_na3 && s2_cmp_nb3;
		wire s2_fmax_use_b3 = !s2_cmp_both_n3 && (s2_cmp_na3 || (!s2_cmp_nb3 && s2_a_lt_b3));
		wire s2_fmax_use_a3 = !s2_cmp_both_n3 && !s2_fmax_use_b3;
		wire unused_s2_az3 = s2_az3 ^ s2_bz3;

		wire [31:0] s2_af_cmp = {
			s2_a[31],
			s2_fl_exp0_cmp_v[3] ? 7'd0 : s2_a[30:24],
			s2_fl_exp0_cmp_v[2] ? 8'd0 : s2_a[23:16],
			s2_fl_exp0_cmp_v[1] ? 8'd0 : s2_a[15:8],
			s2_fl_exp0_cmp_v[0] ? 8'd0 : s2_a[7:0]
		};
		wire [31:0] s2_bf_cmp = {
			s2_b[31],
			s2_bf_exp0_v[2] ? 10'd0 : s2_b[30:21],
			s2_bf_exp0_v[1] ? 10'd0 : s2_b[20:11],
			s2_bf_exp0_v[0] ? 11'd0 : s2_b[10:0]
		};
		wire [31:0] s2_fmin_w = {
			({8{s2_cmp_both_n0}} & 8'h7F) | ({8{s2_fmin_use_b0}} & s2_bf_cmp[31:24]) | ({8{s2_fmin_use_a0}} & s2_af_cmp[31:24]),
			({8{s2_cmp_both_n0}} & 8'hC0) | ({8{s2_fmin_use_b0}} & s2_bf_cmp[23:16]) | ({8{s2_fmin_use_a0}} & s2_af_cmp[23:16]),
			                                ({8{s2_fmin_use_b1}} & s2_bf_cmp[15:8])  | ({8{s2_fmin_use_a1}} & s2_af_cmp[15:8]),
			                                ({8{s2_fmin_use_b1}} & s2_bf_cmp[7:0])   | ({8{s2_fmin_use_a1}} & s2_af_cmp[7:0])
		};
		wire [31:0] s2_fmax_w = {
			({8{s2_cmp_both_n2}} & 8'h7F) | ({8{s2_fmax_use_b2}} & s2_bf_cmp[31:24]) | ({8{s2_fmax_use_a2}} & s2_af_cmp[31:24]),
			({8{s2_cmp_both_n2}} & 8'hC0) | ({8{s2_fmax_use_b2}} & s2_bf_cmp[23:16]) | ({8{s2_fmax_use_a2}} & s2_af_cmp[23:16]),
			                                ({8{s2_fmax_use_b3}} & s2_bf_cmp[15:8])  | ({8{s2_fmax_use_a3}} & s2_af_cmp[15:8]),
			                                ({8{s2_fmax_use_b3}} & s2_bf_cmp[7:0])   | ({8{s2_fmax_use_a3}} & s2_af_cmp[7:0])
		};
		wire s2_af_zc = s2_cmp_na || s2_as;
		wire s2_bf_zc = s2_cmp_nb || s2_bs;
		wire s2_af_oc = !s2_af_zc && (s2_a[30] || ((s2_a[29:23] == 7'h7F) && (|s2_a[22:0])));
		wire s2_bf_oc = !s2_bf_zc && (s2_b[30] || ((s2_b[29:23] == 7'h7F) && (|s2_b[22:0])));
		wire s2_fm_zc_w = s2_cmp_both_n0 || (s2_fmin_use_b0 ? s2_bf_zc : s2_af_zc);
		wire s2_fm_oc_w = !s2_cmp_both_n0 && (s2_fmin_use_b0 ? s2_bf_oc : s2_af_oc);
		wire s2_fx_zc_w = s2_cmp_both_n2 || (s2_fmax_use_b2 ? s2_bf_zc : s2_af_zc);
		wire s2_fx_oc_w = !s2_cmp_both_n2 && (s2_fmax_use_b2 ? s2_bf_oc : s2_af_oc);
		wire        s2_cmp_bit_w =
			((s2_op == OP_FEQ) && s2_fcmp_w[0]) ||
			((s2_op == OP_FLT) && s2_fcmp_w[1]) ||
			((s2_op == OP_FLE) && s2_fcmp_w[2]) ||
			((s2_op == OP_FNE) && s2_fcmp_w[3]);

		/* Fast FRACT c/mc with early override precompute & sliced FF flags (<= 11 cmos3, FO <= 16) */
		wire [31:0] s2_xf_fk = {
			s2_a[31],
			s2_fl_exp0_fk_v[3] ? 7'd0 : s2_a[30:24],
			s2_fl_exp0_fk_v[2] ? 8'd0 : s2_a[23:16],
			s2_fl_exp0_fk_v[1] ? 8'd0 : s2_a[15:8],
			s2_fl_exp0_fk_v[0] ? 8'd0 : s2_a[7:0]
		};
		wire        s2_fract_sgn      = s2_fl_nan_r ? 1'b1 : !s2_s;
		wire [4:0]  s2_fract_ov_nan_v = s2_fl_nan_v & ~s2_fl_exp0_r_v;
		wire [4:0]  s2_fract_ov_pas_v = ~s2_fl_nan_v & ~s2_fl_exp0_r_v & s2_fl_pass_r_v;
		wire [4:0]  s2_fract_use_rn_v = ~s2_fl_exp0_r_v & ~s2_fl_nan_v & ~s2_fl_pass_r_v & {5{s2_rint_nz}};
		wire [31:0] s2_fract_fma_c = {
			s2_fract_use_rn_v[4] ? {s2_fract_sgn, s2_e_rint[7:2]}    : (s2_fract_ov_nan_v[4] ? 7'h7F : s2_fract_ov_pas_v[4] ? {s2_fract_sgn, s2_xf_fk[30:25]} : {s2_fract_sgn, 6'd0}),
			s2_fract_use_rn_v[3] ? {s2_e_rint[1:0], s2_w_rint[30:26]}: (s2_fract_ov_nan_v[3] ? 7'h40 : s2_fract_ov_pas_v[3] ? s2_xf_fk[24:18] : 7'd0),
			s2_fract_use_rn_v[2] ? s2_w_rint[25:20]                  : (s2_fract_ov_nan_v[2] ? 6'd0  : s2_fract_ov_pas_v[2] ? s2_xf_fk[17:12] : 6'd0),
			s2_fract_use_rn_v[1] ? s2_w_rint[19:14]                  : (s2_fract_ov_nan_v[1] ? 6'd0  : s2_fract_ov_pas_v[1] ? s2_xf_fk[11:6]  : 6'd0),
			s2_fract_use_rn_v[0] ? s2_w_rint[13:8]                   : (s2_fract_ov_nan_v[0] ? 6'd0  : s2_fract_ov_pas_v[0] ? s2_xf_fk[5:0]   : 6'd0)
		};
		wire [3:0]  s2_fract_mc_ov_v  = s2_fl_nan_v[3:0] | s2_fl_pass_fk_v;
		wire [23:0] s2_fract_mc = {
			1'b1,
			s2_fract_mc_ov_v[3] ? s2_xf_fk[22:18] : s2_w_rint[30:26],
			s2_fract_mc_ov_v[2] ? s2_xf_fk[17:12] : s2_w_rint[25:20],
			s2_fract_mc_ov_v[1] ? s2_xf_fk[11:6]  : s2_w_rint[19:14],
			s2_fract_mc_ov_v[0] ? s2_xf_fk[5:0]   : s2_w_rint[13:8]
		};

		/* Fast Stage 2 FRACT k/kadj/kp2 2+7 carry-select add + collapsed 1-level def mux (<= 12 cmos3) */
		wire s2_fract_use_msb = !s2_fl_nan_r && !s2_fl_pass_fk && s2_rint_nz;
		wire [1:0] s2_fk_lo, s2_fka_lo, s2_fkp_lo;
		wire [2:0] s2_fk_co;
		wire [6:0] s2_fk_h0, s2_fk_h1, s2_fka_h0, s2_fka_h1, s2_fkp_h0, s2_fkp_h1;
		wire [5:0] s2_fhp_unused;
		am_add #(.W(2)) u_fract2_k    (.a(s2_f_off150[1:0]), .b(s2_rint_msb[1:0]),       .ci(1'b0), .s(s2_fk_lo),  .co(s2_fk_co[0]));
		am_add #(.W(2)) u_fract2_kadj (.a(s2_f_off101[1:0]), .b(s2_rint_msb[1:0]),       .ci(1'b0), .s(s2_fka_lo), .co(s2_fk_co[1]));
		am_add #(.W(2)) u_fract2_kp2  (.a(s2_f_off152[1:0]), .b(s2_rint_msb[1:0]),       .ci(1'b0), .s(s2_fkp_lo), .co(s2_fk_co[2]));
		am_add #(.W(7)) u_f2_kh0      (.a(s2_f_off150[8:2]), .b({4'd0, s2_rint_msb[4:2]}), .ci(1'b0), .s(s2_fk_h0),  .co(s2_fhp_unused[0]));
		am_add #(.W(7)) u_f2_kh1      (.a(s2_f_off150[8:2]), .b({4'd0, s2_rint_msb[4:2]}), .ci(1'b1), .s(s2_fk_h1),  .co(s2_fhp_unused[1]));
		am_add #(.W(7)) u_f2_ah0      (.a(s2_f_off101[8:2]), .b({4'd0, s2_rint_msb[4:2]}), .ci(1'b0), .s(s2_fka_h0), .co(s2_fhp_unused[2]));
		am_add #(.W(7)) u_f2_ah1      (.a(s2_f_off101[8:2]), .b({4'd0, s2_rint_msb[4:2]}), .ci(1'b1), .s(s2_fka_h1), .co(s2_fhp_unused[3]));
		am_add #(.W(7)) u_f2_ph0      (.a(s2_f_off152[8:2]), .b({4'd0, s2_rint_msb[4:2]}), .ci(1'b0), .s(s2_fkp_h0), .co(s2_fhp_unused[4]));
		am_add #(.W(7)) u_f2_ph1      (.a(s2_f_off152[8:2]), .b({4'd0, s2_rint_msb[4:2]}), .ci(1'b1), .s(s2_fkp_h1), .co(s2_fhp_unused[5]));
		wire [6:0]  s2_fk_hi          = s2_fk_co[0] ? s2_fk_h1  : s2_fk_h0;
		wire [6:0]  s2_fka_hi         = s2_fk_co[1] ? s2_fka_h1 : s2_fka_h0;
		wire [6:0]  s2_fkp_hi         = s2_fk_co[2] ? s2_fkp_h1 : s2_fkp_h0;
		wire [11:0] s2_fract_k_add    = {3'd0, s2_fk_hi, s2_fk_lo};
		wire [11:0] s2_fract_kadj_add = {{3{s2_fka_hi[6]}}, s2_fka_hi, s2_fka_lo};
		wire [11:0] s2_fract_kp2_add  = {3'd0, s2_fkp_hi, s2_fkp_lo};
		wire [2:0]  s2_fract_carry_unused = {s2_f_off150[11:9] != 3'd0, s2_f_off101[11:9] != 3'd0, s2_f_off152[11:9] != 3'd0};
		wire        s2_fract_kbig   = !s2_fl_nan_r && !s2_fl_pass_fk && (|(s2_n_t50 & s2_t50_bmask));
		wire        s2_fract_kright = s2_fract_use_msb || s2_fz_kright;

		wire [11:0] s2_def_k = {
			s2_is_fract_k[1]  ? s2_f_z150[11:6] : s2_fma_k[11:6],
			s2_is_fract_k[0]  ? s2_f_z150[5:0]  : s2_fma_k[5:0]
		};
		wire [11:0] s2_def_ka = {
			s2_is_fract_ka[1] ? s2_f_z101[11:6] : s2_fma_kadj[11:6],
			s2_is_fract_ka[0] ? s2_f_z101[5:0]  : s2_fma_kadj[5:0]
		};
		wire [11:0] s2_def_kp = {
			s2_is_fract_kp[1] ? s2_f_z152[11:6] : s2_fma_kp2[11:6],
			s2_is_fract_kp[0] ? s2_f_z152[5:0]  : s2_fma_kp2[5:0]
		};
		wire        s2_use_fadd_k  = s2_is_fract_k[0]  && s2_fract_use_msb;
		wire        s2_use_fadd_ka = s2_is_fract_ka[0] && s2_fract_use_msb;
		wire        s2_use_fadd_kp = s2_is_fract_kp[0] && s2_fract_use_msb;
		wire [11:0] s2_sel_k    = s2_use_fadd_k  ? s2_fract_k_add    : s2_def_k;
		wire [11:0] s2_sel_kadj = s2_use_fadd_ka ? s2_fract_kadj_add : s2_def_ka;
		wire [11:0] s2_sel_kp2  = s2_use_fadd_kp ? s2_fract_kp2_add  : s2_def_kp;
		/* Fast barrel-rotated 8-bit suffix sticky mask in Stage 2 (<= 11 cmos3) */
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
		wire [7:0] s2_msk_def  = f_st_msk8(s2_def_kp[2:0]);
`ifdef SYNTH_KINTEX_ULTRASCALE
		wire [7:0] ku_msk_54   = rn_nib_nz[5] ? rn_nib_msk[5] : rn_nib_msk[4];
		wire [7:0] ku_msk_32   = rn_nib_nz[3] ? rn_nib_msk[3] : rn_nib_msk[2];
		wire [7:0] ku_msk_10   = rn_nib_nz[1] ? rn_nib_msk[1] : rn_nib_msk[0];
		wire [7:0] ku_msk_lo   = ku_msb_g32 ? ku_msk_32 : ku_msk_10;
		wire [7:0] s2_msk_fadd = s2_n24_oh_m ? s2_off_msk_e0 : (ku_msb_g54 ? ku_msk_54 : ku_msk_lo);
`else
		wire [7:0] s2_msk_fadd =
			({8{s2_n24_oh_m}}  & s2_off_msk_e0) |
			({8{rn_win_oh[5]}} & rn_nib_msk[5]) |
			({8{rn_win_oh[4]}} & rn_nib_msk[4]) |
			({8{rn_win_oh[3]}} & rn_nib_msk[3]) |
			({8{rn_win_oh[2]}} & rn_nib_msk[2]) |
			({8{rn_win_oh[1]}} & rn_nib_msk[1]) |
			({8{rn_win_oh[0]}} & rn_nib_msk[0]);
`endif
		wire [7:0] s2_st_msk8_w = s2_use_fadd_kp ? s2_msk_fadd : s2_msk_def;
		wire signed [11:0] s2_fma_ks = s2_fma_k;
		wire s2_fma_kbig_w   = s2_is_fract_ctl ? s2_fract_kbig   : (s2_fma_ks > 12'sd49);
		wire s2_fma_kright_w = s2_is_fract_ctl ? s2_fract_kright : (s2_fma_ks > -12'sd26);
		wire s2_fma_zc     = s2_noc || s2_fz_exp0;
		wire s2_fract_zc   = s2_fl_exp0_zc || (!s2_fl_nan_r && !s2_fl_pass_fk && !s2_rint_nz);
		wire s2_sel_zc     = s2_is_fract_ctl ? s2_fract_zc : s2_fma_zc;
		wire s2_sel_zc_ctl = s2_is_fract_ctl ? s2_fract_zc : s2_fma_zc;
		wire s2_sel_zc_sp  = s2_is_fract_ctl ? s2_fract_zc : s2_fma_zc;
		wire s2_def_en_sh  = s2_is_fract_kp[0] ? !s2_fl_exp0_zc : (!s2_fma_zc && (s2_fma_kp2[11:6] == {6{s2_fma_kp2[11]}}));
		wire [3:0] s2_def_kh_v = s2_def_kp[6:3];
		wire [9:0] s2_def_kh_oh = s2_def_en_sh ? {
			(s2_def_kh_v == 4'b0110), (s2_def_kh_v == 4'b0101), (s2_def_kh_v == 4'b0100), (s2_def_kh_v == 4'b0011),
			(s2_def_kh_v == 4'b0010), (s2_def_kh_v == 4'b0001), (s2_def_kh_v == 4'b0000),
			(s2_def_kh_v == 4'b1111), (s2_def_kh_v == 4'b1110), (s2_def_kh_v == 4'b1101)
		} : 10'd0;
		wire [5:0]  rn_win_c3;
		genvar g_rc3;
		for (g_rc3 = 0; g_rc3 < 6; g_rc3 = g_rc3 + 1) begin : g_rn_c3
			wire [3:0] rnb_k = s2_n[g_rc3*4 +: 4];
			wire [3:0] c3_k  = ((g_rc3 & 1) != 0) ? s2_c3_m[7:4] : s2_c3_m[3:0];
			assign rn_win_c3[g_rc3] =
				(rnb_k[3] & c3_k[3]) |
				(~rnb_k[3] & rnb_k[2] & c3_k[2]) |
				(~rnb_k[3] & ~rnb_k[2] & ((rnb_k[1] & c3_k[1]) | (~rnb_k[1] & c3_k[0])));
		end
		wire       rn_b2_nz = |s2_n[23:16];
		wire       rn_b1_nz = |s2_n[15:8];
		wire       rn_b0_nz = |s2_n[7:0];
		wire       rn_b2_c  = rn_nib_nz[5] ? rn_win_c3[5] : rn_win_c3[4];
		wire       rn_b1_c  = rn_nib_nz[3] ? rn_win_c3[3] : rn_win_c3[2];
		wire       rn_b0_c  = rn_nib_nz[1] ? rn_win_c3[1] : rn_win_c3[0];
		wire [9:0] koh_b2   = rn_b2_c ? s2_koh_d3 : s2_koh_d2;
		wire [9:0] koh_b1   = rn_b1_c ? s2_koh_d2 : s2_koh_d1;
		wire [9:0] koh_b0   = rn_b0_nz ? (rn_b0_c ? s2_koh_d1 : s2_koh_d0) : 10'd0;
		wire [9:0] koh_hi   = {s2_n24_oh_k  ? s2_koh_d3[9:5] : koh_b2[9:5], s2_n24_oh_k2 ? s2_koh_d3[4:0] : koh_b2[4:0]};
		wire [9:0] koh_lo   = rn_b1_nz    ? koh_b1    : koh_b0;
		wire [9:0] koh_fadd = (s2_n24_oh_ctl || rn_b2_nz) ? koh_hi : koh_lo;
		wire       s2_sel_fadd_kh = s2_is_fract_kp[0] && !s2_fl_nan_r && !s2_fl_pass_fk && !s2_fl_exp0_zc;
		wire [9:0] s2_kp2_hi_oh_w = s2_sel_fadd_kh ? koh_fadd : s2_def_kh_oh;
		wire       unused_s2_koh_c = ^rn_c3_nib;
		wire unused_s2_rw6 = rn_win_oh[6];
		/* Collapse Stage 2 FRACT + FMA muxes (1-hot AND-OR keeps <= 11 cmos3) */
		wire [31:0] s2_comb_fma_c = {
			s2_fc_sel_fma_v[4] ? s2_fma_c[31] : s2_fract_ov_nan_v[4] ? 1'b0 : s2_fract_sgn,
			({6{s2_fc_sel_fma_v[4]}} & s2_fma_c[30:25]) | ({6{s2_fract_ov_nan_v[4]}} & 6'h3F) | ({6{s2_fc_sel_xf_v[4]}} & s2_xf_fk[30:25]) | ({6{s2_fc_sel_rn_v[4]}} & s2_e_rint_z[7:2]),
			({7{s2_fc_sel_fma_v[3]}} & s2_fma_c[24:18]) | ({7{s2_fract_ov_nan_v[3]}} & 7'h70) | ({7{s2_fc_sel_xf_v[3]}} & s2_xf_fk[24:18]) | ({7{s2_fc_sel_rn_v[3]}} & {s2_e_rint_z[1:0], s2_w_rint[30:26]}),
			({6{s2_fc_sel_fma_v[2]}} & s2_fma_c[17:12]) | ({6{s2_fc_sel_xf_v[2]}} & s2_xf_fk[17:12]) | ({6{s2_fc_sel_rn_v[2]}} & s2_w_rint[25:20]),
			({6{s2_fc_sel_fma_v[1]}} & s2_fma_c[11:6])  | ({6{s2_fc_sel_xf_v[1]}} & s2_xf_fk[11:6])  | ({6{s2_fc_sel_rn_v[1]}} & s2_w_rint[19:14]),
			({6{s2_fc_sel_fma_v[0]}} & s2_fma_c[5:0])   | ({6{s2_fc_sel_xf_v[0]}} & s2_xf_fk[5:0])   | ({6{s2_fc_sel_rn_v[0]}} & s2_w_rint[13:8])
		};
		wire [23:0] s2_comb_fma_mc = {
			1'b1,
			({5{s2_fmc_sel_fma_v[3]}} & s2_fma_c[22:18]) | ({5{s2_fmc_sel_xf_v[3]}} & s2_xf_fk[22:18]) | ({5{s2_fmc_sel_rn_v[3]}} & s2_w_rint[30:26]),
			({6{s2_fmc_sel_fma_v[2]}} & s2_fma_c[17:12]) | ({6{s2_fmc_sel_xf_v[2]}} & s2_xf_fk[17:12]) | ({6{s2_fmc_sel_rn_v[2]}} & s2_w_rint[25:20]),
			({6{s2_fmc_sel_fma_v[1]}} & s2_fma_c[11:6])  | ({6{s2_fmc_sel_xf_v[1]}} & s2_xf_fk[11:6])  | ({6{s2_fmc_sel_rn_v[1]}} & s2_w_rint[19:14]),
			({6{s2_fmc_sel_fma_v[0]}} & s2_fma_c[5:0])   | ({6{s2_fmc_sel_xf_v[0]}} & s2_xf_fk[5:0])   | ({6{s2_fmc_sel_rn_v[0]}} & s2_w_rint[13:8])
		};
		wire unused_s2_fnz = s2_fract_use_rn_v[0] & s2_fract_carry_unused[0] & (^s2_sel_k) & (&s2_fhp_unused) & (^s2_fract_ov_pas_v) & (^s2_fract_mc_ov_v) & (^s2_is_fract_mc) & (^s2_is_fract_c) & (^s2_fract_fma_c[0]) & (^s2_fract_mc[0]) & unused_s2_az1 & unused_s2_az2 & unused_s2_az3;
		wire        s2_fl_ov_w     = s2_fl_nan_r || s2_fl_pass_ov || !s2_nz;
		wire [31:0] s2_fl_ov_val_w = {
			s2_fl_nan_v[4] ? 7'h3F : s2_fl_pass_ov_v[4] ? s2_xf_fk[31:25] : {s2_s, 6'd0},
			s2_fl_nan_v[3] ? 7'h70 : s2_fl_pass_ov_v[3] ? s2_xf_fk[24:18] : 7'd0,
			s2_fl_nan_v[2] ? 6'd0  : s2_fl_pass_ov_v[2] ? s2_xf_fk[17:12] : 6'd0,
			s2_fl_nan_v[1] ? 6'd0  : s2_fl_pass_ov_v[1] ? s2_xf_fk[11:6]  : 6'd0,
			s2_fl_nan_v[0] ? 6'd0  : s2_fl_pass_ov_v[0] ? s2_xf_fk[5:0]   : 6'd0
		};

		/* --- Stage 3: Rounding, operand & other formation (Register 3) --- */
		reg [31:0] s3_a, s3_b, s3_c;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s3_op, s3_op_b;
		(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]  s3_rm, s3_rm_b, s3_rm_e;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s3_sat_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s3_sat, s3_is_i2f_r, s3_is_i2f_b, s3_is_i2f_e;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s3_s, s3_s_b, s3_s_e, s3_s_rnd, s3_s_iv;
		reg [11:0] s3_e;
		reg [31:0] s3_w;
		(* keep = "true", equivalent_register_removal = "no" *) reg [18:0] s3_w_lo;
		(* keep = "true", equivalent_register_removal = "no" *) reg [30:19] s3_w_hi;
		(* keep = "true", equivalent_register_removal = "no" *) reg [8:0]  s3_w_ctl, s3_w_e;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s3_st_lo, s3_st_hi, s3_st_e;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s3_nz_v, s3_fl_ov_v;
		reg [31:0] s3_fl_ov_val;

		/* Precomputed FMA operands latched into Stage 3 */
		reg [31:0] s3_fx, s3_fy, s3_fz;
		reg [2:0]  s3_rr;
		reg        s3_noc;
		reg [31:0] s3_fma_c;
		reg [11:0] s3_fma_ab, s3_fma_c150, s3_fma_c152, s3_fma_c101;
		reg [11:0] s3_fma_kadj;
		(* keep = "true", equivalent_register_removal = "no" *) reg [9:0]  s3_kp2_hi_oh0, s3_kp2_hi_oh1, s3_kp2_hi_oh2, s3_kp2_hi_oh3, s3_kp2_hi_oh4;
		(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]  s3_kp2_hi_cst;
		(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]  s3_kp2_lo0, s3_kp2_lo1;
		reg [7:0]  s3_st_msk8;
		(* keep = "true", equivalent_register_removal = "no" *) reg [5:0]  s3_kp2_sgn_cw;
		(* keep = "true", equivalent_register_removal = "no" *) reg [12:0] s3_zc_cw;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s3_zc_spec;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s3_zc, s3_zc_b, s3_zc_c;
		(* keep = "true", equivalent_register_removal = "no" *) reg [12:0] s3_kbig_cw;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s3_kbig, s3_kright, s3_kright_b;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s3_fma_spec_nan_v, s3_fma_spec_inf_ab_v, s3_fma_spec_inf_c_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s3_fma_spec_hit, s3_fma_sp, s3_fma_sp_b;
		reg [23:0] s3_fma_mc;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s3_fma_sc, s3_fma_sc_b;
		reg [31:0] s3_fmin, s3_fmax;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  s3_oth_fsgnj_v, s3_oth_fmin_v, s3_oth_fmax_v, s3_oth_ri_v, s3_oth_cmp_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  s3_cmp_bit_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s3_sat_fs_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [1:0]  s3_fm_z_v, s3_fm_o_v, s3_fx_z_v, s3_fx_o_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]  s3_fm_keep_v, s3_fx_keep_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s3_other_is_flt;
		reg        s3_a_nz23, s3_a_nan2, s3_a_ge1_m;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s3_a               <= 32'd0;
				s3_b               <= 32'd0;
				s3_c               <= 32'd0;
				s3_op              <= 5'd0;
				s3_op_b            <= 5'd0;
				s3_rm              <= 3'd0;
				s3_rm_b            <= 3'd0;
				s3_rm_e            <= 3'd0;
				s3_sat             <= 1'b0;
				s3_sat_v           <= 5'd0;
				s3_is_i2f_r        <= 1'b0;
				s3_is_i2f_b        <= 1'b0;
				s3_is_i2f_e        <= 1'b0;
				s3_s               <= 1'b0;
				s3_s_b             <= 1'b0;
				s3_s_e             <= 1'b0;
				s3_s_rnd           <= 1'b0;
				s3_s_iv            <= 1'b0;
				s3_e               <= 12'd0;
				s3_w               <= 32'd0;
				s3_w_lo            <= 19'd0;
				s3_w_hi            <= 12'd0;
				s3_w_ctl           <= 9'd0;
				s3_w_e             <= 9'd0;
				s3_st_lo           <= 1'b0;
				s3_st_hi           <= 1'b0;
				s3_st_e            <= 1'b0;
				s3_nz_v            <= 5'd0;
				s3_fl_ov_v         <= 5'd0;
				s3_fl_ov_val       <= 32'd0;
				s3_fx              <= 32'd0;
				s3_fy              <= 32'd0;
				s3_fz              <= 32'd0;
				s3_rr              <= 3'd0;
				s3_noc             <= 1'b0;
				s3_fma_c           <= 32'd0;
				s3_fma_ab          <= 12'd0;
				s3_fma_c150        <= 12'd0;
				s3_fma_c152        <= 12'd0;
				s3_fma_c101        <= 12'd0;
				s3_fma_kadj        <= 12'd0;
				s3_kp2_hi_oh0      <= 10'd0;
				s3_kp2_hi_oh1      <= 10'd0;
				s3_kp2_hi_oh2      <= 10'd0;
				s3_kp2_hi_oh3      <= 10'd0;
				s3_kp2_hi_oh4      <= 10'd0;
				s3_kp2_hi_cst      <= 3'd0;
				s3_kp2_lo0         <= 3'd0;
				s3_kp2_lo1         <= 3'd0;
				s3_st_msk8         <= 8'd0;
				s3_kp2_sgn_cw      <= 6'd0;
				s3_zc_cw           <= 13'd0;
				s3_zc_spec         <= 5'd0;
				s3_zc              <= 1'b0;
				s3_zc_b            <= 1'b0;
				s3_zc_c            <= 1'b0;
				s3_kbig_cw         <= 13'd0;
				s3_kbig            <= 1'b0;
				s3_kright          <= 1'b0;
				s3_kright_b        <= 1'b0;
				s3_fma_spec_nan_v    <= 5'd0;
				s3_fma_spec_inf_ab_v <= 5'd0;
				s3_fma_spec_inf_c_v  <= 5'd0;
				s3_fma_spec_hit      <= 1'b0;
				s3_fma_sp            <= 1'b0;
				s3_fma_sp_b          <= 1'b0;
				s3_fma_mc            <= 24'd0;
				s3_fma_sc            <= 1'b0;
				s3_fma_sc_b          <= 1'b0;
				s3_fmin              <= 32'd0;
				s3_fmax              <= 32'd0;
				s3_oth_fsgnj_v       <= 4'd0;
				s3_oth_fmin_v        <= 4'd0;
				s3_oth_fmax_v        <= 4'd0;
				s3_oth_ri_v          <= 4'd0;
				s3_oth_cmp_v         <= 4'd0;
				s3_cmp_bit_v         <= 4'd0;
				s3_sat_fs_v          <= 5'd0;
				s3_fm_z_v            <= 2'd0;
				s3_fm_o_v            <= 2'd0;
				s3_fm_keep_v         <= 3'd0;
				s3_fx_z_v            <= 2'd0;
				s3_fx_o_v            <= 2'd0;
				s3_fx_keep_v         <= 3'd0;
				s3_other_is_flt      <= 1'b0;
				s3_a_nz23            <= 1'b0;
				s3_a_nan2            <= 1'b0;
				s3_a_ge1_m           <= 1'b0;
			end else if (en) begin
				s3_a               <= s2_a;
				s3_b               <= s2_b;
				s3_c               <= s2_c;
				s3_op              <= s2_op;
				s3_op_b            <= s2_op_b;
				s3_rm              <= s2_rm;
				s3_rm_b            <= s2_rm;
				s3_rm_e            <= s2_rm;
				s3_sat             <= s2_sat;
				s3_sat_v           <= {5{s2_sat}};
				s3_is_i2f_r        <= s2_is_i2f_e;
				s3_is_i2f_b        <= s2_is_i2f_e;
				s3_is_i2f_e        <= s2_is_i2f_e;
				s3_s               <= s2_s;
				s3_s_b             <= s2_s;
				s3_s_e             <= s2_s;
				s3_s_rnd           <= s2_s;
				s3_s_iv            <= s2_s;
				s3_e               <= s2_e;
				s3_w               <= s2_w;
				s3_w_lo            <= s2_w[18:0];
				s3_w_hi            <= s2_w[30:19];
				s3_w_ctl           <= s2_w[8:0];
				s3_w_e             <= s2_w[8:0];
				s3_st_lo           <= (|s2_w[6:0]);
				s3_st_hi           <= (|s2_w[6:0]);
				s3_st_e            <= (|s2_w[6:0]);
				s3_nz_v            <= {5{s2_nz}};
				s3_fl_ov_v         <= {5{s2_fl_ov_w}};
				s3_fl_ov_val       <= s2_fl_ov_val_w;
				s3_fx              <= s2_fx;
				s3_fy              <= s2_fy;
				s3_fz              <= s2_is_fract_fz[0] ? s2_fract_fma_c : s2_fz;
				s3_rr              <= s2_rr;
				s3_noc             <= s2_noc;
				s3_fma_c           <= s2_comb_fma_c;
				s3_fma_ab          <= s2_fma_ab;
				s3_fma_c150        <= s2_fma_c150;
				s3_fma_c152        <= s2_fma_c152;
				s3_fma_c101        <= s2_fma_c101;
				s3_fma_kadj        <= s2_sel_kadj;
				s3_kp2_hi_oh0      <= s2_kp2_hi_oh_w;
				s3_kp2_hi_oh1      <= s2_kp2_hi_oh_w;
				s3_kp2_hi_oh2      <= s2_kp2_hi_oh_w;
				s3_kp2_hi_oh3      <= s2_kp2_hi_oh_w;
				s3_kp2_hi_oh4      <= s2_kp2_hi_oh_w;
				s3_kp2_hi_cst      <= s2_kp2_hi_oh_w[2:0];
				s3_kp2_lo0         <= s2_sel_kp2[2:0];
				s3_kp2_lo1         <= s2_sel_kp2[2:0];
				s3_st_msk8         <= s2_st_msk8_w;
				s3_kp2_sgn_cw      <= {6{s2_sel_kp2[11]}};
				s3_zc_cw           <= {13{s2_sel_zc}};
				s3_zc_spec         <= {5{s2_sel_zc_sp}};
				s3_zc              <= s2_sel_zc_ctl;
				s3_zc_b            <= s2_sel_zc_ctl;
				s3_zc_c            <= s2_sel_zc_ctl;
				s3_kbig_cw         <= {13{s2_fma_kbig_w}};
				s3_kbig            <= s2_fma_kbig_w;
				s3_kright          <= s2_fma_kright_w;
				s3_kright_b        <= s2_fma_kright_w;
				s3_fma_spec_nan_v  <= {5{s2_fma_spec_nan_w}};
				s3_fma_spec_inf_ab_v <= {5{s2_fma_spec_inf_ab_w}};
				s3_fma_spec_inf_c_v  <= {5{s2_fma_spec_inf_c_w}};
				s3_fma_spec_hit    <= s2_fma_spec_hit_w;
				s3_fma_sp          <= s2_fma_sp_w;
				s3_fma_sp_b        <= s2_fma_sp_w;
				s3_fma_mc          <= s2_comb_fma_mc;
				s3_fma_sc          <= s2_is_fract_ctl ? !s2_s : s2_fma_sc_w;
				s3_fma_sc_b        <= s2_is_fract_ctl ? !s2_s : s2_fma_sc_w;
				s3_fmin            <= s2_fmin_w;
				s3_fmax            <= s2_fmax_w;
				s3_oth_fsgnj_v     <= {4{s2_op_c == OP_FSGNJ}};
				s3_oth_fmin_v      <= {4{s2_op_c == OP_FMIN}};
				s3_oth_fmax_v      <= {4{s2_op_c == OP_FMAX}};
				s3_oth_ri_v        <= {4{(s2_op_c == OP_FCVTWS) || (s2_op_c == OP_FCVTWUS)}};
				s3_oth_cmp_v       <= {4{(s2_op_c == OP_FEQ) || (s2_op_c == OP_FLT) || (s2_op_c == OP_FLE) || (s2_op_c == OP_FNE)}};
				s3_cmp_bit_v       <= {4{s2_cmp_bit_w}};
				s3_sat_fs_v        <= {5{s2_sat}};
				s3_fm_z_v          <= {2{s2_sat_b && s2_fm_zc_w}};
				s3_fm_o_v          <= {2{s2_sat_b && s2_fm_oc_w}};
				s3_fm_keep_v       <= {3{!(s2_sat_b && (s2_fm_zc_w || s2_fm_oc_w))}};
				s3_fx_z_v          <= {2{s2_sat_c && s2_fx_zc_w}};
				s3_fx_o_v          <= {2{s2_sat_c && s2_fx_oc_w}};
				s3_fx_keep_v       <= {3{!(s2_sat_c && (s2_fx_zc_w || s2_fx_oc_w))}};
				s3_a_nz23          <= (s2_a[22:0] != 23'd0);
				s3_a_nan2          <= (s2_a[30:23] == 8'hFF) && (s2_a[22:0] != 23'd0);
				s3_a_ge1_m         <= s2_a[30] || ((s2_a[29:23] == 7'h7F) && (s2_a[22:0] != 23'd0));
				s3_other_is_flt    <= !((s2_op_c == OP_FCVTWS) || (s2_op_c == OP_FCVTWUS) ||
				                        (s2_op_c == OP_FEQ)    || (s2_op_c == OP_FLT)     ||
				                        (s2_op_c == OP_FLE)    || (s2_op_c == OP_FNE)     ||
				                        (s2_op_c == OP_MUL)    || (s2_op_c == OP_MULH)    ||
				                        (s2_op_c == OP_MULHSU) || (s2_op_c == OP_MULHU));
			end
		end

		/* Stage 3: Rounding for i2f (speculative 23-bit +1 incrementer, <= 11 cmos3) */
		wire s3_g     = s3_w_lo[7];
		wire s3_st    = s3_st_lo;
		wire s3_g_ctl = s3_w_ctl[7];
		wire s3_st_ctl= s3_st_hi;
		wire s3_g_e   = s3_w_e[7];
		wire s3_st_e_w= s3_st_e;
		wire unused_s3_w60 = (&s3_w_lo[6:0]) ^ (&s3_w_ctl[6:0]) ^ (&s3_w_e[6:0]);
		function f_s3_up;
			input       is_i2f;
			input [2:0] rm_i;
			input       s_i, g_i, st_i, w8_i;
			begin
				case (is_i2f ? rm_i : 3'd0)
				3'd1, 3'd5, 3'd6: f_s3_up = 1'b0;
				3'd2: f_s3_up = s_i && (g_i || st_i);
				3'd3: f_s3_up = !s_i && (g_i || st_i);
				3'd4: f_s3_up = g_i;
				default: f_s3_up = g_i && (st_i || w8_i);
				endcase
			end
		endfunction
		wire s3_up_lo = f_s3_up(s3_is_i2f_r, s3_rm,   s3_s,   s3_g,     s3_st,     s3_w_lo[8]);
		wire s3_up_hi = f_s3_up(s3_is_i2f_b, s3_rm_b, s3_s_b, s3_g_ctl, s3_st_ctl, s3_w_ctl[8]);
		wire s3_up_e  = f_s3_up(s3_is_i2f_e, s3_rm_e, s3_s_e, s3_g_e,   s3_st_e_w, s3_w_e[8]);

		wire [22:0] mr3_hi_in = s3_w[31:9];
		wire [5:0]  mr3_g4;
		wire [6:0]  mr3_p4;
		wire [22:0] mr3_mask;
		assign mr3_p4[0] = 1'b1;
		genvar gi_mr3;
		for (gi_mr3 = 0; gi_mr3 < 5; gi_mr3 = gi_mr3 + 1) begin : g_mr3_inc
			assign mr3_g4[gi_mr3] = &mr3_hi_in[gi_mr3*4 +: 4];
			assign mr3_p4[gi_mr3 + 1] = &mr3_g4[gi_mr3:0];
			assign mr3_mask[gi_mr3*4 + 0] = mr3_p4[gi_mr3];
			assign mr3_mask[gi_mr3*4 + 1] = mr3_p4[gi_mr3] & mr3_hi_in[gi_mr3*4 + 0];
			assign mr3_mask[gi_mr3*4 + 2] = mr3_p4[gi_mr3] & (&mr3_hi_in[gi_mr3*4 + 1 : gi_mr3*4 + 0]);
			assign mr3_mask[gi_mr3*4 + 3] = mr3_p4[gi_mr3] & (&mr3_hi_in[gi_mr3*4 + 2 : gi_mr3*4 + 0]);
		end
		assign mr3_g4[5] = &mr3_hi_in[22:20];
		assign mr3_p4[6] = &mr3_g4[5:0];
		assign mr3_mask[20] = mr3_p4[5];
		assign mr3_mask[21] = mr3_p4[5] & mr3_hi_in[20];
		assign mr3_mask[22] = mr3_p4[5] & (&mr3_hi_in[21:20]);
		wire [22:0] mr3_hi_inc = mr3_hi_in ^ mr3_mask;
		wire carry_unused3_mr = mr3_hi_inc[22];

		/* Note: when s3_rm == 5/6 & s3_is_i2f, s3_up is 0, so s3_up & mr3_bit0 == s3_up & s3_w[8] */
		wire s3_bit0_odd = ((s3_rm == 3'd5 || s3_rm == 3'd6) && s3_is_i2f_r && (s3_g || s3_st));
		wire mr3_bit0   = s3_w_lo[8] | s3_bit0_odd;
		wire s3_c_lo    = s3_up_lo && s3_w_lo[8];
		wire s3_c_hi    = s3_up_hi && s3_w_ctl[8];
		wire s3_c_e     = s3_up_e  && s3_w_e[8];
		wire s3_mr_ovf_lo = s3_c_lo && mr3_p4[6];
		wire s3_mr_ovf_hi = s3_c_hi && mr3_p4[6];
		wire s3_mr_ovf_e  = s3_c_e  && mr3_p4[6];
		wire [10:0] mr3_sum_lo = {s3_up_lo ? mr3_hi_inc[9:0] : s3_w_lo[18:9], s3_up_lo ^ mr3_bit0}; /* unused upper placeholder replaced below */
		wire unused_s3_sum_lo_chk = &mr3_sum_lo;
		wire [10:0] s3_mr_lo = s3_mr_ovf_lo ? 11'd0 : {s3_c_lo ? mr3_hi_inc[9:0] : s3_w_lo[18:9], s3_up_lo ^ mr3_bit0};
		wire [11:0] s3_mr_hi = s3_mr_ovf_hi ? 12'd0 : (s3_c_hi ? mr3_hi_inc[21:10] : s3_w_hi[30:19]);
		wire [22:0] s3_mr    = {s3_mr_hi, s3_mr_lo};

		wire [7:0] s3_e_p1 = {
			s3_e[7] ^ (&s3_e[6:0]),
			s3_e[6] ^ (&s3_e[5:0]),
			s3_e[5] ^ (&s3_e[4:0]),
			s3_e[4] ^ (&s3_e[3:0]),
			s3_e[3] ^ (&s3_e[2:0]),
			s3_e[2] ^ (&s3_e[1:0]),
			s3_e[1] ^ s3_e[0],
			~s3_e[0]
		};
		wire carry_unused3_ep = 1'b0;

		wire [7:0]  s3_er = s3_mr_ovf_e ? s3_e_p1 : s3_e[7:0];
		wire [31:0] s3_rnd = {s3_s_rnd, s3_er, s3_mr};

		wire [31:0] s3_iv = {
			!s3_nz_v[4] ? s3_s_iv : s3_rnd[31],
			!s3_nz_v[4] ? 6'd0    : s3_rnd[30:25],
			!s3_nz_v[3] ? 7'd0  : s3_rnd[24:18],
			!s3_nz_v[2] ? 6'd0  : s3_rnd[17:12],
			!s3_nz_v[1] ? 6'd0  : s3_rnd[11:6],
			!s3_nz_v[0] ? 6'd0  : s3_rnd[5:0]
		};
		wire [31:0] s3_fl = {
			s3_fl_ov_v[4] ? s3_fl_ov_val[31:25] : s3_rnd[31:25],
			s3_fl_ov_v[3] ? s3_fl_ov_val[24:18] : s3_rnd[24:18],
			s3_fl_ov_v[2] ? s3_fl_ov_val[17:12] : s3_rnd[17:12],
			s3_fl_ov_v[1] ? s3_fl_ov_val[11:6]  : s3_rnd[11:6],
			s3_fl_ov_v[0] ? s3_fl_ov_val[5:0]   : s3_rnd[5:0]
		};

		/* --- Stage 3: FMA Alignment Precomputation for LAT >= 6 --- */
		wire [31:0] fma3_c = s3_fma_c;
		wire fma3_sp = s3_fma_sp;
		wire fma3_sc = s3_fma_sc;
		wire fma3_rdn = s3_rr == 3'd2 || s3_rr == 3'd6;
		wire fma3_zc = s3_zc;
		wire [23:0] fma3_mc = s3_fma_mc;
		wire [0:0] fma3_carry_unused;

		wire [11:0] fma3_ab   = s3_fma_ab;
		wire [11:0] fma3_kadj = s3_fma_kadj;

		wire [4:0] fma3_rs = 5'd0;
		assign fma3_carry_unused = 1'b0;
		wire fma3_kbig = s3_kbig;

		/* Factored 2-stage byte+bit shifter on 24-bit fma3_mc with low-fanout replicated kp2 slices */
		function [15:0] f_sh_mc16;
			input [2:0]  sh;
			input [23:0] mc;
			input        hi;
			reg [30:0] full;
			begin
				case (sh)
				3'd0: full = {7'd0, mc};
				3'd1: full = {6'd0, mc, 1'b0};
				3'd2: full = {5'd0, mc, 2'b0};
				3'd3: full = {4'd0, mc, 3'b0};
				3'd4: full = {3'd0, mc, 4'b0};
				3'd5: full = {2'd0, mc, 5'b0};
				3'd6: full = {1'd0, mc, 6'b0};
				default: full = {mc, 7'b0};
				endcase
				f_sh_mc16 = hi ? {1'b0, full[30:16]} : full[15:0];
			end
		endfunction
		wire [15:0] fma3_pre_lo   = f_sh_mc16(s3_kp2_lo0, fma3_mc, 1'b0);
		wire [15:0] fma3_pre_hi_w = f_sh_mc16(s3_kp2_lo1, fma3_mc, 1'b1);
		wire [30:0] fma3_pre      = {fma3_pre_hi_w[14:0], fma3_pre_lo};

		/* Pre-decoded 8-bit suffix sticky mask from Stage 2 */
		wire [7:0] st_msk8 = s3_st_msk8;
		wire mc_b0 = |fma3_mc[7:0];
		wire mc_b1 = |fma3_mc[15:8];
		wire m_lo8 = |(fma3_mc[7:0]   & st_msk8);
		wire m_md8 = |(fma3_mc[15:8]  & st_msk8);
		wire m_hi8 = |(fma3_mc[23:16] & st_msk8);
		wire fma3_cst =
			(s3_kp2_hi_cst[0] & (mc_b0 | mc_b1 | m_hi8)) |
			(s3_kp2_hi_cst[1] & (mc_b0 | m_md8)) |
			(s3_kp2_hi_cst[2] & m_lo8);

		wire [76:0] fma3_cs = f_fma3_cs_oh(s3_kp2_hi_oh0, s3_kp2_hi_oh1, s3_kp2_hi_oh2, s3_kp2_hi_oh3, s3_kp2_hi_oh4, fma3_pre);

		wire [11:0] fma3_adj = !s3_zc_b && s3_kbig ? fma3_kadj : 12'd0;
		wire [76:0] fma3_kbig_val = {2'b00, fma3_mc, 51'd0};
		wire [76:0] fma3_cw;
		wire        fma3_cs0_fast = (s3_kp2_hi_oh0[3] & fma3_pre[0]) | (s3_kp2_hi_oh0[2] & fma3_pre[8]) | (s3_kp2_hi_oh0[1] & fma3_pre[16]) | (s3_kp2_hi_oh0[0] & fma3_pre[24]);
		wire        fma3_cw0_base = fma3_cs0_fast | (s3_kp2_sgn_cw[0] & (fma3_cst | !s3_kright));
		assign fma3_cw[0]     = !s3_zc_cw[0] && !s3_kbig_cw[0] && fma3_cw0_base;
		assign fma3_cw[6:1]   = (!s3_zc_cw[1]  && s3_kbig_cw[1])  ? fma3_kbig_val[6:1]   : fma3_cs[6:1];
		assign fma3_cw[12:7]  = (!s3_zc_cw[2]  && s3_kbig_cw[2])  ? fma3_kbig_val[12:7]  : fma3_cs[12:7];
		assign fma3_cw[18:13] = (!s3_zc_cw[3]  && s3_kbig_cw[3])  ? fma3_kbig_val[18:13] : fma3_cs[18:13];
		assign fma3_cw[24:19] = (!s3_zc_cw[4]  && s3_kbig_cw[4])  ? fma3_kbig_val[24:19] : fma3_cs[24:19];
		assign fma3_cw[30:25] = (!s3_zc_cw[5]  && s3_kbig_cw[5])  ? fma3_kbig_val[30:25] : fma3_cs[30:25];
		assign fma3_cw[36:31] = (!s3_zc_cw[6]  && s3_kbig_cw[6])  ? fma3_kbig_val[36:31] : fma3_cs[36:31];
		assign fma3_cw[42:37] = (!s3_zc_cw[7]  && s3_kbig_cw[7])  ? fma3_kbig_val[42:37] : fma3_cs[42:37];
		assign fma3_cw[48:43] = (!s3_zc_cw[8]  && s3_kbig_cw[8])  ? fma3_kbig_val[48:43] : fma3_cs[48:43];
		assign fma3_cw[54:49] = (!s3_zc_cw[9]  && s3_kbig_cw[9])  ? fma3_kbig_val[54:49] : fma3_cs[54:49];
		assign fma3_cw[60:55] = (!s3_zc_cw[10] && s3_kbig_cw[10]) ? fma3_kbig_val[60:55] : fma3_cs[60:55];
		assign fma3_cw[68:61] = (!s3_zc_cw[11] && s3_kbig_cw[11]) ? fma3_kbig_val[68:61] : fma3_cs[68:61];
		assign fma3_cw[76:69] = (!s3_zc_cw[12] && s3_kbig_cw[12]) ? fma3_kbig_val[76:69] : fma3_cs[76:69];
		wire unused_s3_cw_hi = ^s3_kp2_sgn_cw[5:1] ^ s3_kright_b;
		wire fma3_same = s3_zc_c || s3_fma_sp_b == s3_fma_sc_b;

		wire fma3_spec_hit = s3_fma_spec_hit;
		wire [31:0] fma3_zero_res = s3_noc ? {fma3_sp, 31'd0} : {fma3_rdn ? (fma3_sp | fma3_sc) : (fma3_sp & fma3_sc), 31'd0};
		wire [31:0] fma3_nz_res = {
			!s3_zc_spec[4] ? fma3_c[31:25] : fma3_zero_res[31:25],
			!s3_zc_spec[3] ? fma3_c[24:18] : fma3_zero_res[24:18],
			!s3_zc_spec[2] ? fma3_c[17:12] : fma3_zero_res[17:12],
			!s3_zc_spec[1] ? fma3_c[11:6]  : fma3_zero_res[11:6],
			!s3_zc_spec[0] ? fma3_c[5:0]   : fma3_zero_res[5:0]
		};
		wire [4:0] fma3_inf_ab_nan_v = s3_fma_spec_inf_ab_v & s3_fma_spec_inf_c_v & {5{s3_fma_sc_b != s3_fma_sp_b}};
		wire [31:0] fma3_inf_ab_val  = {fma3_sp, 8'hFF, 23'd0};
		wire [31:0] fma3_spec_res = {
			s3_fma_spec_nan_v[4] ? 7'h3F : s3_fma_spec_inf_ab_v[4] ? (fma3_inf_ab_nan_v[4] ? 7'h3F : fma3_inf_ab_val[31:25]) : s3_fma_spec_inf_c_v[4] ? fma3_c[31:25] : fma3_nz_res[31:25],
			s3_fma_spec_nan_v[3] ? 7'h70 : s3_fma_spec_inf_ab_v[3] ? (fma3_inf_ab_nan_v[3] ? 7'h70 : fma3_inf_ab_val[24:18]) : s3_fma_spec_inf_c_v[3] ? fma3_c[24:18] : fma3_nz_res[24:18],
			s3_fma_spec_nan_v[2] ? 6'd0  : s3_fma_spec_inf_ab_v[2] ? (fma3_inf_ab_nan_v[2] ? 6'd0  : fma3_inf_ab_val[17:12]) : s3_fma_spec_inf_c_v[2] ? fma3_c[17:12] : fma3_nz_res[17:12],
			s3_fma_spec_nan_v[1] ? 6'd0  : s3_fma_spec_inf_ab_v[1] ? (fma3_inf_ab_nan_v[1] ? 6'd0  : fma3_inf_ab_val[11:6])  : s3_fma_spec_inf_c_v[1] ? fma3_c[11:6]  : fma3_nz_res[11:6],
			s3_fma_spec_nan_v[0] ? 6'd0  : s3_fma_spec_inf_ab_v[0] ? (fma3_inf_ab_nan_v[0] ? 6'd0  : fma3_inf_ab_val[5:0])   : s3_fma_spec_inf_c_v[0] ? fma3_c[5:0]   : fma3_nz_res[5:0]
		};

		/* Pre-saturate fsgnj (via Stage 2 flags) and fmin/fmax directly in Stage 3 (<= 11 cmos3) */
		wire s3_fs_zc = s3_a_nan2 || s3_b[31];
		wire s3_fs_oc = !s3_fs_zc && s3_a_ge1_m;
		wire [31:0] s3_fsgnj_s = {
			(s3_sat_fs_v[4] & s3_fs_zc) ? 7'd0 : (s3_sat_fs_v[4] & s3_fs_oc) ? 7'h1F : {s3_b[31], s3_a[30:25]},
			(s3_sat_fs_v[3] & s3_fs_zc) ? 7'd0 : (s3_sat_fs_v[3] & s3_fs_oc) ? 7'h60 : s3_a[24:18],
			(s3_sat_fs_v[2] & s3_fs_zc) ? 6'd0 : (s3_sat_fs_v[2] & s3_fs_oc) ? 6'd0  : s3_a[17:12],
			(s3_sat_fs_v[1] & s3_fs_zc) ? 6'd0 : (s3_sat_fs_v[1] & s3_fs_oc) ? 6'd0  : s3_a[11:6],
			(s3_sat_fs_v[0] & s3_fs_zc) ? 6'd0 : (s3_sat_fs_v[0] & s3_fs_oc) ? 6'd0  : s3_a[5:0]
		};
		wire unused_s3_anz23 = s3_a_nz23;
		wire [31:0] s3_fmin_s = {
			s3_fm_z_v[1]    ? 7'd0 : s3_fm_o_v[1] ? 7'h1F : s3_fmin[31:25],
			s3_fm_z_v[0]    ? 7'd0 : s3_fm_o_v[0] ? 7'h60 : s3_fmin[24:18],
			s3_fm_keep_v[2] ? s3_fmin[17:12] : 6'd0,
			s3_fm_keep_v[1] ? s3_fmin[11:6]  : 6'd0,
			s3_fm_keep_v[0] ? s3_fmin[5:0]   : 6'd0
		};
		wire [31:0] s3_fmax_s = {
			s3_fx_z_v[1]    ? 7'd0 : s3_fx_o_v[1] ? 7'h1F : s3_fmax[31:25],
			s3_fx_z_v[0]    ? 7'd0 : s3_fx_o_v[0] ? 7'h60 : s3_fmax[24:18],
			s3_fx_keep_v[2] ? s3_fmax[17:12] : 6'd0,
			s3_fx_keep_v[1] ? s3_fmax[11:6]  : 6'd0,
			s3_fx_keep_v[0] ? s3_fmax[5:0]   : 6'd0
		};
		wire [31:0] s3_other = {
			({8{s3_oth_fsgnj_v[3]}} & s3_fsgnj_s[31:24]) |
			({8{s3_oth_fmin_v[3]}}  & s3_fmin_s[31:24])  |
			({8{s3_oth_fmax_v[3]}}  & s3_fmax_s[31:24])  |
			({8{s3_oth_ri_v[3]}}    & s3_ri[31:24])      |
			({8{s3_oth_cmp_v[3] & s3_cmp_bit_v[3]}}),
			({8{s3_oth_fsgnj_v[2]}} & s3_fsgnj_s[23:16]) |
			({8{s3_oth_fmin_v[2]}}  & s3_fmin_s[23:16])  |
			({8{s3_oth_fmax_v[2]}}  & s3_fmax_s[23:16])  |
			({8{s3_oth_ri_v[2]}}    & s3_ri[23:16])      |
			({8{s3_oth_cmp_v[2] & s3_cmp_bit_v[2]}}),
			({8{s3_oth_fsgnj_v[1]}} & s3_fsgnj_s[15:8])  |
			({8{s3_oth_fmin_v[1]}}  & s3_fmin_s[15:8])   |
			({8{s3_oth_fmax_v[1]}}  & s3_fmax_s[15:8])   |
			({8{s3_oth_ri_v[1]}}    & s3_ri[15:8])       |
			({8{s3_oth_cmp_v[1] & s3_cmp_bit_v[1]}}),
			({8{s3_oth_fsgnj_v[0]}} & s3_fsgnj_s[7:0])   |
			({8{s3_oth_fmin_v[0]}}  & s3_fmin_s[7:0])    |
			({8{s3_oth_fmax_v[0]}}  & s3_fmax_s[7:0])    |
			({8{s3_oth_ri_v[0]}}    & s3_ri[7:0])        |
			({8{s3_oth_cmp_v[0] & s3_cmp_bit_v[0]}})
		};
		wire        s3_is_flt      = s3_other_is_flt;
		wire [31:0] s3_other_pre   = s3_other;
		wire unused_s3_sat = &s3_sat_v;
		wire s3_sel_iv_w  = (s3_op_b == OP_FCVTSW) || (s3_op_b == OP_FCVTSWU);
		wire s3_sel_fl_w  = (s3_op_b == OP_FROUND);
		wire s3_sel_mlo_w = (s3_op_b == OP_MUL);
		wire s3_sel_mhi_w = (s3_op_b == OP_MULH) || (s3_op_b == OP_MULHSU) || (s3_op_b == OP_MULHU);
		wire s3_fma_w     = (s3_op_b <= OP_FNMADD) || (s3_op_b == OP_FRACT);

		/* --- Stage 4: Multiplier PREG Output arrives in sync with Register 4 --- */
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s4_op;
		(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]  s4_rr;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s4_sat_spec_v, s4_sat_iv_v, s4_sat_fl_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s4_sel_iv_v, s4_sel_fl_v, s4_sel_mlo_v, s4_sel_mhi_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s4_sat, s4_fma;
		reg [31:0] s4_fx, s4_fy, s4_fz;
		reg        s4_noc;
		reg [31:0] s4_other_pre;
		reg        s4_is_flt;
		reg [31:0] s4_iv;
		reg [31:0] s4_fl;

		/* FMA alignment registers for LAT >= 6 */
		reg [76:0] s4_cw;
		reg [11:0] s4_ab;
		reg [11:0] s4_adj;
		(* keep = "true", equivalent_register_removal = "no" *) reg [5:0]  s4_same_cw;
		(* keep = "true", equivalent_register_removal = "no" *) reg [10:0] s4_same_s;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s4_same, s4_same_ci;
		reg        s4_sp;
		reg        s4_sc;
		reg        s4_rdn;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  s4_zc_pw;
		(* keep = "true", equivalent_register_removal = "no" *) reg [3:0]  s4_kbig_pw;
		reg        s4_zc;
		reg        s4_kbig;
		reg        s4_spec_hit;
		reg [31:0] s4_spec_res;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s4_op          <= 5'd0;
				s4_sat         <= 1'b0;
				s4_sat_spec_v  <= 5'd0;
				s4_sat_iv_v    <= 5'd0;
				s4_sat_fl_v    <= 5'd0;
				s4_sel_iv_v    <= 5'd0;
				s4_sel_fl_v    <= 5'd0;
				s4_sel_mlo_v   <= 5'd0;
				s4_sel_mhi_v   <= 5'd0;
				s4_fma         <= 1'b0;
				s4_fx          <= 32'd0;
				s4_fy          <= 32'd0;
				s4_fz          <= 32'd0;
				s4_rr          <= 3'd0;
				s4_noc         <= 1'b0;
				s4_other_pre   <= 32'd0;
				s4_is_flt      <= 1'b0;
				s4_iv          <= 32'd0;
				s4_fl          <= 32'd0;
				s4_cw          <= 77'd0;
				s4_ab          <= 12'd0;
				s4_adj         <= 12'd0;
				s4_same_cw     <= 6'd0;
				s4_same_s      <= 11'd0;
				s4_same        <= 1'b0;
				s4_same_ci     <= 1'b0;
				s4_sp          <= 1'b0;
				s4_sc          <= 1'b0;
				s4_rdn         <= 1'b0;
				s4_zc_pw       <= 4'd0;
				s4_kbig_pw     <= 4'd0;
				s4_zc          <= 1'b0;
				s4_kbig        <= 1'b0;
				s4_spec_hit    <= 1'b0;
				s4_spec_res    <= 32'd0;
			end else if (en) begin
				s4_op          <= s3_op;
				s4_sat         <= s3_sat;
				s4_sat_spec_v  <= s3_sat_v;
				s4_sat_iv_v    <= s3_sat_v;
				s4_sat_fl_v    <= s3_sat_v;
				s4_sel_iv_v    <= {5{s3_sel_iv_w}};
				s4_sel_fl_v    <= {5{s3_sel_fl_w}};
				s4_sel_mlo_v   <= {5{s3_sel_mlo_w}};
				s4_sel_mhi_v   <= {5{s3_sel_mhi_w}};
				s4_fma         <= s3_fma_w;
				s4_fx          <= s3_fx;
				s4_fy          <= s3_fy;
				s4_fz          <= s3_fz;
				s4_rr          <= s3_rr;
				s4_noc         <= s3_noc;
				s4_other_pre   <= s3_other_pre;
				s4_is_flt      <= s3_is_flt;
				s4_iv          <= s3_iv;
				s4_fl          <= s3_fl;
				s4_cw          <= fma3_cw;
				s4_ab          <= fma3_ab;
				s4_adj         <= fma3_adj;
				s4_same_cw     <= {6{fma3_same}};
				s4_same_s      <= {11{fma3_same}};
				s4_same        <= fma3_same;
				s4_same_ci     <= fma3_same;
				s4_sp          <= fma3_sp;
				s4_sc          <= fma3_sc;
				s4_rdn         <= fma3_rdn;
				s4_zc_pw       <= {4{fma3_zc}};
				s4_kbig_pw     <= {4{fma3_kbig}};
				s4_zc          <= fma3_zc;
				s4_kbig        <= fma3_kbig;
				s4_spec_hit    <= fma3_spec_hit;
				s4_spec_res    <= fma3_spec_res;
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

		/* Stage 4: Speculative Parallel 77-bit add/sub (eliminates serial 77-bit comparator) */
		wire [3:0] s4_pw_clr = (~s4_zc_pw) & s4_kbig_pw;
		wire [76:0] s4_pw = {
			27'd0,
			s4_pw_clr[3] ? 12'd0 : pr_s4[47:36],
			s4_pw_clr[2] ? 12'd0 : pr_s4[35:24],
			s4_pw_clr[1] ? 12'd0 : pr_s4[23:12],
			s4_pw_clr[0] ? 12'd0 : pr_s4[11:0],
			1'b0,
			s4_pw_clr[0]
		};
		wire [76:0] s4_cw_sub = {
			s4_cw[76:65] ^ {12{!s4_same_cw[5]}},
			s4_cw[64:52] ^ {13{!s4_same_cw[4]}},
			s4_cw[51:39] ^ {13{!s4_same_cw[3]}},
			s4_cw[38:26] ^ {13{!s4_same_cw[2]}},
			s4_cw[25:13] ^ {13{!s4_same_cw[1]}},
			s4_cw[12:0]  ^ {13{!s4_same_cw[0]}}
		};
		wire [76:0] s4_sum_p_c, s4_sum_c_p;
		wire s4_co_p_c, carry_unused_c_p;

		am_add #(.W(77)) u_fma_p_c (
			.a(s4_pw), .b(s4_cw_sub), .ci(!s4_same_ci), .s(s4_sum_p_c),
			.co(s4_co_p_c)
		);
		am_sub #(.W(77)) u_fma_c_p (
			.a(s4_cw), .b(s4_pw), .bi(1'b0), .d(s4_sum_c_p),
			.bo(carry_unused_c_p)
		);

		wire [10:0] s4_pick_v = s4_same_s | {11{s4_co_p_c}};
		wire        s4_pick_p_c = s4_same || s4_co_p_c;
		wire [76:0] s4_sum = {
			s4_pick_v[10] ? s4_sum_p_c[76:70] : s4_sum_c_p[76:70],
			s4_pick_v[9]  ? s4_sum_p_c[69:63] : s4_sum_c_p[69:63],
			s4_pick_v[8]  ? s4_sum_p_c[62:56] : s4_sum_c_p[62:56],
			s4_pick_v[7]  ? s4_sum_p_c[55:49] : s4_sum_c_p[55:49],
			s4_pick_v[6]  ? s4_sum_p_c[48:42] : s4_sum_c_p[48:42],
			s4_pick_v[5]  ? s4_sum_p_c[41:35] : s4_sum_c_p[41:35],
			s4_pick_v[4]  ? s4_sum_p_c[34:28] : s4_sum_c_p[34:28],
			s4_pick_v[3]  ? s4_sum_p_c[27:21] : s4_sum_c_p[27:21],
			s4_pick_v[2]  ? s4_sum_p_c[20:14] : s4_sum_c_p[20:14],
			s4_pick_v[1]  ? s4_sum_p_c[13:7]  : s4_sum_c_p[13:7],
			s4_pick_v[0]  ? s4_sum_p_c[6:0]   : s4_sum_c_p[6:0]
		};
		wire        s4_sr  = s4_pick_p_c ? s4_sp : s4_sc;

		wire [31:0] s4_iv_sat = f_sat_sl(s4_iv, s4_sat_iv_v);
		wire [31:0] s4_fl_sat = f_sat_sl(s4_fl, s4_sat_fl_v);
		wire [31:0] s4_oth_fast = {
			s4_sel_mlo_v[4] ? pr_s4[31:25] : s4_sel_mhi_v[4] ? pr_s4[63:57] : s4_other_pre[31:25],
			s4_sel_mlo_v[3] ? pr_s4[24:18] : s4_sel_mhi_v[3] ? pr_s4[56:50] : s4_other_pre[24:18],
			s4_sel_mlo_v[2] ? pr_s4[17:12] : s4_sel_mhi_v[2] ? pr_s4[49:44] : s4_other_pre[17:12],
			s4_sel_mlo_v[1] ? pr_s4[11:6]  : s4_sel_mhi_v[1] ? pr_s4[43:38] : s4_other_pre[11:6],
			s4_sel_mlo_v[0] ? pr_s4[5:0]   : s4_sel_mhi_v[0] ? pr_s4[37:32] : s4_other_pre[5:0]
		};
		wire [4:0]  s4_sel_oth_v = ~(s4_sel_iv_v | s4_sel_fl_v);
		wire [31:0] s4_other = {
			({7{s4_sel_iv_v[4]}} & s4_iv_sat[31:25]) | ({7{s4_sel_fl_v[4]}} & s4_fl_sat[31:25]) | ({7{s4_sel_oth_v[4]}} & s4_oth_fast[31:25]),
			({7{s4_sel_iv_v[3]}} & s4_iv_sat[24:18]) | ({7{s4_sel_fl_v[3]}} & s4_fl_sat[24:18]) | ({7{s4_sel_oth_v[3]}} & s4_oth_fast[24:18]),
			({6{s4_sel_iv_v[2]}} & s4_iv_sat[17:12]) | ({6{s4_sel_fl_v[2]}} & s4_fl_sat[17:12]) | ({6{s4_sel_oth_v[2]}} & s4_oth_fast[17:12]),
			({6{s4_sel_iv_v[1]}} & s4_iv_sat[11:6])  | ({6{s4_sel_fl_v[1]}} & s4_fl_sat[11:6])  | ({6{s4_sel_oth_v[1]}} & s4_oth_fast[11:6]),
			({6{s4_sel_iv_v[0]}} & s4_iv_sat[5:0])   | ({6{s4_sel_fl_v[0]}} & s4_fl_sat[5:0])   | ({6{s4_sel_oth_v[0]}} & s4_oth_fast[5:0])
		};
		wire unused_s4_op_chk = ^s4_op;

		/* Precompute exponent base (ab + adj - 175) and 16-bit block non-zero in Stage 4 for LAT >= 6 */
		wire [11:0] s4_t1, s4_exp_base;
		wire [1:0] fma_carry_unused4_exp;
		am_add #(.W(12)) u_fma_s4_t1 (.a(s4_ab), .b(s4_adj), .ci(1'b0), .s(s4_t1), .co(fma_carry_unused4_exp[0]));
		am_sub #(.W(12)) u_fma_s4_base (.a(s4_t1), .b(12'd175), .bi(1'b0), .d(s4_exp_base), .bo(fma_carry_unused4_exp[1]));

		/* Stage 4: Precompute s5_msb thresholds in parallel with u_fma_s4_base so Stage 5 comparisons avoid waiting for u_fma_er.
		 * s5_er = s5_exp_base + s5_msb >= K  <=>  s5_msb >= K - s5_exp_base = (K + 175) - s4_t1.
		 * Note: s5_msb <= U  <=>  !(s5_msb >= U + 1). */
		wire [11:0] s4_thr_ge1_0_w, s4_thr_ge1_1_w, s4_thr_ovf_0_w, s4_thr_ovf_1_w, s4_thr_udf0_p1_w, s4_thr_udf1_p1_w;
		wire [5:0]  fma_thr_bo_unused;
`ifdef SYNTH_KINTEX_ULTRASCALE
		/* 3:2 CSA + 12b add for (K+2) + (~s4_ab) + (~s4_adj) -> single CARRY8 depth */
		wire [11:0] s4_nab = ~s4_ab;
		wire [11:0] s4_nadj = ~s4_adj;
		wire [11:0] s4_csa_p = s4_nab ^ s4_nadj;
		wire [11:0] s4_csa_g = s4_nab & s4_nadj;
		localparam [11:0] THR_K0 = 12'd304;
		localparam [11:0] THR_K1 = 12'd303;
		localparam [11:0] THR_K2 = 12'd432;
		localparam [11:0] THR_K3 = 12'd431;
		localparam [11:0] THR_K4 = 12'd178;
		localparam [11:0] THR_K5 = 12'd177;
		wire [11:0] s4_k0_s = s4_csa_p ^ THR_K0;
		wire [11:0] s4_k0_c = {((s4_csa_p[10:0] & THR_K0[10:0]) | s4_csa_g[10:0]), 1'b0};
		wire [11:0] s4_k1_s = s4_csa_p ^ THR_K1;
		wire [11:0] s4_k1_c = {((s4_csa_p[10:0] & THR_K1[10:0]) | s4_csa_g[10:0]), 1'b0};
		wire [11:0] s4_k2_s = s4_csa_p ^ THR_K2;
		wire [11:0] s4_k2_c = {((s4_csa_p[10:0] & THR_K2[10:0]) | s4_csa_g[10:0]), 1'b0};
		wire [11:0] s4_k3_s = s4_csa_p ^ THR_K3;
		wire [11:0] s4_k3_c = {((s4_csa_p[10:0] & THR_K3[10:0]) | s4_csa_g[10:0]), 1'b0};
		wire [11:0] s4_k4_s = s4_csa_p ^ THR_K4;
		wire [11:0] s4_k4_c = {((s4_csa_p[10:0] & THR_K4[10:0]) | s4_csa_g[10:0]), 1'b0};
		wire [11:0] s4_k5_s = s4_csa_p ^ THR_K5;
		wire [11:0] s4_k5_c = {((s4_csa_p[10:0] & THR_K5[10:0]) | s4_csa_g[10:0]), 1'b0};
		am_add #(.W(12)) u_fma_t_ge1_0 (.a(s4_k0_s), .b(s4_k0_c), .ci(1'b0), .s(s4_thr_ge1_0_w),   .co(fma_thr_bo_unused[0]));
		am_add #(.W(12)) u_fma_t_ge1_1 (.a(s4_k1_s), .b(s4_k1_c), .ci(1'b0), .s(s4_thr_ge1_1_w),   .co(fma_thr_bo_unused[1]));
		am_add #(.W(12)) u_fma_t_ovf_0 (.a(s4_k2_s), .b(s4_k2_c), .ci(1'b0), .s(s4_thr_ovf_0_w),   .co(fma_thr_bo_unused[2]));
		am_add #(.W(12)) u_fma_t_ovf_1 (.a(s4_k3_s), .b(s4_k3_c), .ci(1'b0), .s(s4_thr_ovf_1_w),   .co(fma_thr_bo_unused[3]));
		am_add #(.W(12)) u_fma_t_udf_0 (.a(s4_k4_s), .b(s4_k4_c), .ci(1'b0), .s(s4_thr_udf0_p1_w), .co(fma_thr_bo_unused[4]));
		am_add #(.W(12)) u_fma_t_udf_1 (.a(s4_k5_s), .b(s4_k5_c), .ci(1'b0), .s(s4_thr_udf1_p1_w), .co(fma_thr_bo_unused[5]));
`else
		am_sub #(.W(12)) u_fma_t_ge1_0 (.a(12'd302), .b(s4_t1), .bi(1'b0), .d(s4_thr_ge1_0_w),   .bo(fma_thr_bo_unused[0]));
		am_sub #(.W(12)) u_fma_t_ge1_1 (.a(12'd301), .b(s4_t1), .bi(1'b0), .d(s4_thr_ge1_1_w),   .bo(fma_thr_bo_unused[1]));
		am_sub #(.W(12)) u_fma_t_ovf_0 (.a(12'd430), .b(s4_t1), .bi(1'b0), .d(s4_thr_ovf_0_w),   .bo(fma_thr_bo_unused[2]));
		am_sub #(.W(12)) u_fma_t_ovf_1 (.a(12'd429), .b(s4_t1), .bi(1'b0), .d(s4_thr_ovf_1_w),   .bo(fma_thr_bo_unused[3]));
		am_sub #(.W(12)) u_fma_t_udf_0 (.a(12'd176), .b(s4_t1), .bi(1'b0), .d(s4_thr_udf0_p1_w), .bo(fma_thr_bo_unused[4]));
		am_sub #(.W(12)) u_fma_t_udf_1 (.a(12'd175), .b(s4_t1), .bi(1'b0), .d(s4_thr_udf1_p1_w), .bo(fma_thr_bo_unused[5]));
`endif
		wire [27:0] s4_td_ge1_0_w   = f_enc_thr(s4_thr_ge1_0_w);
		wire [27:0] s4_td_ge1_1_w   = f_enc_thr(s4_thr_ge1_1_w);
		wire [27:0] s4_td_ovf_0_w   = f_enc_thr(s4_thr_ovf_0_w);
		wire [27:0] s4_td_ovf_1_w   = f_enc_thr(s4_thr_ovf_1_w);
		wire [27:0] s4_td_udf0_p1_w = f_enc_thr(s4_thr_udf0_p1_w);
		wire [27:0] s4_td_udf1_p1_w = f_enc_thr(s4_thr_udf1_p1_w);

		/* --- Stage 5: Pipeline match & LOD/Norm for LAT >= 6 --- */
		reg [31:0] s5_rs_other;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s5_fma, s5_flt;
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s5_fma_v, s5_spec_v, s5_sat_v;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s5_sat, s5_sat_b, s5_sat_c;

		(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] s5_win_blk0;
		(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] s5_win_blk1;
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* keep = "true", equivalent_register_removal = "no" *)
`endif
		reg [39:0] s5_win_blk2, s5_win_blk3;
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* keep = "true", equivalent_register_removal = "no" *)
`endif
		reg [36:0] s5_win_blk4;
		(* keep = "true", equivalent_register_removal = "no" *) reg [76:0] s5_sum_b_lo, s5_sum_b_hi, s5_sum_ctl, s5_sum_st, s5_sum_thr;
`ifdef SYNTH_KINTEX_ULTRASCALE
		(* keep = "true", equivalent_register_removal = "no" *) reg [76:0] s5_sum_thr0, s5_sum_thr1;
`endif
		reg        s5_sr;
		reg [7:0]  s5_exp_base;
		reg [27:0] s5_td_ge1_0, s5_td_ge1_1, s5_td_ovf_0, s5_td_ovf_1, s5_td_udf0_p1, s5_td_udf1_p1;
		reg [2:0]  s5_rm;
		reg        s5_rdn;
		(* keep = "true", equivalent_register_removal = "no" *) reg        s5_spec_hit;
		reg [31:0] s5_spec_res;

		wire [31:0] s4_spec_sat_w = f_sat_sl(s4_spec_res, s4_sat_spec_v);

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s5_rs_other    <= 32'd0;
				s5_fma         <= 1'b0;
				s5_fma_v       <= 5'd0;
				s5_sat         <= 1'b0;
				s5_sat_b       <= 1'b0;
				s5_sat_c       <= 1'b0;
				s5_sat_v       <= 5'd0;
				s5_flt         <= 1'b0;
				s5_win_blk0    <= 16'd0;
				s5_win_blk1    <= 32'd0;
				s5_win_blk2    <= 40'd0;
				s5_win_blk3    <= 40'd0;
				s5_win_blk4    <= 37'd0;
				s5_sum_b_lo    <= 77'd0;
				s5_sum_b_hi    <= 77'd0;
				s5_sum_ctl     <= 77'd0;
				s5_sum_st      <= 77'd0;
				s5_sum_thr     <= 77'd0;
`ifdef SYNTH_KINTEX_ULTRASCALE
				s5_sum_thr0    <= 77'd0;
				s5_sum_thr1    <= 77'd0;
`endif
				s5_sr          <= 1'b0;
				s5_exp_base    <= 8'd0;
				s5_td_ge1_0    <= 28'd0;
				s5_td_ge1_1    <= 28'd0;
				s5_td_ovf_0    <= 28'd0;
				s5_td_ovf_1    <= 28'd0;
				s5_td_udf0_p1  <= 28'd0;
				s5_td_udf1_p1  <= 28'd0;
				s5_rm          <= 3'd0;
				s5_rdn         <= 1'b0;
				s5_spec_hit    <= 1'b0;
				s5_spec_v      <= 5'd0;
				s5_spec_res    <= 32'd0;
			end else if (en) begin
				s5_rs_other    <= s4_other;
				s5_fma         <= s4_fma;
				s5_fma_v       <= {5{s4_fma}};
				s5_sat         <= s4_sat;
				s5_sat_b       <= s4_sat;
				s5_sat_c       <= s4_sat;
				s5_sat_v       <= s4_sat_spec_v;
				s5_flt         <= s4_is_flt;
				s5_win_blk0    <= s4_sum[15:0];
				s5_win_blk1    <= s4_sum[31:0];
				s5_win_blk2    <= s4_sum[47:8];
				s5_win_blk3    <= s4_sum[63:24];
				s5_win_blk4    <= s4_sum[76:40];
				s5_sum_b_lo    <= s4_sum;
				s5_sum_b_hi    <= s4_sum;
				s5_sum_ctl     <= s4_sum;
				s5_sum_st      <= s4_sum;
				s5_sum_thr     <= s4_sum;
`ifdef SYNTH_KINTEX_ULTRASCALE
				s5_sum_thr0    <= s4_sum;
				s5_sum_thr1    <= s4_sum;
`endif
				s5_sr          <= s4_sr;
				s5_exp_base    <= s4_exp_base[7:0];
				s5_td_ge1_0    <= s4_td_ge1_0_w;
				s5_td_ge1_1    <= s4_td_ge1_1_w;
				s5_td_ovf_0    <= s4_td_ovf_0_w;
				s5_td_ovf_1    <= s4_td_ovf_1_w;
				s5_td_udf0_p1  <= s4_td_udf0_p1_w;
				s5_td_udf1_p1  <= s4_td_udf1_p1_w;
				s5_rm          <= s4_rr;
				s5_rdn         <= s4_rdn;
				s5_spec_hit    <= s4_spec_hit;
				s5_spec_v      <= {5{s4_spec_hit}};
				s5_spec_res    <= s4_spec_sat_w;
			end
		end

		/* Stage 5: Hierarchical LOD, Normalization, Exponent for LAT >= 6 */

		/* Parallel 16-bit prefix LOD per block with isolated low/hi/ctl/st/thr FF banks (<= 13 cmos3, FO <= 16) */
		wire [79:0] blk_lo_all  = {{3'd0, s5_sum_b_lo[76:64]}, s5_sum_b_lo[63:0]};
		wire [79:0] blk_hi_all  = {{3'd0, s5_sum_b_hi[76:64]}, s5_sum_b_hi[63:0]};
		wire [79:0] blk_ctl_all = {{3'd0, s5_sum_ctl[76:64]},  s5_sum_ctl[63:0]};
		wire [79:0] blk_st_all  = {{3'd0, s5_sum_st[76:64]},   s5_sum_st[63:0]};
		wire [79:0] blk_thr_all  = {{3'd0, s5_sum_thr[76:64]},  s5_sum_thr[63:0]};
`ifdef SYNTH_KINTEX_ULTRASCALE
		wire [79:0] blk_thr0_all = {{3'd0, s5_sum_thr0[76:64]}, s5_sum_thr0[63:0]};
		wire [79:0] blk_thr1_all = {{3'd0, s5_sum_thr1[76:64]}, s5_sum_thr1[63:0]};
		wire [4:0]  s5_blk_nz_thr0, s5_blk_nz_thr1;
`endif

		wire [19:0] blk_s_hi, blk_s_lo;
		wire [4:0]  s5_blk_nz_ctl, s5_blk_nz_lo, s5_blk_nz_hi, s5_blk_nz_thr;
		wire [19:0] blk_sub_msb;
		wire [12:0] blk_sh_lo [0:4];
		wire [11:0] blk_sh_hi [0:4];
		wire [39:0] win_blk [0:4];
		assign win_blk[4] = {3'b000, s5_win_blk4};
		assign win_blk[3] = s5_win_blk3;
		assign win_blk[2] = s5_win_blk2;
		assign win_blk[1] = {s5_win_blk1, 8'd0};
		assign win_blk[0] = {s5_win_blk0, 24'd0};

		genvar gb5, gk5;
		for (gb5 = 0; gb5 < 5; gb5 = gb5 + 1) begin : g_blk5
			wire [15:0] bin_c  = blk_ctl_all[gb5*16 +: 16];
			wire [15:0] bin_lo = blk_lo_all[gb5*16 +: 16];
			wire [15:0] bin_hi = blk_hi_all[gb5*16 +: 16];
			wire [15:0] bin_th  = blk_thr_all[gb5*16 +: 16];
`ifdef SYNTH_KINTEX_ULTRASCALE
			wire [15:0] bin_th0 = blk_thr0_all[gb5*16 +: 16];
			wire [15:0] bin_th1 = blk_thr1_all[gb5*16 +: 16];
`endif
			wire [39:0] wcur   = win_blk[gb5];

			wire [3:0] nib_nz_c  = {|bin_c[15:12],  |bin_c[11:8],  |bin_c[7:4],  |bin_c[3:0]};
			wire [3:0] nib_nz_lo = {|bin_lo[15:12], |bin_lo[11:8], |bin_lo[7:4], |bin_lo[3:0]};
			wire [3:0] nib_nz_hi = {|bin_hi[15:12], |bin_hi[11:8], |bin_hi[7:4], |bin_hi[3:0]};
			wire [3:0] b_shi_c  = {nib_nz_c[3],  nib_nz_c[2]  & ~nib_nz_c[3],  nib_nz_c[1]  & ~|nib_nz_c[3:2],  nib_nz_c[0]  & ~|nib_nz_c[3:1]};
			wire [3:0] b_shi_lo = {nib_nz_lo[3], nib_nz_lo[2] & ~nib_nz_lo[3], nib_nz_lo[1] & ~|nib_nz_lo[3:2], nib_nz_lo[0] & ~|nib_nz_lo[3:1]};
			wire [3:0] b_shi_hi = {nib_nz_hi[3], nib_nz_hi[2] & ~nib_nz_hi[3], nib_nz_hi[1] & ~|nib_nz_hi[3:2], nib_nz_hi[0] & ~|nib_nz_hi[3:1]};

			wire [3:0] l1h_c3  = {bin_c[15],  bin_c[14]  & ~bin_c[15],  bin_c[13]  & ~|bin_c[15:14],  bin_c[12]  & ~|bin_c[15:13]};
			wire [3:0] l1h_c2  = {bin_c[11],  bin_c[10]  & ~bin_c[11],  bin_c[9]   & ~|bin_c[11:10],  bin_c[8]   & ~|bin_c[11:9]};
			wire [3:0] l1h_c1  = {bin_c[7],   bin_c[6]   & ~bin_c[7],   bin_c[5]   & ~|bin_c[7:6],    bin_c[4]   & ~|bin_c[7:5]};
			wire [3:0] l1h_c0  = {bin_c[3],   bin_c[2]   & ~bin_c[3],   bin_c[1]   & ~|bin_c[3:2],    bin_c[0]   & ~|bin_c[3:1]};

			wire [3:0] l1h_lo3 = {bin_lo[15], bin_lo[14] & ~bin_lo[15], bin_lo[13] & ~|bin_lo[15:14], bin_lo[12] & ~|bin_lo[15:13]};
			wire [3:0] l1h_lo2 = {bin_lo[11], bin_lo[10] & ~bin_lo[11], bin_lo[9]  & ~|bin_lo[11:10], bin_lo[8]  & ~|bin_lo[11:9]};
			wire [3:0] l1h_lo1 = {bin_lo[7],  bin_lo[6]  & ~bin_lo[7],  bin_lo[5]  & ~|bin_lo[7:6],   bin_lo[4]  & ~|bin_lo[7:5]};
			wire [3:0] l1h_lo0 = {bin_lo[3],  bin_lo[2]  & ~bin_lo[3],  bin_lo[1]  & ~|bin_lo[3:2],   bin_lo[0]  & ~|bin_lo[3:1]};

			wire [3:0] l1h_hi3 = {bin_hi[15], bin_hi[14] & ~bin_hi[15], bin_hi[13] & ~|bin_hi[15:14], bin_hi[12] & ~|bin_hi[15:13]};
			wire [3:0] l1h_hi2 = {bin_hi[11], bin_hi[10] & ~bin_hi[11], bin_hi[9]  & ~|bin_hi[11:10], bin_hi[8]  & ~|bin_hi[11:9]};
			wire [3:0] l1h_hi1 = {bin_hi[7],  bin_hi[6]  & ~bin_hi[7],  bin_hi[5]  & ~|bin_hi[7:6],   bin_hi[4]  & ~|bin_hi[7:5]};
			wire [3:0] l1h_hi0 = {bin_hi[3],  bin_hi[2]  & ~bin_hi[3],  bin_hi[1]  & ~|bin_hi[3:2],   bin_hi[0]  & ~|bin_hi[3:1]};

			assign blk_s_hi[gb5*4 +: 4] = b_shi_c;
			assign blk_s_lo[gb5*4 +: 4] =
				({4{b_shi_c[3]}} & l1h_c3) |
				({4{b_shi_c[2]}} & l1h_c2) |
				({4{b_shi_c[1]}} & l1h_c1) |
				({4{b_shi_c[0]}} & l1h_c0);
			assign s5_blk_nz_ctl[gb5] = |nib_nz_c;
			assign s5_blk_nz_lo[gb5]  = |nib_nz_lo;
			assign s5_blk_nz_hi[gb5]  = |nib_nz_hi;
			assign s5_blk_nz_thr[gb5]  = |bin_th;
`ifdef SYNTH_KINTEX_ULTRASCALE
			assign s5_blk_nz_thr0[gb5] = |bin_th0;
			assign s5_blk_nz_thr1[gb5] = |bin_th1;
`endif

			wire [1:0] nib_m3 = {|bin_c[15:14], bin_c[15] | (!bin_c[14] & bin_c[13])};
			wire [1:0] nib_m2 = {|bin_c[11:10], bin_c[11] | (!bin_c[10] & bin_c[9])};
			wire [1:0] nib_m1 = {|bin_c[7:6],   bin_c[7]  | (!bin_c[6]  & bin_c[5])};
			wire [1:0] nib_m0 = {|bin_c[3:2],   bin_c[3]  | (!bin_c[2]  & bin_c[1])};
			wire [1:0] sms_hi = {nib_nz_c[3] | nib_nz_c[2], nib_nz_c[3] | (!nib_nz_c[2] & nib_nz_c[1])};
			wire [1:0] sms_lo = nib_nz_c[3] ? nib_m3 : nib_nz_c[2] ? nib_m2 : nib_nz_c[1] ? nib_m1 : nib_m0;
			assign blk_sub_msb[gb5*4 +: 4] = {sms_hi, sms_lo};

`ifdef SYNTH_KINTEX_ULTRASCALE
			for (gk5 = 0; gk5 < 13; gk5 = gk5 + 1) begin : g_wnib_lo
				wire wn3 = bin_lo[15] ? wcur[gk5 + 15] : bin_lo[14] ? wcur[gk5 + 14] : (bin_lo[13] ? wcur[gk5 + 13] : wcur[gk5 + 12]);
				wire wn2 = bin_lo[11] ? wcur[gk5 + 11] : bin_lo[10] ? wcur[gk5 + 10] : (bin_lo[9]  ? wcur[gk5 + 9]  : wcur[gk5 + 8]);
				wire wn1 = bin_lo[7]  ? wcur[gk5 + 7]  : bin_lo[6]  ? wcur[gk5 + 6]  : (bin_lo[5]  ? wcur[gk5 + 5]  : wcur[gk5 + 4]);
				wire wn0 = bin_lo[3]  ? wcur[gk5 + 3]  : bin_lo[2]  ? wcur[gk5 + 2]  : (bin_lo[1]  ? wcur[gk5 + 1]  : wcur[gk5]);
				assign blk_sh_lo[gb5][gk5] = nib_nz_lo[3] ? wn3 : nib_nz_lo[2] ? wn2 : (nib_nz_lo[1] ? wn1 : wn0);
			end
			for (gk5 = 0; gk5 < 12; gk5 = gk5 + 1) begin : g_wnib_hi
				localparam integer WO = gk5 + 13;
				wire wn3h = bin_hi[15] ? wcur[WO + 15] : bin_hi[14] ? wcur[WO + 14] : (bin_hi[13] ? wcur[WO + 13] : wcur[WO + 12]);
				wire wn2h = bin_hi[11] ? wcur[WO + 11] : bin_hi[10] ? wcur[WO + 10] : (bin_hi[9]  ? wcur[WO + 9]  : wcur[WO + 8]);
				wire wn1h = bin_hi[7]  ? wcur[WO + 7]  : bin_hi[6]  ? wcur[WO + 6]  : (bin_hi[5]  ? wcur[WO + 5]  : wcur[WO + 4]);
				wire wn0h = bin_hi[3]  ? wcur[WO + 3]  : bin_hi[2]  ? wcur[WO + 2]  : (bin_hi[1]  ? wcur[WO + 1]  : wcur[WO]);
				assign blk_sh_hi[gb5][gk5] = nib_nz_hi[3] ? wn3h : nib_nz_hi[2] ? wn2h : (nib_nz_hi[1] ? wn1h : wn0h);
			end
`else
			wire [12:0] wnib3_lo, wnib2_lo, wnib1_lo, wnib0_lo;
			for (gk5 = 0; gk5 < 13; gk5 = gk5 + 1) begin : g_wnib_lo
				assign wnib3_lo[gk5] = (l1h_lo3[3] & wcur[gk5 + 15]) | (l1h_lo3[2] & wcur[gk5 + 14]) | (l1h_lo3[1] & wcur[gk5 + 13]) | (l1h_lo3[0] & wcur[gk5 + 12]);
				assign wnib2_lo[gk5] = (l1h_lo2[3] & wcur[gk5 + 11]) | (l1h_lo2[2] & wcur[gk5 + 10]) | (l1h_lo2[1] & wcur[gk5 + 9])  | (l1h_lo2[0] & wcur[gk5 + 8]);
				assign wnib1_lo[gk5] = (l1h_lo1[3] & wcur[gk5 + 7])  | (l1h_lo1[2] & wcur[gk5 + 6])  | (l1h_lo1[1] & wcur[gk5 + 5])  | (l1h_lo1[0] & wcur[gk5 + 4]);
				assign wnib0_lo[gk5] = (l1h_lo0[3] & wcur[gk5 + 3])  | (l1h_lo0[2] & wcur[gk5 + 2])  | (l1h_lo0[1] & wcur[gk5 + 1])  | (l1h_lo0[0] & wcur[gk5]);
				assign blk_sh_lo[gb5][gk5] = (b_shi_lo[3] & wnib3_lo[gk5]) | (b_shi_lo[2] & wnib2_lo[gk5]) | (b_shi_lo[1] & wnib1_lo[gk5]) | (b_shi_lo[0] & wnib0_lo[gk5]);
			end
			wire [11:0] wnib3_hi, wnib2_hi, wnib1_hi, wnib0_hi;
			for (gk5 = 0; gk5 < 12; gk5 = gk5 + 1) begin : g_wnib_hi
				localparam integer WO = gk5 + 13;
				assign wnib3_hi[gk5] = (l1h_hi3[3] & wcur[WO + 15]) | (l1h_hi3[2] & wcur[WO + 14]) | (l1h_hi3[1] & wcur[WO + 13]) | (l1h_hi3[0] & wcur[WO + 12]);
				assign wnib2_hi[gk5] = (l1h_hi2[3] & wcur[WO + 11]) | (l1h_hi2[2] & wcur[WO + 10]) | (l1h_hi2[1] & wcur[WO + 9])  | (l1h_hi2[0] & wcur[WO + 8]);
				assign wnib1_hi[gk5] = (l1h_hi1[3] & wcur[WO + 7])  | (l1h_hi1[2] & wcur[WO + 6])  | (l1h_hi1[1] & wcur[WO + 5])  | (l1h_hi1[0] & wcur[WO + 4]);
				assign wnib0_hi[gk5] = (l1h_hi0[3] & wcur[WO + 3])  | (l1h_hi0[2] & wcur[WO + 2])  | (l1h_hi0[1] & wcur[WO + 1])  | (l1h_hi0[0] & wcur[WO]);
				assign blk_sh_hi[gb5][gk5] = (b_shi_hi[3] & wnib3_hi[gk5]) | (b_shi_hi[2] & wnib2_hi[gk5]) | (b_shi_hi[1] & wnib1_hi[gk5]) | (b_shi_hi[0] & wnib0_hi[gk5]);
			end
`endif
		end

		wire [4:0] top_blk_1h = {
			s5_blk_nz_ctl[4],
			s5_blk_nz_ctl[3] & ~s5_blk_nz_ctl[4],
			s5_blk_nz_ctl[2] & ~|s5_blk_nz_ctl[4:3],
			s5_blk_nz_ctl[1] & ~|s5_blk_nz_ctl[4:2],
			~|s5_blk_nz_ctl[4:1]
		};
		wire [4:0] top_blk_1h_lo = {
			s5_blk_nz_lo[4],
			s5_blk_nz_lo[3] & ~s5_blk_nz_lo[4],
			s5_blk_nz_lo[2] & ~|s5_blk_nz_lo[4:3],
			s5_blk_nz_lo[1] & ~|s5_blk_nz_lo[4:2],
			~|s5_blk_nz_lo[4:1]
		};
		wire [4:0] top_blk_1h_hi = {
			s5_blk_nz_hi[4],
			s5_blk_nz_hi[3] & ~s5_blk_nz_hi[4],
			s5_blk_nz_hi[2] & ~|s5_blk_nz_hi[4:3],
			s5_blk_nz_hi[1] & ~|s5_blk_nz_hi[4:2],
			~|s5_blk_nz_hi[4:1]
		};
		wire [2:0] s5_top_blk = {
			top_blk_1h[4],
			top_blk_1h[3] | top_blk_1h[2],
			top_blk_1h[3] | top_blk_1h[1]
		};
		wire s5_sum_nz = |s5_blk_nz_ctl;

		wire [3:0] s5_sub_msb =
			({4{top_blk_1h[4]}} & blk_sub_msb[19:16]) |
			({4{top_blk_1h[3]}} & blk_sub_msb[15:12]) |
			({4{top_blk_1h[2]}} & blk_sub_msb[11:8])  |
			({4{top_blk_1h[1]}} & blk_sub_msb[7:4])   |
			({4{top_blk_1h[0]}} & blk_sub_msb[3:0]);

		wire [6:0] s5_msb = {s5_top_blk, s5_sub_msb};

`ifdef SYNTH_KINTEX_ULTRASCALE
		wire [12:0] s5_win_43_lo  = s5_blk_nz_lo[4] ? blk_sh_lo[4] : blk_sh_lo[3];
		wire [12:0] s5_win_21_lo  = s5_blk_nz_lo[2] ? blk_sh_lo[2] : blk_sh_lo[1];
		wire        s5_sel_43_lo  = s5_blk_nz_lo[4] | s5_blk_nz_lo[3];
		wire        s5_sel_21_lo  = s5_blk_nz_lo[2] | s5_blk_nz_lo[1];
		wire [12:0] s5_win_210_lo = s5_sel_21_lo ? s5_win_21_lo : blk_sh_lo[0];
		wire [11:0] s5_win_43_hi  = s5_blk_nz_hi[4] ? blk_sh_hi[4] : blk_sh_hi[3];
		wire [11:0] s5_win_21_hi  = s5_blk_nz_hi[2] ? blk_sh_hi[2] : blk_sh_hi[1];
		wire        s5_sel_43_hi  = s5_blk_nz_hi[4] | s5_blk_nz_hi[3];
		wire        s5_sel_21_hi  = s5_blk_nz_hi[2] | s5_blk_nz_hi[1];
		wire [11:0] s5_win_210_hi = s5_sel_21_hi ? s5_win_21_hi : blk_sh_hi[0];
		wire [24:0] s5_win_top    = {s5_sel_43_hi ? s5_win_43_hi : s5_win_210_hi, s5_sel_43_lo ? s5_win_43_lo : s5_win_210_lo};
`else
		wire [12:0] s5_win_34_lo = ({13{top_blk_1h_lo[4]}} & blk_sh_lo[4]) | ({13{top_blk_1h_lo[3]}} & blk_sh_lo[3]);
		wire [12:0] s5_win_12_lo = ({13{top_blk_1h_lo[2]}} & blk_sh_lo[2]) | ({13{top_blk_1h_lo[1]}} & blk_sh_lo[1]);
		wire [12:0] s5_win_0_lo  = ({13{top_blk_1h_lo[0]}} & blk_sh_lo[0]);
		wire [11:0] s5_win_34_hi = ({12{top_blk_1h_hi[4]}} & blk_sh_hi[4]) | ({12{top_blk_1h_hi[3]}} & blk_sh_hi[3]);
		wire [11:0] s5_win_12_hi = ({12{top_blk_1h_hi[2]}} & blk_sh_hi[2]) | ({12{top_blk_1h_hi[1]}} & blk_sh_hi[1]);
		wire [11:0] s5_win_0_hi  = ({12{top_blk_1h_hi[0]}} & blk_sh_hi[0]);
		wire [24:0] s5_win_top   = {(s5_win_34_hi | s5_win_12_hi) | s5_win_0_hi, (s5_win_34_lo | s5_win_12_lo) | s5_win_0_lo};
`endif

		wire [23:0] s5_m = s5_win_top[24:1];
		wire s5_g = s5_win_top[0];

		/* Speculative per-block exponent addition in parallel with top_blk_1h selection */
		wire [4:0] blk_st_nz;
		wire [7:0] blk_er [0:4];
		wire [7:0] blk_er_p1 [0:4];
		wire [4:0] er_hi_co_unused0, er_hi_co_unused1;
		for (gb5 = 0; gb5 < 5; gb5 = gb5 + 1) begin : g_er5
			wire [15:0] ebin = blk_st_all[gb5*16 +: 16];
			wire [3:0] enib = {|ebin[15:12], |ebin[11:8], |ebin[7:4], |ebin[3:0]};
			assign blk_st_nz[gb5] = |enib;
			wire [1:0] em3 = {|ebin[15:14], ebin[15] | (!ebin[14] & ebin[13])};
			wire [1:0] em2 = {|ebin[11:10], ebin[11] | (!ebin[10] & ebin[9])};
			wire [1:0] em1 = {|ebin[7:6],   ebin[7]  | (!ebin[6]  & ebin[5])};
			wire [1:0] em0 = {|ebin[3:2],   ebin[3]  | (!ebin[2]  & ebin[1])};
			wire [3:0] esms = {
				enib[3] | enib[2],
				enib[3] | (!enib[2] & enib[1]),
				enib[3] ? em3 : enib[2] ? em2 : enib[1] ? em1 : em0
			};
			wire [3:0] er_lo0_b, er_lo1_b, er_hi_k, er_hi_kp1;
			wire er_c0_b, er_c1_b;
			am_add #(.W(4)) u_fma_er_lo0 (.a(s5_exp_base[3:0]), .b(esms), .ci(1'b0), .s(er_lo0_b), .co(er_c0_b));
			am_add #(.W(4)) u_fma_er_lo1 (.a(s5_exp_base[3:0]), .b(esms), .ci(1'b1), .s(er_lo1_b), .co(er_c1_b));
			am_add #(.W(4)) u_fma_er_hk  (.a(s5_exp_base[7:4]), .b(gb5[3:0]),     .ci(1'b0), .s(er_hi_k),   .co(er_hi_co_unused0[gb5]));
			am_add #(.W(4)) u_fma_er_hkp (.a(s5_exp_base[7:4]), .b(gb5[3:0]),     .ci(1'b1), .s(er_hi_kp1), .co(er_hi_co_unused1[gb5]));
			assign blk_er[gb5]    = {er_c0_b ? er_hi_kp1 : er_hi_k, er_lo0_b};
			assign blk_er_p1[gb5] = {er_c1_b ? er_hi_kp1 : er_hi_k, er_lo1_b};
		end
		wire [4:0] top_blk_1h_er = {
			blk_st_nz[4],
			blk_st_nz[3] & ~blk_st_nz[4],
			blk_st_nz[2] & ~|blk_st_nz[4:3],
			blk_st_nz[1] & ~|blk_st_nz[4:2],
			~|blk_st_nz[4:1]
		};
`ifdef SYNTH_KINTEX_ULTRASCALE
		wire [7:0] ku_er_43   = blk_st_nz[4] ? blk_er[4] : blk_er[3];
		wire [7:0] ku_er_21   = blk_st_nz[2] ? blk_er[2] : blk_er[1];
		wire       ku_er_s43  = blk_st_nz[4] | blk_st_nz[3];
		wire       ku_er_s21  = blk_st_nz[2] | blk_st_nz[1];
		wire [7:0] ku_er_210  = ku_er_s21 ? ku_er_21 : blk_er[0];
		wire [7:0] s5_er      = ku_er_s43 ? ku_er_43 : ku_er_210;
		wire [7:0] ku_erp_43  = blk_st_nz[4] ? blk_er_p1[4] : blk_er_p1[3];
		wire [7:0] ku_erp_21  = blk_st_nz[2] ? blk_er_p1[2] : blk_er_p1[1];
		wire [7:0] ku_erp_210 = ku_er_s21 ? ku_erp_21 : blk_er_p1[0];
		wire [7:0] s5_er_p1   = ku_er_s43 ? ku_erp_43 : ku_erp_210;
`else
		wire [7:0] s5_er =
			({8{top_blk_1h_er[4]}} & blk_er[4]) |
			({8{top_blk_1h_er[3]}} & blk_er[3]) |
			({8{top_blk_1h_er[2]}} & blk_er[2]) |
			({8{top_blk_1h_er[1]}} & blk_er[1]) |
			({8{top_blk_1h_er[0]}} & blk_er[0]);
		wire [7:0] s5_er_p1 =
			({8{top_blk_1h_er[4]}} & blk_er_p1[4]) |
			({8{top_blk_1h_er[3]}} & blk_er_p1[3]) |
			({8{top_blk_1h_er[2]}} & blk_er_p1[2]) |
			({8{top_blk_1h_er[1]}} & blk_er_p1[1]) |
			({8{top_blk_1h_er[0]}} & blk_er_p1[0]);
`endif
		wire [9:0] fma_carry_unused5 = {er_hi_co_unused1, er_hi_co_unused0};

		/* Fast per-block prefix OR sticky computation; isolated s5_sum_st register keeps FO <= 16 */
		wire [15:0] st_pfx [0:3];
		for (gb5 = 0; gb5 < 4; gb5 = gb5 + 1) begin : g_st_pfx5
			wire [15:0] sin = blk_st_all[gb5*16 +: 16];
			wire [15:0] sp1 = sin | {sin[14:0], 1'b0};
			wire [15:0] sp2 = sp1 | {sp1[13:0], 2'd0};
			wire [15:0] sp3 = sp2 | {sp2[11:0], 4'd0};
			assign st_pfx[gb5] = sp3 | {sp3[7:0], 8'd0};
		end
		wire [15:0] st_vec [1:4];
		assign st_vec[1] = {st_pfx[0][6:0], 9'd0};
		assign st_vec[2] = {{7{blk_st_nz[0]}} | st_pfx[1][6:0], st_pfx[0][15:7]};
		assign st_vec[3] = {{7{|blk_st_nz[1:0]}} | st_pfx[2][6:0], {9{blk_st_nz[0]}} | st_pfx[1][15:7]};
		assign st_vec[4] = {3'd0, {4{blk_st_nz[2]}} | st_pfx[3][3:0], st_pfx[2][15:7]};
		wire [4:0] blk_st;
		assign blk_st[0] = 1'b0;
		for (gb5 = 1; gb5 < 5; gb5 = gb5 + 1) begin : g_bst5
			wire [3:0] s_hi = blk_s_hi[gb5*4 +: 4];
			wire [3:0] s_lo = blk_s_lo[gb5*4 +: 4];
			wire [3:0] st_nib =
				({4{s_hi[3]}} & st_vec[gb5][15:12]) |
				({4{s_hi[2]}} & st_vec[gb5][11:8])  |
				({4{s_hi[1]}} & st_vec[gb5][7:4])   |
				({4{s_hi[0]}} & st_vec[gb5][3:0]);
			if (gb5 == 4) begin : g_bst4_lo
				assign blk_st[gb5] = (|(s_lo & st_nib)) || (|blk_st_nz[1:0]);
			end else begin : g_bst_n
				assign blk_st[gb5] = |(s_lo & st_nib);
			end
		end

		/* --- Stage 6: Pipeline match & Rounding for LAT >= 6 --- */
		/* Precompute early/FF-only bypass and rounding controls in Stage 5 (keeps Stage 5 sum->m/st crisp) */
		(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]  s6_byp_0v, s6_byp_1v, s6_sat_v;
		reg [31:0] s6_bypass_val;

		reg [23:0] s6_m;
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* keep = "true", equivalent_register_removal = "no" *)
`endif
		reg        s6_g, s6_g_0, s6_g_1, s6_g_lsb, s6_m_lsb;
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* keep = "true", equivalent_register_removal = "no" *)
`endif
		reg [4:1]  s6_top_blk_v0, s6_top_blk_v1, s6_top_blk_v2, s6_top_blk_v3, s6_top_blk_v4;
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* keep = "true", equivalent_register_removal = "no" *)
`endif
		reg [4:1]  s6_blk_st_v0, s6_blk_st_v1, s6_blk_st_v2, s6_blk_st_v3, s6_blk_st_v4;
		reg [7:0]  s6_er8, s6_er_p1;
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* keep = "true", equivalent_register_removal = "no" *)
`endif
		reg [4:0]  s6_sr_v, s6_up_need_gst_v, s6_up_need_g_v, s6_up_rne_v, s6_odd_v, s6_ovf_inf_v;
`ifndef SYNTH_KINTEX_ULTRASCALE
		(* keep = "true", equivalent_register_removal = "no" *)
`endif
		reg [4:0]  s6_os_c0, s6_os_c1, s6_on_c0, s6_on_c1, s6_za_c0, s6_za_c1, s6_nm_c0, s6_nm_c1;

`ifdef SYNTH_KINTEX_ULTRASCALE
		wire s5_ge1_0_w =  f_msb_ge_td(s5_td_ge1_0,   s5_blk_nz_thr0, blk_thr0_all);
		wire s5_ge1_1_w =  f_msb_ge_td(s5_td_ge1_1,   s5_blk_nz_thr1, blk_thr1_all);
		wire s5_ovf_0_w =  f_msb_ge_td(s5_td_ovf_0,   s5_blk_nz_thr0, blk_thr0_all);
		wire s5_ovf_1_w =  f_msb_ge_td(s5_td_ovf_1,   s5_blk_nz_thr1, blk_thr1_all);
		wire s5_udf_0_w = !f_msb_ge_td(s5_td_udf0_p1, s5_blk_nz_thr0, blk_thr0_all);
		wire s5_udf_1_w = !f_msb_ge_td(s5_td_udf1_p1, s5_blk_nz_thr1, blk_thr1_all);
		wire unused_s5_thr = &{1'b0, s5_blk_nz_thr, blk_thr_all};
`else
		wire s5_ge1_0_w =  f_msb_ge_td(s5_td_ge1_0,   s5_blk_nz_thr, blk_thr_all);
		wire s5_ge1_1_w =  f_msb_ge_td(s5_td_ge1_1,   s5_blk_nz_thr, blk_thr_all);
		wire s5_ovf_0_w =  f_msb_ge_td(s5_td_ovf_0,   s5_blk_nz_thr, blk_thr_all);
		wire s5_ovf_1_w =  f_msb_ge_td(s5_td_ovf_1,   s5_blk_nz_thr, blk_thr_all);
		wire s5_udf_0_w = !f_msb_ge_td(s5_td_udf0_p1, s5_blk_nz_thr, blk_thr_all);
		wire s5_udf_1_w = !f_msb_ge_td(s5_td_udf1_p1, s5_blk_nz_thr, blk_thr_all);
`endif
		wire s5_hi_0_w  = s5_sat   ? s5_ge1_0_w : s5_ovf_0_w;
		wire s5_hi_1_w  = s5_sat_b ? s5_ge1_1_w : s5_ovf_1_w;
		wire        s5_bypass_rnd = !s5_fma || s5_spec_hit || !s5_sum_nz;
		wire [31:0] s5_z_val = {s5_sat_v[4] ? 1'b0 : s5_rdn, 31'd0};
		wire [31:0] s5_bypass_val = {
			!s5_fma_v[4] ? s5_rs_other[31:25] : s5_spec_v[4] ? s5_spec_res[31:25] : s5_z_val[31:25],
			!s5_fma_v[3] ? s5_rs_other[24:18] : s5_spec_v[3] ? s5_spec_res[24:18] : s5_z_val[24:18],
			!s5_fma_v[2] ? s5_rs_other[17:12] : s5_spec_v[2] ? s5_spec_res[17:12] : s5_z_val[17:12],
			!s5_fma_v[1] ? s5_rs_other[11:6]  : s5_spec_v[1] ? s5_spec_res[11:6]  : s5_z_val[11:6],
			!s5_fma_v[0] ? s5_rs_other[5:0]   : s5_spec_v[0] ? s5_spec_res[5:0]   : s5_z_val[5:0]
		};
		wire s5_up_need_gst = (s5_rm == 3'd2 && s5_sr) || (s5_rm == 3'd3 && !s5_sr);
		wire s5_up_need_g   = (s5_rm == 3'd4);
		wire s5_up_rne      = (s5_rm == 3'd0) || (s5_rm == 3'd7);
		wire s5_odd         = (s5_rm == 3'd5 || s5_rm == 3'd6);
		wire s5_ovf_inf     = (s5_rm == 3'd1 || s5_rm == 3'd5 || s5_rm == 3'd6 ||
		                       (s5_rm == 3'd2 && !s5_sr) || (s5_rm == 3'd3 && s5_sr));
		wire s5_os_0_w = s5_sat   && !s5_sr && s5_ge1_0_w;
		wire s5_os_1_w = s5_sat_b && !s5_sr && s5_ge1_1_w;
		wire s5_on_0_w = !s5_sat   && s5_ovf_0_w;
		wire s5_on_1_w = !s5_sat_b && s5_ovf_1_w;
		wire s5_za_0_w = (s5_sat_c && s5_sr) || s5_udf_0_w;
		wire s5_za_1_w = (s5_sat_c && s5_sr) || s5_udf_1_w;
		wire s5_en_nm  = !s5_bypass_rnd && !(s5_sat_c && s5_sr);
		wire s5_nm_0_w = s5_en_nm && !s5_udf_0_w && !s5_hi_0_w;
		wire s5_nm_1_w = s5_en_nm && !s5_udf_1_w && !s5_hi_1_w;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s6_byp_0v      <= 5'd0;
				s6_byp_1v      <= 5'd0;
				s6_bypass_val  <= 32'd0;
				s6_sat_v       <= 5'd0;
				s6_m            <= 24'd0;
				s6_g            <= 1'b0;
				s6_g_0          <= 1'b0;
				s6_g_1          <= 1'b0;
				s6_g_lsb        <= 1'b0;
				s6_m_lsb        <= 1'b0;
				s6_top_blk_v0   <= 4'd0;
				s6_top_blk_v1   <= 4'd0;
				s6_top_blk_v2   <= 4'd0;
				s6_top_blk_v3   <= 4'd0;
				s6_top_blk_v4   <= 4'd0;
				s6_blk_st_v0    <= 4'd0;
				s6_blk_st_v1    <= 4'd0;
				s6_blk_st_v2    <= 4'd0;
				s6_blk_st_v3    <= 4'd0;
				s6_blk_st_v4    <= 4'd0;
				s6_er8          <= 8'd0;
				s6_er_p1        <= 8'd0;
				s6_sr_v         <= 5'd0;
				s6_up_need_gst_v<= 5'd0;
				s6_up_need_g_v  <= 5'd0;
				s6_up_rne_v     <= 5'd0;
				s6_odd_v        <= 5'd0;
				s6_ovf_inf_v    <= 5'd0;
				s6_os_c0        <= 5'd0;
				s6_os_c1        <= 5'd0;
				s6_on_c0        <= 5'd0;
				s6_on_c1        <= 5'd0;
				s6_za_c0        <= 5'd0;
				s6_za_c1        <= 5'd0;
				s6_nm_c0        <= 5'd0;
				s6_nm_c1        <= 5'd0;
			end else if (en) begin
				s6_byp_0v      <= {5{s5_bypass_rnd}};
				s6_byp_1v      <= {5{s5_bypass_rnd}};
				s6_bypass_val  <= s5_bypass_val;
				s6_sat_v       <= {5{s5_sat}};
				s6_m            <= s5_m;
				s6_g            <= s5_g;
				s6_g_0          <= s5_g;
				s6_g_1          <= s5_g;
				s6_g_lsb        <= s5_g;
				s6_m_lsb        <= s5_m[0];
				s6_top_blk_v0   <= top_blk_1h[4:1];
				s6_top_blk_v1   <= top_blk_1h[4:1];
				s6_top_blk_v2   <= top_blk_1h[4:1];
				s6_top_blk_v3   <= top_blk_1h[4:1];
				s6_top_blk_v4   <= top_blk_1h[4:1];
				s6_blk_st_v0    <= blk_st[4:1];
				s6_blk_st_v1    <= blk_st[4:1];
				s6_blk_st_v2    <= blk_st[4:1];
				s6_blk_st_v3    <= blk_st[4:1];
				s6_blk_st_v4    <= blk_st[4:1];
				s6_er8          <= s5_er[7:0];
				s6_er_p1        <= s5_er_p1[7:0];
				s6_sr_v         <= {5{s5_sr}};
				s6_up_need_gst_v<= {5{s5_up_need_gst}};
				s6_up_need_g_v  <= {5{s5_up_need_g}};
				s6_up_rne_v     <= {5{s5_up_rne}};
				s6_odd_v        <= {5{s5_odd}};
				s6_ovf_inf_v    <= {5{s5_ovf_inf}};
				s6_os_c0        <= {5{s5_os_0_w}};
				s6_os_c1        <= {5{s5_os_1_w}};
				s6_on_c0        <= {5{s5_on_0_w}};
				s6_on_c1        <= {5{s5_on_1_w}};
				s6_za_c0        <= {5{s5_za_0_w}};
				s6_za_c1        <= {5{s5_za_1_w}};
				s6_nm_c0        <= {5{s5_nm_0_w}};
				s6_nm_c1        <= {5{s5_nm_1_w}};
			end
		end

		/* Speculative Stage 6 rounding for s6_st=0 vs s6_st=1: keeps max depth <= 12 cmos3 & FO <= 14 */
		wire [4:0] s6_st_v = {
			|(s6_top_blk_v4 & s6_blk_st_v4),
			|(s6_top_blk_v3 & s6_blk_st_v3),
			|(s6_top_blk_v2 & s6_blk_st_v2),
			|(s6_top_blk_v1 & s6_blk_st_v1),
			|(s6_top_blk_v0 & s6_blk_st_v0)
		};
		wire s6_st_top0_unused = top_blk_1h[0] & blk_st[0];
`ifdef SYNTH_KINTEX_ULTRASCALE
		wire [24:0] s6_m_p1;
		wire        s6_inc_co_unused;
		am_add #(.W(25)) u_s6_inc (.a({1'b0, s6_m}), .b(25'd1), .ci(1'b0), .s(s6_m_p1), .co(s6_inc_co_unused));
		wire        s6_m_all1 = s6_m_p1[24];
`else
		wire [5:0]  s6_g4;
		wire [6:0]  s6_p4;
		wire [23:0] s6_inc_mask;
		assign s6_p4[0] = 1'b1;
		genvar gi_s6;
		for (gi_s6 = 0; gi_s6 < 6; gi_s6 = gi_s6 + 1) begin : g_s6_inc
			assign s6_g4[gi_s6] = &s6_m[gi_s6*4 +: 4];
			assign s6_p4[gi_s6 + 1] = &s6_g4[gi_s6:0];
			assign s6_inc_mask[gi_s6*4 + 0] = s6_p4[gi_s6];
			assign s6_inc_mask[gi_s6*4 + 1] = s6_p4[gi_s6] & s6_m[gi_s6*4 + 0];
			assign s6_inc_mask[gi_s6*4 + 2] = s6_p4[gi_s6] & (&s6_m[gi_s6*4 + 1 : gi_s6*4 + 0]);
			assign s6_inc_mask[gi_s6*4 + 3] = s6_p4[gi_s6] & (&s6_m[gi_s6*4 + 2 : gi_s6*4 + 0]);
		end
		wire s6_m_all1 = s6_p4[6];
		wire [24:0] s6_m_p1 = {s6_m_all1, s6_m ^ s6_inc_mask};
`endif
		wire s6_rnd_carry_unused = s6_g;

		wire [4:0] s6_up_0v = (s6_up_need_gst_v & {5{s6_g_0}}) | (s6_up_need_g_v & {5{s6_g_0}}) | (s6_up_rne_v & {5{s6_g_0 & s6_m_lsb}});
		wire [4:0] s6_up_1v = s6_up_need_gst_v | (s6_up_need_g_v & {5{s6_g_1}}) | (s6_up_rne_v & {5{s6_g_1}});
		wire [4:0] s6_mc_0v = {5{s6_m_all1}} & s6_up_0v;
		wire [4:0] s6_mc_1v = {5{s6_m_all1}} & s6_up_1v;
		wire [2:0] s6_os_0, s6_on_0, s6_nm_0, s6_os_1, s6_on_1, s6_nm_1;
		genvar gi_s6s;
		for (gi_s6s = 0; gi_s6s < 3; gi_s6s = gi_s6s + 1) begin : g_s6_sl
			assign s6_os_0[gi_s6s] = s6_mc_0v[gi_s6s] ? s6_os_c1[gi_s6s] : s6_os_c0[gi_s6s];
			assign s6_on_0[gi_s6s] = s6_mc_0v[gi_s6s] ? s6_on_c1[gi_s6s] : s6_on_c0[gi_s6s];
			assign s6_nm_0[gi_s6s] = s6_mc_0v[gi_s6s] ? s6_nm_c1[gi_s6s] : s6_nm_c0[gi_s6s];
			assign s6_os_1[gi_s6s] = s6_mc_1v[gi_s6s] ? s6_os_c1[gi_s6s] : s6_os_c0[gi_s6s];
			assign s6_on_1[gi_s6s] = s6_mc_1v[gi_s6s] ? s6_on_c1[gi_s6s] : s6_on_c0[gi_s6s];
			assign s6_nm_1[gi_s6s] = s6_mc_1v[gi_s6s] ? s6_nm_c1[gi_s6s] : s6_nm_c0[gi_s6s];
		end
		wire [17:0] s6_mr_0_lo = {
			s6_up_0v[2] ? s6_m_p1[17:15] : s6_m[17:15],
			s6_up_0v[1] ? s6_m_p1[14:9]  : s6_m[14:9],
			s6_up_0v[0] ? s6_m_p1[8:1]   : s6_m[8:1],
			s6_mc_0v[0] ? 1'b0 : s6_odd_v[0] ? (s6_m_lsb | s6_g_lsb) : (s6_up_0v[0] ? s6_m_p1[0] : s6_m_lsb)
		};
		wire [17:0] s6_mr_1_lo = {
			s6_up_1v[2] ? s6_m_p1[17:15] : s6_m[17:15],
			s6_up_1v[1] ? s6_m_p1[14:9]  : s6_m[14:9],
			s6_up_1v[0] ? s6_m_p1[8:1]   : s6_m[8:1],
			s6_mc_1v[0] ? 1'b0 : s6_odd_v[0] ? 1'b1 : (s6_up_1v[0] ? s6_m_p1[0] : s6_m_lsb)
		};

		/* Speculate [31:23] and non-normal [22:18] for mc=0 vs mc=1 off FFs so s6_m_all1 sees only 2 mux levels */
		wire [31:25] cur0_top_c0 = s6_byp_0v[4] ? s6_bypass_val[31:25] : (s6_on_c0[4] ? {s6_sr_v[4], 6'h3F} : s6_os_c0[4] ? 7'h1F : s6_za_c0[4] ? {(s6_sat_v[4] ? 1'b0 : s6_sr_v[4]), 6'd0} : {(s6_sat_v[4] ? 1'b0 : s6_sr_v[4]), s6_er8[7:2]});
		wire [31:25] cur0_top_c1 = s6_byp_0v[4] ? s6_bypass_val[31:25] : (s6_on_c1[4] ? {s6_sr_v[4], 6'h3F} : s6_os_c1[4] ? 7'h1F : s6_za_c1[4] ? {(s6_sat_v[4] ? 1'b0 : s6_sr_v[4]), 6'd0} : {(s6_sat_v[4] ? 1'b0 : s6_sr_v[4]), s6_er_p1[7:2]});
		wire [31:25] cur1_top_c0 = s6_byp_1v[4] ? s6_bypass_val[31:25] : (s6_on_c0[4] ? {s6_sr_v[4], 6'h3F} : s6_os_c0[4] ? 7'h1F : s6_za_c0[4] ? {(s6_sat_v[4] ? 1'b0 : s6_sr_v[4]), 6'd0} : {(s6_sat_v[4] ? 1'b0 : s6_sr_v[4]), s6_er8[7:2]});
		wire [31:25] cur1_top_c1 = s6_byp_1v[4] ? s6_bypass_val[31:25] : (s6_on_c1[4] ? {s6_sr_v[4], 6'h3F} : s6_os_c1[4] ? 7'h1F : s6_za_c1[4] ? {(s6_sat_v[4] ? 1'b0 : s6_sr_v[4]), 6'd0} : {(s6_sat_v[4] ? 1'b0 : s6_sr_v[4]), s6_er_p1[7:2]});
		wire [31:25] cur0_top = s6_mc_0v[4] ? cur0_top_c1 : cur0_top_c0;
		wire [31:25] cur1_top = s6_mc_1v[4] ? cur1_top_c1 : cur1_top_c0;

		wire [24:23] cur0_e10_c0 = s6_byp_0v[3] ? s6_bypass_val[24:23] : (s6_on_c0[3] ? {1'b1, !s6_ovf_inf_v[3]} : s6_os_c0[3] ? 2'b11 : s6_za_c0[3] ? 2'b00 : s6_er8[1:0]);
		wire [24:23] cur0_e10_c1 = s6_byp_0v[3] ? s6_bypass_val[24:23] : (s6_on_c1[3] ? {1'b1, !s6_ovf_inf_v[3]} : s6_os_c1[3] ? 2'b11 : s6_za_c1[3] ? 2'b00 : s6_er_p1[1:0]);
		wire [24:23] cur1_e10_c0 = s6_byp_1v[3] ? s6_bypass_val[24:23] : (s6_on_c0[3] ? {1'b1, !s6_ovf_inf_v[3]} : s6_os_c0[3] ? 2'b11 : s6_za_c0[3] ? 2'b00 : s6_er8[1:0]);
		wire [24:23] cur1_e10_c1 = s6_byp_1v[3] ? s6_bypass_val[24:23] : (s6_on_c1[3] ? {1'b1, !s6_ovf_inf_v[3]} : s6_os_c1[3] ? 2'b11 : s6_za_c1[3] ? 2'b00 : s6_er_p1[1:0]);
		wire [24:23] cur0_e10 = s6_mc_0v[3] ? cur0_e10_c1 : cur0_e10_c0;
		wire [24:23] cur1_e10 = s6_mc_1v[3] ? cur1_e10_c1 : cur1_e10_c0;

		wire [22:18] cur0_mn_c0 = s6_byp_0v[3] ? s6_bypass_val[22:18] : (s6_on_c0[3] ? {5{s6_ovf_inf_v[3]}} : 5'd0);
		wire [22:18] cur0_mn_c1 = s6_byp_0v[3] ? s6_bypass_val[22:18] : (s6_on_c1[3] ? {5{s6_ovf_inf_v[3]}} : 5'd0);
		wire [22:18] cur1_mn_c0 = s6_byp_1v[3] ? s6_bypass_val[22:18] : (s6_on_c0[3] ? {5{s6_ovf_inf_v[3]}} : 5'd0);
		wire [22:18] cur1_mn_c1 = s6_byp_1v[3] ? s6_bypass_val[22:18] : (s6_on_c1[3] ? {5{s6_ovf_inf_v[3]}} : 5'd0);
		wire [22:18] cur_mn_0   = s6_mc_0v[3] ? cur0_mn_c1 : cur0_mn_c0;
		wire [22:18] cur_mn_1   = s6_mc_1v[3] ? cur1_mn_c1 : cur1_mn_c0;
		wire         s6_up_mhi  = s6_st_v[3] ? s6_up_1v[3] : s6_up_0v[3];
		wire [22:18] s6_mr_mhi  = s6_up_mhi ? s6_m_p1[22:18] : s6_m[22:18];
		wire [22:18] cur_m_hi   = (s6_st_v[3] ? cur_mn_1 : cur_mn_0) | ({5{s6_nm_c0[3]}} & s6_mr_mhi);

		wire [17:0] cur_rs_0_lo = {
			s6_byp_0v[2] ? s6_bypass_val[17:12] : (s6_on_0[2] ? {6{s6_ovf_inf_v[2]}} : s6_nm_0[2] ? s6_mr_0_lo[17:12] : 6'd0),
			s6_byp_0v[1] ? s6_bypass_val[11:6]  : (s6_on_0[1] ? {6{s6_ovf_inf_v[1]}} : s6_nm_0[1] ? s6_mr_0_lo[11:6]  : 6'd0),
			s6_byp_0v[0] ? s6_bypass_val[5:0]   : (s6_on_0[0] ? {6{s6_ovf_inf_v[0]}} : s6_nm_0[0] ? s6_mr_0_lo[5:0]   : 6'd0)
		};
		wire [17:0] cur_rs_1_lo = {
			s6_byp_1v[2] ? s6_bypass_val[17:12] : (s6_on_1[2] ? {6{s6_ovf_inf_v[2]}} : s6_nm_1[2] ? s6_mr_1_lo[17:12] : 6'd0),
			s6_byp_1v[1] ? s6_bypass_val[11:6]  : (s6_on_1[1] ? {6{s6_ovf_inf_v[1]}} : s6_nm_1[1] ? s6_mr_1_lo[11:6]  : 6'd0),
			s6_byp_1v[0] ? s6_bypass_val[5:0]   : (s6_on_1[0] ? {6{s6_ovf_inf_v[0]}} : s6_nm_1[0] ? s6_mr_1_lo[5:0]   : 6'd0)
		};
		wire [31:0] cur_rs = (LAT >= 6) ? {
			s6_st_v[4] ? cur1_top : cur0_top,
			s6_st_v[3] ? cur1_e10 : cur0_e10,
			cur_m_hi,
			s6_st_v[2] ? cur_rs_1_lo[17:12] : cur_rs_0_lo[17:12],
			s6_st_v[1] ? cur_rs_1_lo[11:6]  : cur_rs_0_lo[11:6],
			s6_st_v[0] ? cur_rs_1_lo[5:0]   : cur_rs_0_lo[5:0]
		} :
		                     (LAT >= 5) ? (s5_fma ? fma_r : s5_rs_other) :
		                     s4_fma ? fma_r : s4_other;
		wire [24:0] s6_mr = {2'b01, s6_mr_mhi, s6_mr_0_lo};
		wire unused_s6_odd4 = &{1'b0, s6_odd_v[4], s6_ovf_inf_v[4], s6_ovf_inf_v[0], s6_nm_c1[4:3], s6_os_c0[3], s6_os_c1[3], s6_za_c0[3], s6_za_c1[3],
			s6_os_0, s6_os_1, s6_za_c0[2:0], s6_za_c1[2:0]};
		wire        cur_sat = (LAT >= 5) ? s5_sat : s4_sat;
		wire        cur_flt = (LAT >= 5) ? s5_flt : s4_is_flt;

		assign res = (LAT >= 6) ? cur_rs : ((cur_sat && cur_flt) ? f_sat(cur_rs) : cur_rs);
		wire unused_c4 = &{1'b0, carry_unused1_neg, carry_unused2_e, carry_unused2_er, s1_fract_bo_unused, s1_fma_carry_unused, carry_unused3_mr, carry_unused3_ep,
			fma3_carry_unused, carry_unused_c_p, fma_carry_unused5, fma_thr_bo_unused, s4_exp_base[11:8],
			s2_fma_sub_carry_unused, s2_fract_carry_unused, unused_s2_fnz, unused_s3_sum_lo_chk, unused_s4_op_chk, s6_st_top0_unused,
			s3_e[11:8], pr_s4[65:64], s6_rnd_carry_unused, s6_mr[24:23], s6_m_p1[24], fma3_rs, s5_msb, unused_s3_cw_hi, unused_s2_n24w6};
	end
	endgenerate

endmodule

`default_nettype wire
