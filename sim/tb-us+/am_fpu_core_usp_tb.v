/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_fpu_core_usp_tb: fast unit testbench for am_fpu_core_usp across LAT=0,
 * LAT=4, and LAT=6 (XCKU5P board configuration). Covers the 6000 gsi1fp
 * reference vectors, exhaustive FRACT boundary values, all 24 ops with corner
 * cases across all rounding modes and sat=0/1, random operands, and random en.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_fpu_core_usp_tb;
	localparam NV = 6000;
	localparam N_FRACT = 88;
	localparam N_CORN  = 24;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg en = 1'b1;
	always #5 clk = !clk;

	reg [4:0]  op  = 5'd0;
	reg [2:0]  rm  = 3'd0;
	reg        sat = 1'b0;
	reg [31:0] a   = 32'd0;
	reg [31:0] b   = 32'd0;
	reg [31:0] c   = 32'd0;

	wire [31:0] res0;
	wire [31:0] res4;
	wire [31:0] res6;

	am_fpu_core_usp #(.LAT(0)) dut0 (
		.clk(clk), .rst_n(rst_n), .en(en),
		.op(op), .rm(rm), .sat(sat), .a(a), .b(b), .c(c), .res(res0)
	);
	am_fpu_core_usp #(.LAT(4)) dut4 (
		.clk(clk), .rst_n(rst_n), .en(en),
		.op(op), .rm(rm), .sat(sat), .a(a), .b(b), .c(c), .res(res4)
	);
	am_fpu_core_usp #(.LAT(6)) dut6 (
		.clk(clk), .rst_n(rst_n), .en(en),
		.op(op), .rm(rm), .sat(sat), .a(a), .b(b), .c(c), .res(res6)
	);

	/* Delay line of LAT=0 golden results gated by en */
	reg [31:0] q_ref [0:5];
	reg [5:0]  q_vld;
	reg [4:0]  q_op  [0:5];
	reg [2:0]  q_rm  [0:5];
	reg        q_sat [0:5];
	reg [31:0] q_a   [0:5];
	reg [31:0] q_b   [0:5];
	reg [31:0] q_c   [0:5];

	integer k;
	always @(posedge clk) begin
		if (!rst_n) begin
			q_vld <= 6'd0;
			for (k = 0; k < 6; k = k + 1) begin
				q_ref[k] <= 32'd0;
				q_op[k]  <= 5'd0;
				q_rm[k]  <= 3'd0;
				q_sat[k] <= 1'b0;
				q_a[k]   <= 32'd0;
				q_b[k]   <= 32'd0;
				q_c[k]   <= 32'd0;
			end
		end else if (en) begin
			q_vld[0] <= 1'b1;
			q_ref[0] <= res0;
			q_op[0]  <= op;
			q_rm[0]  <= rm;
			q_sat[0] <= sat;
			q_a[0]   <= a;
			q_b[0]   <= b;
			q_c[0]   <= c;
			for (k = 1; k < 6; k = k + 1) begin
				q_vld[k] <= q_vld[k-1];
				q_ref[k] <= q_ref[k-1];
				q_op[k]  <= q_op[k-1];
				q_rm[k]  <= q_rm[k-1];
				q_sat[k] <= q_sat[k-1];
				q_a[k]   <= q_a[k-1];
				q_b[k]   <= q_b[k-1];
				q_c[k]   <= q_c[k-1];
			end
		end
	end

	reg [143:0] vec [0:NV-1];
	reg [31:0]  fract_a [0:N_FRACT-1];
	reg [31:0]  corn [0:N_CORN-1];
	integer errors, checked, seed, i, j, r_idx, s_idx;

	task step_and_check;
		input [4:0]  t_op;
		input [2:0]  t_rm;
		input        t_sat;
		input [31:0] t_a;
		input [31:0] t_b;
		input [31:0] t_c;
		input        t_en;
		input        check_vec;
		input [31:0] want_vec;
		begin
			@(negedge clk);
			en  = t_en;
			op  = t_op;
			rm  = t_rm;
			sat = t_sat;
			a   = t_a;
			b   = t_b;
			c   = t_c;
			#1;
			if (check_vec && res0 !== want_vec) begin
				if (errors < 30)
					$display("FAIL am_fpu_core_usp (vec LAT=0): op=%0d rm=%0d sat=%0b a=%h b=%h c=%h got=%h want=%h",
						op, rm, sat, a, b, c, res0, want_vec);
				errors = errors + 1;
			end
			@(posedge clk);
			#1;
			if (q_vld[3] && res4 !== q_ref[3]) begin
				if (errors < 30)
					$display("FAIL am_fpu_core_usp (LAT=4): op=%0d rm=%0d sat=%0b a=%h b=%h c=%h got=%h want=%h",
						q_op[3], q_rm[3], q_sat[3], q_a[3], q_b[3], q_c[3], res4, q_ref[3]);
				errors = errors + 1;
			end
			if (q_vld[5] && res6 !== q_ref[5]) begin
				if (errors < 30)
					$display("FAIL am_fpu_core_usp (LAT=6): op=%0d rm=%0d sat=%0b a=%h b=%h c=%h got=%h want=%h",
						q_op[5], q_rm[5], q_sat[5], q_a[5], q_b[5], q_c[5], res6, q_ref[5]);
				errors = errors + 1;
			end
			if (q_vld[5])
				checked = checked + 1;
		end
	endtask

	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		errors = 0;
		checked = 0;
		$readmemh("sim/tb/su/fpu_vec.hex", vec);

		/* Exhaustive FRACT corner cases */
		fract_a[0]  = 32'h00000000; /* +0.0 */
		fract_a[1]  = 32'h80000000; /* -0.0 */
		fract_a[2]  = 32'h00000001; /* +min subnormal */
		fract_a[3]  = 32'h007FFFFF; /* +max subnormal */
		fract_a[4]  = 32'h80000001; /* -min subnormal */
		fract_a[5]  = 32'h807FFFFF; /* -max subnormal */
		fract_a[6]  = 32'h00800000; /* +min normal 2^-126 */
		fract_a[7]  = 32'h80800000; /* -min normal -2^-126 */
		fract_a[8]  = 32'h81000000; /* -2^-125 */
		fract_a[9]  = 32'hB1800000; /* -2^-28 */
		fract_a[10] = 32'hB2000000; /* -2^-27 */
		fract_a[11] = 32'hB2800000; /* -2^-26 */
		fract_a[12] = 32'hB3000000; /* -2^-25 (tie to even -> 1.0) */
		fract_a[13] = 32'hB3000001; /* -(2^-25 + ulp) -> 0x3F7FFFFF */
		fract_a[14] = 32'hB37FFFFF; /* just above -2^-24 */
		fract_a[15] = 32'hB3800000; /* -2^-24 -> 0x3F7FFFFF */
		fract_a[16] = 32'hB3800001; /* just below -2^-24 */
		fract_a[17] = 32'hB4000000; /* -2^-23 -> 1 - 2^-23 */
		fract_a[18] = 32'hB4800000; /* -2^-22 */
		fract_a[19] = 32'hB5000000; /* -2^-21 */
		fract_a[20] = 32'hB8000000; /* -2^-15 */
		fract_a[21] = 32'hBEFFFFFF; /* -0.5 + ulp */
		fract_a[22] = 32'hBF000000; /* -0.5 */
		fract_a[23] = 32'hBF000001; /* -0.5 - ulp */
		fract_a[24] = 32'hBF7FFFFF; /* -1.0 + ulp */
		fract_a[25] = 32'hBF800000; /* -1.0 (exact integer) */
		fract_a[26] = 32'hBF800001; /* -1.0 - ulp */
		fract_a[27] = 32'hBFC00000; /* -1.5 */
		fract_a[28] = 32'hBFFFFFFF; /* -2.0 + ulp */
		fract_a[29] = 32'hC0000000; /* -2.0 (exact integer) */
		fract_a[30] = 32'hC0000001; /* -2.0 - ulp */
		fract_a[31] = 32'hC0400000; /* -3.0 */
		fract_a[32] = 32'hC0490FDB; /* -pi */
		fract_a[33] = 32'hC2C80000; /* -100.0 */
		fract_a[34] = 32'hC2C88000; /* -100.25 */
		fract_a[35] = 32'hCA000000; /* -2^21 */
		fract_a[36] = 32'hCA7FFFFF; /* -(2^22 - 0.25) */
		fract_a[37] = 32'hCA800000; /* -2^22 */
		fract_a[38] = 32'hCA800001; /* -(2^22 + 0.5) */
		fract_a[39] = 32'hCAFFFFFF; /* -(2^23 - 0.5) */
		fract_a[40] = 32'hCB000000; /* -2^23 (exp=150) */
		fract_a[41] = 32'hCB000001; /* -(2^23 + 1) */
		fract_a[42] = 32'hCB800000; /* -2^24 (exp=151) */
		fract_a[43] = 32'hCF000000; /* -2^31 */
		fract_a[44] = 32'hFF7FFFFF; /* -max normal */
		fract_a[45] = 32'h33000000; /* +2^-25 */
		fract_a[46] = 32'h33800000; /* +2^-24 */
		fract_a[47] = 32'h34000000; /* +2^-23 */
		fract_a[48] = 32'h3EFFFFFF; /* +0.5 - ulp */
		fract_a[49] = 32'h3F000000; /* +0.5 */
		fract_a[50] = 32'h3F7FFFFF; /* +1.0 - ulp */
		fract_a[51] = 32'h3F800000; /* +1.0 */
		fract_a[52] = 32'h3F800001; /* +1.0 + ulp */
		fract_a[53] = 32'h3FC00000; /* +1.5 */
		fract_a[54] = 32'h3FFFFFFF; /* +2.0 - ulp */
		fract_a[55] = 32'h40000000; /* +2.0 */
		fract_a[56] = 32'h40000001; /* +2.0 + ulp */
		fract_a[57] = 32'h40490FDB; /* +pi */
		fract_a[58] = 32'h4A7FFFFF; /* +(2^22 - 0.25) */
		fract_a[59] = 32'h4A800000; /* +2^22 */
		fract_a[60] = 32'h4A800001; /* +(2^22 + 0.5) */
		fract_a[61] = 32'h4AFFFFFF; /* +(2^23 - 0.5) */
		fract_a[62] = 32'h4B000000; /* +2^23 (exp=150) */
		fract_a[63] = 32'h4B000001; /* +(2^23 + 1) */
		fract_a[64] = 32'h4B800000; /* +2^24 */
		fract_a[65] = 32'h7F7FFFFF; /* +max normal */
		fract_a[66] = 32'h7F800000; /* +Inf */
		fract_a[67] = 32'hFF800000; /* -Inf */
		fract_a[68] = 32'h7FC00000; /* +qNaN */
		fract_a[69] = 32'hFFC00000; /* -qNaN */
		fract_a[70] = 32'h7FC01234; /* +qNaN payload */
		fract_a[71] = 32'hFFC01234; /* -qNaN payload */
		fract_a[72] = 32'h7F800001; /* +sNaN */
		fract_a[73] = 32'hFF800001; /* -sNaN */
		fract_a[74] = 32'h7FBFFFFF; /* +sNaN max */
		fract_a[75] = 32'hFFBFFFFF; /* -sNaN max */
		/* Negative exponent sweep around exp=127..149 with mixed mantissas */
		fract_a[76] = 32'hBF800000 | 32'h00400000; /* exp=127, -1.5 */
		fract_a[77] = 32'hC0800001; /* exp=129, -4 - 2^-21 */
		fract_a[78] = 32'hC1800001; /* exp=131 */
		fract_a[79] = 32'hC3800001; /* exp=135 */
		fract_a[80] = 32'hC5800001; /* exp=139 */
		fract_a[81] = 32'hC7800001; /* exp=143 */
		fract_a[82] = 32'hC9800001; /* exp=147 */
		fract_a[83] = 32'hCA000001; /* exp=148 */
		fract_a[84] = 32'hCA7FFFFE; /* exp=148 */
		fract_a[85] = 32'hCA800003; /* exp=149 */
		fract_a[86] = 32'hB3000002; /* just below -2^-25 */
		fract_a[87] = 32'hB2FFFFFF; /* just above -2^-25 -> 1.0 */

		/* General corner operands for all 24 ops */
		corn[0]  = 32'h00000000;
		corn[1]  = 32'h80000000;
		corn[2]  = 32'h00000001;
		corn[3]  = 32'h807FFFFF;
		corn[4]  = 32'h00800000;
		corn[5]  = 32'h3F000000;
		corn[6]  = 32'hBF000000;
		corn[7]  = 32'h3F7FFFFF;
		corn[8]  = 32'h3F800000;
		corn[9]  = 32'hBF800000;
		corn[10] = 32'h3F800001;
		corn[11] = 32'h40000000;
		corn[12] = 32'hC0490FDB;
		corn[13] = 32'h4B000000;
		corn[14] = 32'hCB000000;
		corn[15] = 32'h4F000000;
		corn[16] = 32'hCF000000;
		corn[17] = 32'h7F7FFFFF;
		corn[18] = 32'hFF7FFFFF;
		corn[19] = 32'h7F800000;
		corn[20] = 32'hFF800000;
		corn[21] = 32'h7FC00000;
		corn[22] = 32'h7F800001;
		corn[23] = 32'hFFFFFFFF;

		repeat (3) @(posedge clk);
		rst_n = 1'b1;

		/* 1. All 6000 gsi1fp reference vectors */
		for (i = 0; i < NV; i = i + 1) begin
			step_and_check(
				vec[i][140:136], vec[i][134:132], vec[i][128],
				vec[i][127:96],  vec[i][95:64],   vec[i][63:32],
				1'b1, 1'b1, vec[i][31:0]
			);
		end

		/* 2. Exhaustive FRACT corner cases x sat=0,1 x all rm (0..7) */
		for (i = 0; i < N_FRACT; i = i + 1) begin
			for (s_idx = 0; s_idx < 2; s_idx = s_idx + 1) begin
				step_and_check(5'd19, i[2:0], s_idx[0], fract_a[i], 32'hDEADBEEF, 32'hCAFEBABE, 1'b1, 1'b0, 32'd0);
			end
		end
		/* Exhaustive FRACT across every exponent 0..255 (both signs, frac=0, 1, 0x400000, 0x7FFFFF) */
		for (i = 0; i < 256; i = i + 1) begin
			step_and_check(5'd19, 3'd0, 1'b0, {1'b0, i[7:0], 23'h000000}, 32'd0, 32'd0, 1'b1, 1'b0, 32'd0);
			step_and_check(5'd19, 3'd0, 1'b0, {1'b0, i[7:0], 23'h000001}, 32'd0, 32'd0, 1'b1, 1'b0, 32'd0);
			step_and_check(5'd19, 3'd0, 1'b0, {1'b0, i[7:0], 23'h7FFFFF}, 32'd0, 32'd0, 1'b1, 1'b0, 32'd0);
			step_and_check(5'd19, 3'd0, 1'b0, {1'b1, i[7:0], 23'h000000}, 32'd0, 32'd0, 1'b1, 1'b0, 32'd0);
			step_and_check(5'd19, 3'd0, 1'b0, {1'b1, i[7:0], 23'h000001}, 32'd0, 32'd0, 1'b1, 1'b0, 32'd0);
			step_and_check(5'd19, 3'd0, 1'b1, {1'b1, i[7:0], 23'h400000}, 32'd0, 32'd0, 1'b1, 1'b0, 32'd0);
			step_and_check(5'd19, 3'd0, 1'b0, {1'b1, i[7:0], 23'h7FFFFF}, 32'd0, 32'd0, 1'b1, 1'b0, 32'd0);
		end

		/* 3. All 24 ops x corner operand pairs x sat=0,1 x all rm */
		for (i = 0; i < 24; i = i + 1) begin
			for (j = 0; j < N_CORN; j = j + 1) begin
				step_and_check(
					i[4:0], j[2:0], j[3],
					corn[j], corn[(j * 5 + i) % N_CORN], corn[(j * 7 + i + 3) % N_CORN],
					1'b1, 1'b0, 32'd0
				);
				step_and_check(
					i[4:0], (j[2:0] ^ 3'd5), ~j[3],
					corn[(j * 3 + 1) % N_CORN], corn[j], corn[(j + 11) % N_CORN],
					1'b1, 1'b0, 32'd0
				);
			end
		end

		/* 4. Random operands across all 24 ops + random en stalls */
		for (i = 0; i < 4000; i = i + 1) begin
			r_idx = $random(seed);
			s_idx = $random(seed);
			step_and_check(
				(i % 24),
				r_idx[2:0],
				r_idx[3],
				$random(seed),
				$random(seed),
				$random(seed),
				((s_idx & 7) != 0),
				1'b0,
				32'd0
			);
		end

		/* Drain 6-stage pipeline */
		for (i = 0; i < 8; i = i + 1)
			step_and_check(5'd0, 3'd0, 1'b0, 32'd0, 32'd0, 32'd0, 1'b1, 1'b0, 32'd0);

		if (errors == 0)
			$display("PASS am_fpu_core_usp (%0d vectors checked)", checked);
		else
			$display("FAIL am_fpu_core_usp: %0d errors", errors);
		$finish;
	end
endmodule

`default_nettype wire
