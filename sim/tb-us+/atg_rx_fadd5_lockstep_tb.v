/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_fadd5_lockstep_tb: compares the 5-stage atg_rx_fadd (LAT = 5)
 * against the 4-stage atg_rx_fadd (LAT = 4, delayed by one cycle) bit for bit
 * across reference vectors, special values, cancellation cases, and random
 * operands.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_fadd5_lockstep_tb;
	localparam N_VEC = 6000;
	localparam N_SP  = 18;
	localparam N_RND = 50000;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg i_valid = 1'b0;
	reg [31:0] i_a = 32'd0;
	reg [31:0] i_b = 32'd0;
	reg i_sub = 1'b0;

	wire o_v4, o_v5;
	wire [31:0] o_r4, o_r5;

	atg_rx_fadd #(.LAT(4)) u_fadd4 (
		.clk(clk), .rst_n(rst_n),
		.i_valid(i_valid), .i_a(i_a), .i_b(i_b), .i_sub(i_sub),
		.o_valid(o_v4), .o_r(o_r4)
	);

	atg_rx_fadd #(.LAT(5)) u_fadd5 (
		.clk(clk), .rst_n(rst_n),
		.i_valid(i_valid), .i_a(i_a), .i_b(i_b), .i_sub(i_sub),
		.o_valid(o_v5), .o_r(o_r5)
	);

	reg r_v4_d1;
	reg [31:0] r_r4_d1;
	reg [31:0] pipe_a [0:4];
	reg [31:0] pipe_b [0:4];
	reg [4:0]  pipe_sub;
	integer errors = 0;
	integer checked = 0;
	integer issued = 0;
	integer pi;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_v4_d1  <= 1'b0;
			r_r4_d1  <= 32'd0;
			pipe_sub <= 5'd0;
			for (pi = 0; pi < 5; pi = pi + 1) begin
				pipe_a[pi] <= 32'd0;
				pipe_b[pi] <= 32'd0;
			end
		end else begin
			r_v4_d1  <= o_v4;
			r_r4_d1  <= o_r4;
			pipe_a[0] <= i_a;
			pipe_b[0] <= i_b;
			pipe_sub[0] <= i_sub;
			for (pi = 1; pi < 5; pi = pi + 1) begin
				pipe_a[pi] <= pipe_a[pi - 1];
				pipe_b[pi] <= pipe_b[pi - 1];
				pipe_sub[pi] <= pipe_sub[pi - 1];
			end
		end
	end

	always @(negedge clk) begin
		if (rst_n) begin
			if (o_v5 !== r_v4_d1) begin
				errors = errors + 1;
				if (errors <= 20)
					$display("FAIL atg_rx_fadd5_lockstep: valid mismatch lat5=%b lat4_d1=%b",
						o_v5, r_v4_d1);
			end else if (o_v5) begin
				checked = checked + 1;
				if (o_r5 !== r_r4_d1) begin
					errors = errors + 1;
					if (errors <= 20)
						$display("FAIL atg_rx_fadd5_lockstep: a=%h b=%h sub=%b lat5=%h lat4=%h",
							pipe_a[4], pipe_b[4], pipe_sub[4], o_r5, r_r4_d1);
				end
			end
		end
	end

	reg [31:0] sp [0:N_SP-1];
	reg [31:0] rng = 32'h12345678;

	function [31:0] next_rng;
		input [31:0] s;
		reg [31:0] x;
		begin
			x = s;
			x = x ^ (x << 13);
			x = x ^ (x >> 17);
			x = x ^ (x << 5);
			next_rng = x;
		end
	endfunction

	task drive;
		input v;
		input [31:0] a;
		input [31:0] b;
		input sub;
		begin
			i_valid <= v;
			i_a     <= a;
			i_b     <= b;
			i_sub   <= sub;
			if (v)
				issued = issued + 1;
			@(posedge clk);
		end
	endtask

	integer fd, code, i, j, k, s_i;
	reg [3:0] op;
	reg [31:0] va, vb, vr;
	reg [7:0] exp_base, exp_b;
	reg [22:0] mant_a, mant_b, mask_m;
	reg sa, sb, sub_op;

	initial begin
		sp[0]  = 32'h00000000; /* +0 */
		sp[1]  = 32'h80000000; /* -0 */
		sp[2]  = 32'h3F800000; /* +1.0 */
		sp[3]  = 32'hBF800000; /* -1.0 */
		sp[4]  = 32'h3F800001; /* 1.0 + 1 ulp */
		sp[5]  = 32'h3F7FFFFF; /* 1.0 - 0.5 ulp */
		sp[6]  = 32'h40000000; /* +2.0 */
		sp[7]  = 32'h3F000000; /* +0.5 */
		sp[8]  = 32'h7F800000; /* +Inf */
		sp[9]  = 32'hFF800000; /* -Inf */
		sp[10] = 32'h7FC00000; /* qNaN */
		sp[11] = 32'h7F800001; /* sNaN */
		sp[12] = 32'h7F7FFFFF; /* max normal */
		sp[13] = 32'hFF7FFFFF; /* -max normal */
		sp[14] = 32'h00800000; /* min normal */
		sp[15] = 32'h80800000; /* -min normal */
		sp[16] = 32'h00000001; /* min subnormal */
		sp[17] = 32'h007FFFFF; /* max subnormal */

		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);

		/* 1. Reference vector file add/sub cases */
		fd = $fopen("sim/vec/rx_fp.hex", "r");
		if (fd == 0) begin
			$display("FAIL atg_rx_fadd5_lockstep: no sim/vec/rx_fp.hex");
			$finish;
		end
		for (i = 0; i < N_VEC; i = i + 1) begin
			code = $fscanf(fd, "%h %h %h %h\n", op, va, vb, vr);
			if (op == 4'd0 || op == 4'd1)
				drive(1'b1, va, vb, op == 4'd1);
		end
		$fclose(fd);

		/* 2. Exhaustive special-value pairs */
		for (i = 0; i < N_SP; i = i + 1) begin
			for (j = 0; j < N_SP; j = j + 1) begin
				drive(1'b1, sp[i], sp[j], 1'b0);
				drive(1'b1, sp[i], sp[j], 1'b1);
			end
		end

		/* 3. Near-cancellation sweep across shift distances 0..23 and exp diff 0..2 */
		for (k = 0; k < 24; k = k + 1) begin
			mask_m = (23'h7FFFFF >> k);
			for (s_i = 0; s_i < 16; s_i = s_i + 1) begin
				rng = next_rng(rng);
				exp_base = (s_i < 4) ? (8'd1 + s_i[7:0]) :
					(s_i < 8) ? (8'd250 + s_i[2:0]) : rng[31:24];
				if (exp_base == 8'd0) exp_base = 8'd1;
				if (exp_base == 8'hFF) exp_base = 8'hFE;
				mant_a = rng[22:0];
				rng = next_rng(rng);
				mant_b = (mant_a & ~mask_m) | (rng[22:0] & mask_m);
				drive(1'b1, {rng[31], exp_base, mant_a}, {rng[31], exp_base, mant_b}, 1'b1);
				drive(1'b1, {rng[31], exp_base, mant_a}, {~rng[31], exp_base, mant_b}, 1'b0);
				if (exp_base > 8'd1) begin
					exp_b = exp_base - 8'd1;
					drive(1'b1, {1'b0, exp_base, mant_a}, {1'b1, exp_b, mant_b}, 1'b0);
				end
				if (exp_base > 8'd2) begin
					exp_b = exp_base - 8'd2;
					drive(1'b1, {1'b0, exp_base, mant_a}, {1'b0, exp_b, mant_b}, 1'b1);
				end
			end
		end

		/* 4. Random operands with mix of close exponents, wide exponents, and bubbles */
		for (i = 0; i < N_RND; i = i + 1) begin
			rng = next_rng(rng);
			va = rng;
			rng = next_rng(rng);
			vb = rng;
			rng = next_rng(rng);
			if (rng[3:0] < 4'd6) begin
				/* Close exponent: diff in 0..3 */
				exp_base = va[30:23];
				if (exp_base < 8'd4) exp_base = 8'd4;
				if (exp_base > 8'd250) exp_base = 8'd250;
				va[30:23] = exp_base;
				vb[30:23] = exp_base - {6'd0, rng[5:4]};
			end else if (rng[3:0] < 4'd10) begin
				/* Medium exponent diff: 4..31 */
				exp_base = va[30:23];
				if (exp_base < 8'd32) exp_base = 8'd32;
				if (exp_base > 8'd250) exp_base = 8'd250;
				va[30:23] = exp_base;
				vb[30:23] = exp_base - {3'd0, rng[8:4]};
			end
			sa = va[31];
			sb = vb[31];
			sub_op = rng[9];
			drive((rng[12:10] != 3'd0), {sa, va[30:0]}, {sb, vb[30:0]}, sub_op);
		end

		/* Drain pipeline */
		for (i = 0; i < 10; i = i + 1)
			drive(1'b0, 32'd0, 32'd0, 1'b0);

		/* 5. Mid-stream reset check */
		drive(1'b1, 32'h3F800000, 32'h40000000, 1'b0);
		drive(1'b1, 32'h40400000, 32'h3F800000, 1'b1);
		rst_n <= 1'b0;
		i_valid <= 1'b0;
		repeat (2) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);
		if (o_v5 !== 1'b0) begin
			errors = errors + 1;
			$display("FAIL atg_rx_fadd5_lockstep: o_valid non-zero after reset");
		end
		drive(1'b1, 32'h3F800000, 32'h40000000, 1'b0);
		for (i = 0; i < 8; i = i + 1)
			drive(1'b0, 32'd0, 32'd0, 1'b0);

		if (checked != issued - 2) begin
			errors = errors + 1;
			$display("FAIL atg_rx_fadd5_lockstep: checked=%0d expected=%0d", checked, issued - 2);
		end
		if (errors == 0)
			$display("PASS atg_rx_fadd5_lockstep (checked=%0d)", checked);
		else
			$display("FAIL atg_rx_fadd5_lockstep (errors=%0d checked=%0d)", errors, checked);
		$finish;
	end
endmodule

`default_nettype wire
