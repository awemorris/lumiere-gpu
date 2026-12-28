/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_mul_us_tb: exhaustive verification of am_mul_us across every (AW, BW,
 * SIGNED, LAT) combination used in the UltraScale+ GPU, library, and MPU,
 * plus boundary widths for single/dual/quad/tiled DSP48E2 paths.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_mul_case #(
	parameter AW = 18,
	parameter BW = 18,
	parameter SIGNED = 0,
	parameter LAT = 0
) (
	input wire clk,
	input wire en,
	input wire [64:0] a_wide,
	input wire [64:0] b_wide,
	input wire [3:0] mode,
	output wire mismatch
);
	reg [AW-1:0] a_val;
	reg [BW-1:0] b_val;
	wire [AW-1:0] a_min = SIGNED ? {1'b1, {(AW-1){1'b0}}} : {AW{1'b0}};
	wire [BW-1:0] b_min = SIGNED ? {1'b1, {(BW-1){1'b0}}} : {BW{1'b0}};
	wire [AW-1:0] a_max = SIGNED ? {1'b0, {(AW-1){1'b1}}} : {AW{1'b1}};
	wire [BW-1:0] b_max = SIGNED ? {1'b0, {(BW-1){1'b1}}} : {BW{1'b1}};
	wire [AW-1:0] a_m1  = {AW{1'b1}};
	wire [BW-1:0] b_m1  = {BW{1'b1}};
	wire [AW-1:0] a_one = {{(AW-1){1'b0}}, 1'b1};
	wire [BW-1:0] b_one = {{(BW-1){1'b0}}, 1'b1};

	always @(*) begin
		case (mode)
		4'd0:  begin a_val = {AW{1'b0}}; b_val = {BW{1'b0}}; end
		4'd1:  begin a_val = a_max;      b_val = b_max;      end
		4'd2:  begin a_val = a_min;      b_val = b_min;      end
		4'd3:  begin a_val = a_min;      b_val = b_max;      end
		4'd4:  begin a_val = a_max;      b_val = b_min;      end
		4'd5:  begin a_val = a_min;      b_val = b_m1;       end
		4'd6:  begin a_val = a_m1;       b_val = b_m1;       end
		4'd7:  begin a_val = a_m1;       b_val = b_one;      end
		4'd8:  begin a_val = a_one;      b_val = b_m1;       end
		4'd9:  begin a_val = a_max;      b_val = {BW{1'b0}}; end
		4'd10: begin a_val = {AW{1'b0}}; b_val = b_max;      end
		4'd11: begin a_val = a_wide[AW-1:0] & {{(AW > 17 ? AW - 17 : 1){1'b0}}, {17{1'b1}}}; b_val = b_wide[BW-1:0]; end
		default: begin a_val = a_wide[AW-1:0]; b_val = b_wide[BW-1:0]; end
		endcase
	end

	wire [AW+BW-1:0] p_dut;
	am_mul_us #(.AW(AW), .BW(BW), .SIGNED(SIGNED), .LAT(LAT)) u_dut (
		.clk(clk), .en(en), .a(a_val), .b(b_val), .p(p_dut)
	);

	wire [AW+BW-1:0] m_ref;
	wire [AW+BW-1:0] p_ref;
	generate
	if (SIGNED != 0) begin : g_rs
		assign m_ref = $signed(a_val) * $signed(b_val);
	end else begin : g_ru
		assign m_ref = a_val * b_val;
	end
	if (LAT == 0) begin : g_rl0
		assign p_ref = m_ref;
	end else begin : g_rln
		reg [AW+BW-1:0] pipe [0:LAT-1];
		integer k;
		always @(posedge clk)
			if (en) begin
				pipe[0] <= m_ref;
				for (k = 1; k < LAT; k = k + 1)
					pipe[k] <= pipe[k-1];
			end
		assign p_ref = pipe[LAT-1];
	end
	endgenerate

	assign mismatch = (p_dut !== p_ref);
	wire unused_ok = &{1'b0, a_wide, b_wide};
endmodule

module am_mul_us_tb;
	localparam NCASES = 76;

	reg clk = 1'b0;
	always #5 clk = ~clk;

	reg en = 1'b1;
	reg [64:0] a_w = 65'd0;
	reg [64:0] b_w = 65'd0;
	reg [3:0] mode = 4'd0;
	wire [NCASES-1:0] mis;

	/* All GPU / lib / MPU used combinations + DSP48E2 boundary widths */
	/* 0..7: small unsigned (desc, blend, sched, hdr, cursor, plane2, fpre) */
	am_mul_case #(.AW(8),  .BW(2),  .SIGNED(0), .LAT(3)) c00 (clk, en, a_w, b_w, mode, mis[0]);
	am_mul_case #(.AW(8),  .BW(4),  .SIGNED(0), .LAT(3)) c01 (clk, en, a_w, b_w, mode, mis[1]);
	am_mul_case #(.AW(8),  .BW(6),  .SIGNED(0), .LAT(3)) c02 (clk, en, a_w, b_w, mode, mis[2]);
	am_mul_case #(.AW(8),  .BW(8),  .SIGNED(0), .LAT(0)) c03 (clk, en, a_w, b_w, mode, mis[3]);
	am_mul_case #(.AW(8),  .BW(8),  .SIGNED(0), .LAT(1)) c04 (clk, en, a_w, b_w, mode, mis[4]);
	am_mul_case #(.AW(8),  .BW(8),  .SIGNED(0), .LAT(2)) c05 (clk, en, a_w, b_w, mode, mis[5]);
	am_mul_case #(.AW(8),  .BW(8),  .SIGNED(0), .LAT(3)) c06 (clk, en, a_w, b_w, mode, mis[6]);
	am_mul_case #(.AW(9),  .BW(4),  .SIGNED(0), .LAT(3)) c07 (clk, en, a_w, b_w, mode, mis[7]);
	/* 8..15: 9-16 bit */
	am_mul_case #(.AW(9),  .BW(6),  .SIGNED(0), .LAT(3)) c08 (clk, en, a_w, b_w, mode, mis[8]);
	am_mul_case #(.AW(9),  .BW(9),  .SIGNED(0), .LAT(3)) c09 (clk, en, a_w, b_w, mode, mis[9]);
	am_mul_case #(.AW(9),  .BW(10), .SIGNED(1), .LAT(0)) c10 (clk, en, a_w, b_w, mode, mis[10]);
	am_mul_case #(.AW(9),  .BW(10), .SIGNED(1), .LAT(2)) c11 (clk, en, a_w, b_w, mode, mis[11]);
	am_mul_case #(.AW(9),  .BW(10), .SIGNED(1), .LAT(3)) c12 (clk, en, a_w, b_w, mode, mis[12]);
	am_mul_case #(.AW(10), .BW(12), .SIGNED(0), .LAT(0)) c13 (clk, en, a_w, b_w, mode, mis[13]);
	am_mul_case #(.AW(10), .BW(12), .SIGNED(0), .LAT(2)) c14 (clk, en, a_w, b_w, mode, mis[14]);
	am_mul_case #(.AW(10), .BW(12), .SIGNED(0), .LAT(3)) c15 (clk, en, a_w, b_w, mode, mis[15]);
	/* 16..23: 16-24 single-DSP (pk_half, toff, foot, plane, cpu_muldiv, xu) */
	am_mul_case #(.AW(16), .BW(16), .SIGNED(0), .LAT(0)) c16 (clk, en, a_w, b_w, mode, mis[16]);
	am_mul_case #(.AW(16), .BW(16), .SIGNED(0), .LAT(2)) c17 (clk, en, a_w, b_w, mode, mis[17]);
	am_mul_case #(.AW(16), .BW(17), .SIGNED(0), .LAT(0)) c18 (clk, en, a_w, b_w, mode, mis[18]);
	am_mul_case #(.AW(16), .BW(17), .SIGNED(0), .LAT(2)) c19 (clk, en, a_w, b_w, mode, mis[19]);
	am_mul_case #(.AW(16), .BW(17), .SIGNED(0), .LAT(3)) c20 (clk, en, a_w, b_w, mode, mis[20]);
	am_mul_case #(.AW(17), .BW(16), .SIGNED(0), .LAT(0)) c21 (clk, en, a_w, b_w, mode, mis[21]);
	am_mul_case #(.AW(17), .BW(17), .SIGNED(1), .LAT(3)) c22 (clk, en, a_w, b_w, mode, mis[22]);
	am_mul_case #(.AW(18), .BW(8),  .SIGNED(0), .LAT(3)) c23 (clk, en, a_w, b_w, mode, mis[23]);
	/* 24..31: xu, tcrd single, fmul/fma dual */
	am_mul_case #(.AW(18), .BW(17), .SIGNED(0), .LAT(3)) c24 (clk, en, a_w, b_w, mode, mis[24]);
	am_mul_case #(.AW(24), .BW(8),  .SIGNED(0), .LAT(3)) c25 (clk, en, a_w, b_w, mode, mis[25]);
	am_mul_case #(.AW(24), .BW(17), .SIGNED(0), .LAT(3)) c26 (clk, en, a_w, b_w, mode, mis[26]);
	am_mul_case #(.AW(27), .BW(17), .SIGNED(1), .LAT(0)) c27 (clk, en, a_w, b_w, mode, mis[27]);
	am_mul_case #(.AW(27), .BW(17), .SIGNED(1), .LAT(2)) c28 (clk, en, a_w, b_w, mode, mis[28]);
	am_mul_case #(.AW(27), .BW(17), .SIGNED(1), .LAT(3)) c29 (clk, en, a_w, b_w, mode, mis[29]);
	am_mul_case #(.AW(24), .BW(24), .SIGNED(0), .LAT(0)) c30 (clk, en, a_w, b_w, mode, mis[30]);
	am_mul_case #(.AW(24), .BW(24), .SIGNED(0), .LAT(1)) c31 (clk, en, a_w, b_w, mode, mis[31]);
	/* 32..39: 24x24, 25x25 signed (rx_edge), 12x32 & 17x32 (rop) */
	am_mul_case #(.AW(24), .BW(24), .SIGNED(0), .LAT(2)) c32 (clk, en, a_w, b_w, mode, mis[32]);
	am_mul_case #(.AW(24), .BW(24), .SIGNED(0), .LAT(3)) c33 (clk, en, a_w, b_w, mode, mis[33]);
	am_mul_case #(.AW(25), .BW(25), .SIGNED(1), .LAT(2)) c34 (clk, en, a_w, b_w, mode, mis[34]);
	am_mul_case #(.AW(25), .BW(25), .SIGNED(1), .LAT(3)) c35 (clk, en, a_w, b_w, mode, mis[35]);
	am_mul_case #(.AW(25), .BW(25), .SIGNED(1), .LAT(4)) c36 (clk, en, a_w, b_w, mode, mis[36]);
	am_mul_case #(.AW(12), .BW(32), .SIGNED(0), .LAT(3)) c37 (clk, en, a_w, b_w, mode, mis[37]);
	am_mul_case #(.AW(17), .BW(32), .SIGNED(0), .LAT(3)) c38 (clk, en, a_w, b_w, mode, mis[38]);
	am_mul_case #(.AW(30), .BW(9),  .SIGNED(1), .LAT(0)) c39 (clk, en, a_w, b_w, mode, mis[39]);
	/* 40..47: tcrd 30x9, 30x17, tu/foot/vf 32x3, 32x8, 32x16 */
	am_mul_case #(.AW(30), .BW(9),  .SIGNED(1), .LAT(2)) c40 (clk, en, a_w, b_w, mode, mis[40]);
	am_mul_case #(.AW(30), .BW(9),  .SIGNED(1), .LAT(3)) c41 (clk, en, a_w, b_w, mode, mis[41]);
	am_mul_case #(.AW(30), .BW(17), .SIGNED(1), .LAT(0)) c42 (clk, en, a_w, b_w, mode, mis[42]);
	am_mul_case #(.AW(30), .BW(17), .SIGNED(1), .LAT(2)) c43 (clk, en, a_w, b_w, mode, mis[43]);
	am_mul_case #(.AW(30), .BW(17), .SIGNED(1), .LAT(3)) c44 (clk, en, a_w, b_w, mode, mis[44]);
	am_mul_case #(.AW(32), .BW(3),  .SIGNED(0), .LAT(0)) c45 (clk, en, a_w, b_w, mode, mis[45]);
	am_mul_case #(.AW(32), .BW(3),  .SIGNED(0), .LAT(2)) c46 (clk, en, a_w, b_w, mode, mis[46]);
	am_mul_case #(.AW(32), .BW(3),  .SIGNED(0), .LAT(3)) c47 (clk, en, a_w, b_w, mode, mis[47]);
	/* 48..55: 32x8, 32x16, sukuna_fp 26x26 / 26x27 / 27x26 */
	am_mul_case #(.AW(32), .BW(8),  .SIGNED(0), .LAT(2)) c48 (clk, en, a_w, b_w, mode, mis[48]);
	am_mul_case #(.AW(32), .BW(16), .SIGNED(0), .LAT(0)) c49 (clk, en, a_w, b_w, mode, mis[49]);
	am_mul_case #(.AW(32), .BW(16), .SIGNED(0), .LAT(2)) c50 (clk, en, a_w, b_w, mode, mis[50]);
	am_mul_case #(.AW(32), .BW(16), .SIGNED(0), .LAT(3)) c51 (clk, en, a_w, b_w, mode, mis[51]);
	am_mul_case #(.AW(26), .BW(26), .SIGNED(0), .LAT(3)) c52 (clk, en, a_w, b_w, mode, mis[52]);
	am_mul_case #(.AW(26), .BW(26), .SIGNED(0), .LAT(4)) c53 (clk, en, a_w, b_w, mode, mis[53]);
	am_mul_case #(.AW(26), .BW(27), .SIGNED(0), .LAT(3)) c54 (clk, en, a_w, b_w, mode, mis[54]);
	am_mul_case #(.AW(26), .BW(27), .SIGNED(0), .LAT(4)) c55 (clk, en, a_w, b_w, mode, mis[55]);
	/* 56..63: sukuna_fp 27x26, 27x27, fpu_core/sukuna_int 33x33 */
	am_mul_case #(.AW(27), .BW(26), .SIGNED(0), .LAT(3)) c56 (clk, en, a_w, b_w, mode, mis[56]);
	am_mul_case #(.AW(27), .BW(26), .SIGNED(0), .LAT(4)) c57 (clk, en, a_w, b_w, mode, mis[57]);
	am_mul_case #(.AW(27), .BW(27), .SIGNED(0), .LAT(3)) c58 (clk, en, a_w, b_w, mode, mis[58]);
	am_mul_case #(.AW(27), .BW(27), .SIGNED(0), .LAT(4)) c59 (clk, en, a_w, b_w, mode, mis[59]);
	am_mul_case #(.AW(33), .BW(33), .SIGNED(1), .LAT(0)) c60 (clk, en, a_w, b_w, mode, mis[60]);
	am_mul_case #(.AW(33), .BW(33), .SIGNED(1), .LAT(2)) c61 (clk, en, a_w, b_w, mode, mis[61]);
	am_mul_case #(.AW(33), .BW(33), .SIGNED(1), .LAT(3)) c62 (clk, en, a_w, b_w, mode, mis[62]);
	am_mul_case #(.AW(33), .BW(33), .SIGNED(1), .LAT(4)) c63 (clk, en, a_w, b_w, mode, mis[63]);
	/* 64..75: wide MPU (53x53, 65x65) + boundary widths (exact 27/18/35/44/53/45b) */
	am_mul_case #(.AW(33), .BW(33), .SIGNED(1), .LAT(5)) c64 (clk, en, a_w, b_w, mode, mis[64]);
	am_mul_case #(.AW(53), .BW(53), .SIGNED(0), .LAT(3)) c65 (clk, en, a_w, b_w, mode, mis[65]);
	am_mul_case #(.AW(65), .BW(65), .SIGNED(1), .LAT(3)) c66 (clk, en, a_w, b_w, mode, mis[66]);
	am_mul_case #(.AW(27), .BW(18), .SIGNED(0), .LAT(2)) c67 (clk, en, a_w, b_w, mode, mis[67]);
	am_mul_case #(.AW(27), .BW(18), .SIGNED(0), .LAT(3)) c68 (clk, en, a_w, b_w, mode, mis[68]);
	am_mul_case #(.AW(27), .BW(35), .SIGNED(1), .LAT(3)) c69 (clk, en, a_w, b_w, mode, mis[69]);
	am_mul_case #(.AW(44), .BW(18), .SIGNED(1), .LAT(3)) c70 (clk, en, a_w, b_w, mode, mis[70]);
	am_mul_case #(.AW(43), .BW(17), .SIGNED(0), .LAT(5)) c71 (clk, en, a_w, b_w, mode, mis[71]);
	am_mul_case #(.AW(26), .BW(34), .SIGNED(0), .LAT(2)) c72 (clk, en, a_w, b_w, mode, mis[72]);
	am_mul_case #(.AW(53), .BW(35), .SIGNED(1), .LAT(3)) c73 (clk, en, a_w, b_w, mode, mis[73]);
	am_mul_case #(.AW(52), .BW(34), .SIGNED(0), .LAT(4)) c74 (clk, en, a_w, b_w, mode, mis[74]);
	am_mul_case #(.AW(25), .BW(40), .SIGNED(1), .LAT(3)) c75 (clk, en, a_w, b_w, mode, mis[75]);

	integer cyc, seed, errs, k;
	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		errs = 0;
		en = 1'b1;
		mode = 4'd0;
		a_w = 65'd0;
		b_w = 65'd0;
		repeat (8) @(posedge clk);

		for (cyc = 0; cyc < 512; cyc = cyc + 1) begin
			@(negedge clk);
			en = (cyc < 32) ? 1'b1 : (($random(seed) & 3) != 0);
			if (cyc < 24)
				mode = cyc[3:0] % 4'd12;
			else if (cyc < 48)
				mode = 4'd11;
			else
				mode = 4'd12;
			a_w = {$random(seed), $random(seed), $random(seed)};
			b_w = {$random(seed), $random(seed), $random(seed)};
			@(posedge clk);
			#1;
			if (cyc >= 8 && mis !== {NCASES{1'b0}}) begin
				for (k = 0; k < NCASES; k = k + 1)
					if (mis[k] !== 1'b0 && errs < 20) begin
						$display("FAIL am_mul_us: cyc=%0d case=%0d", cyc, k);
						errs = errs + 1;
					end
			end
		end

		if (errs == 0)
			$display("PASS am_mul_us (%0d cases, 512 cycles)", NCASES);
		else
			$display("FAIL am_mul_us: %0d errors", errs);
		$finish;
	end
endmodule

`default_nettype wire
