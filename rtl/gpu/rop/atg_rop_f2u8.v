/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_f2u8: fp32 to unorm8 for the ROP's blend: NaN, <= 0 (-0
 * included) and denormals give 0, >= 1 gives 255, else RNE(f x 255).
 * Combinational (<= 13 cmos3, fanout <= 16).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop_f2u8 (
	input wire [31:0] f,
	output wire [7:0] u
);
	wire [3:0] e_lo = f[26:23];
	wire [3:0] m_nz_g = {|f[22:18], |f[17:12], |f[11:6], |f[5:0]};
	wire f_nz = |m_nz_g;
	wire low_nz = |f[7:0];

	/* borrow23 = ({f[14:0], 8'd0} < f[22:0]) via balanced 15-bit + low_nz prefix tree */
	wire [14:0] b_gen0 = (~f[14:0]) & f[22:8];
	wire [14:0] b_gtn0 = (~f[14:0]) | f[22:8];
	wire [7:0]  b_g2, b_p2;
	wire [3:0]  b_g4, b_p4;
	wire [1:0]  b_g8, b_p8;
	assign b_g2[0] = b_gen0[0] | (b_gtn0[0] & low_nz);
	assign b_p2[0] = b_gtn0[0];
	genvar gb;
	generate
	for (gb = 1; gb < 8; gb = gb + 1) begin : g_b2
		assign b_g2[gb] = b_gen0[2*gb] | (b_gtn0[2*gb] & b_gen0[2*gb-1]);
		assign b_p2[gb] = b_gtn0[2*gb] & b_gtn0[2*gb-1];
	end
	for (gb = 0; gb < 4; gb = gb + 1) begin : g_b4
		assign b_g4[gb] = b_g2[2*gb+1] | (b_p2[2*gb+1] & b_g2[2*gb]);
		assign b_p4[gb] = b_p2[2*gb+1] & b_p2[2*gb];
	end
	for (gb = 0; gb < 2; gb = gb + 1) begin : g_b8
		assign b_g8[gb] = b_g4[2*gb+1] | (b_p4[2*gb+1] & b_g4[2*gb]);
		assign b_p8[gb] = b_p4[2*gb+1] & b_p4[2*gb];
	end
	endgenerate
	wire borrow23 = b_g8[1] | (b_p8[1] & b_g8[0]);

	/* Exponent classification */
	wire is_nan = (&f[30:23]) && f_nz;
	wire e_in7x = (f[30:27] == 4'b0111);
	wire ge_127 = (!f[31]) && (!is_nan) && (f[30] || (&f[29:23]));
	wire in_rng = (!f[31]) && e_in7x && (e_lo != 4'd15) &&
		(e_lo[3] || (e_lo[2] && (e_lo[1] || e_lo[0])));

	/* One-hot exponent enables for t = 14 - e_lo (t in 0..8; t = 9 -> 0) */
	wire [8:0] t_oh;
	assign t_oh[0] = (e_lo == 4'd14);
	assign t_oh[1] = (e_lo == 4'd13);
	assign t_oh[2] = (e_lo == 4'd12);
	assign t_oh[3] = (e_lo == 4'd11);
	assign t_oh[4] = (e_lo == 4'd10);
	assign t_oh[5] = (e_lo == 4'd9);
	assign t_oh[6] = (e_lo == 4'd8);
	assign t_oh[7] = (e_lo == 4'd7);
	assign t_oh[8] = (e_lo == 4'd6);

	wire [7:0] phi0 = {1'b1, f[22:16]};
	wire [6:0] m_p = f[22:16];
	wire [6:0] m_n = ~f[22:16];
	wire [7:0] phi0_p1 = {
		1'b1 ^ (&m_p[6:0]),
		m_p[6] ^ (&m_p[5:0]),
		m_p[5] ^ (&m_p[4:0]),
		m_p[4] ^ (&m_p[3:0]),
		m_p[3] ^ (&m_p[2:0]),
		m_p[2] ^ (&m_p[1:0]),
		m_p[1] ^ m_p[0],
		~m_p[0]
	};
	wire [7:0] phi0_m1 = {
		1'b1 ^ (&m_n[6:0]),
		m_p[6] ^ (&m_n[5:0]),
		m_p[5] ^ (&m_n[4:0]),
		m_p[4] ^ (&m_n[3:0]),
		m_p[3] ^ (&m_n[2:0]),
		m_p[2] ^ (&m_n[1:0]),
		m_p[1] ^ m_n[0],
		~m_p[0]
	};

	/* Shared shifted unrounded/rounded values for t = 1..7 (8-bit padded for Verilator) */
	wire [7:0] phi_t1_p1 = {&m_p[6:1], 1'b1 ^ (&m_p[6:1]), m_p[6] ^ (&m_p[5:1]), m_p[5] ^ (&m_p[4:1]),
		m_p[4] ^ (&m_p[3:1]), m_p[3] ^ (&m_p[2:1]), m_p[2] ^ m_p[1], ~m_p[1]};
	wire [7:0] phi_t2_p1 = {1'b0, &m_p[6:2], 1'b1 ^ (&m_p[6:2]), m_p[6] ^ (&m_p[5:2]), m_p[5] ^ (&m_p[4:2]),
		m_p[4] ^ (&m_p[3:2]), m_p[3] ^ m_p[2], ~m_p[2]};
	wire [7:0] phi_t3_p1 = {2'd0, &m_p[6:3], 1'b1 ^ (&m_p[6:3]), m_p[6] ^ (&m_p[5:3]), m_p[5] ^ (&m_p[4:3]),
		m_p[4] ^ m_p[3], ~m_p[3]};
	wire [7:0] phi_t4_p1 = {3'd0, &m_p[6:4], 1'b1 ^ (&m_p[6:4]), m_p[6] ^ (&m_p[5:4]), m_p[5] ^ m_p[4], ~m_p[4]};
	wire [7:0] phi_t5_p1 = {4'd0, &m_p[6:5], 1'b1 ^ (&m_p[6:5]), m_p[6] ^ m_p[5], ~m_p[5]};
	wire [7:0] phi_t6_p1 = {5'd0, m_p[6], ~m_p[6], ~m_p[6]};

	wire [7:0] z_raw, z_inc;
	genvar bi;
	generate
	for (bi = 0; bi < 8; bi = bi + 1) begin : g_z17
		wire [6:0] raw_t = {
			(bi == 0) ? 1'b1 : 1'b0,
			(bi < 2) ? phi0[6 + (bi % 2)] : 1'b0,
			(bi < 3) ? phi0[5 + (bi % 3)] : 1'b0,
			(bi < 4) ? phi0[4 + (bi % 4)] : 1'b0,
			(bi < 5) ? phi0[3 + (bi % 5)] : 1'b0,
			(bi < 6) ? phi0[2 + (bi % 6)] : 1'b0,
			(bi < 7) ? phi0[1 + (bi % 7)] : 1'b0
		};
		wire [6:0] inc_t = {
			(bi == 1) ? 1'b1 : 1'b0,
			phi_t6_p1[bi],
			phi_t5_p1[bi],
			phi_t4_p1[bi],
			phi_t3_p1[bi],
			phi_t2_p1[bi],
			phi_t1_p1[bi]
		};
		assign z_raw[bi] = |(t_oh[7:1] & raw_t);
		assign z_inc[bi] = |(t_oh[7:1] & inc_t);
	end
	endgenerate

	wire m_p_nz = |m_p;
	wire [7:0] r_br0, r_br1;

	/* Branch br = 0 (borrow23 = 0 => b24 = ~f[15], p23 = ~f[15]) */
	wire [6:0] ct_br0 = {
		phi0[6] & (f[15] | (|phi0[5:0])),
		phi0[5] & (f[15] | (|phi0[4:0])),
		phi0[4] & (f[15] | (|phi0[3:0])),
		phi0[3] & (f[15] | (|phi0[2:0])),
		phi0[2] & (f[15] | (|phi0[1:0])),
		phi0[1] & (f[15] | phi0[0]),
		phi0[0] & f[15]
	};
	wire do_inc_br0 = |(t_oh[7:1] & ct_br0);
	wire [7:0] r_t17_br0 = do_inc_br0 ? z_inc : z_raw;
	wire t8_br0 = f[15] | m_p_nz;
	assign r_br0 = t_oh[0] ? phi0 : (t_oh[8] ? {7'd0, t8_br0} : r_t17_br0);

	/* Branch br = 1 (borrow23 = 1 => b24 = 1, p23 = f[15]) */
	wire [6:0] ct_br1 = {
		phi0[6] & (|phi0[5:0]),
		phi0[5] & (|phi0[4:0]),
		phi0[4] & (|phi0[3:0]),
		phi0[3] & (|phi0[2:0]),
		phi0[2] & (|phi0[1:0]),
		phi0[1] & phi0[0],
		1'b0
	};
	wire do_inc_br1 = |(t_oh[7:1] & ct_br1);
	wire [7:0] r_t17_br1 = do_inc_br1 ? z_inc : z_raw;
	wire [7:0] r_t0_br1  = f[15] ? phi0 : phi0_m1;
	assign r_br1 = t_oh[0] ? r_t0_br1 : (t_oh[8] ? {7'd0, m_p_nz} : r_t17_br1);

	wire [7:0] r_sel = borrow23 ? r_br1 : r_br0;
	assign u = ge_127 ? 8'hFF : (in_rng ? r_sel : 8'd0);
endmodule

`default_nettype wire
