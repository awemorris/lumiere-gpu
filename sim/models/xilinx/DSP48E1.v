/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * DSP48E1: clean Verilog-2005 behavioral simulation model for Xilinx 7-Series
 * DSP48E1 slice (UG479). Zero warnings under iverilog -g2005 -Wall.
 * Supports A/B/C/D/AD/M/P/OPMODE/ALUMODE/INMODE/CARRYIN pipelines,
 * A/B/P cascades (ACIN/ACOUT, BCIN/BCOUT, PCIN/PCOUT), 25x18 signed
 * multiplier, D+A pre-adder, and 48-bit X/Y/Z ALU.
 */

`timescale 1ns / 1ps
`default_nettype none

module DSP48E1 #(
	parameter A_INPUT = "DIRECT",
	parameter B_INPUT = "DIRECT",
	parameter USE_DPORT = "FALSE",
	parameter USE_MULT = "MULTIPLY",
	parameter USE_SIMD = "ONE48",
	parameter AUTORESET_PATDET = "NO_RESET",
	parameter [47:0] MASK = 48'h3FFFFFFFFFFF,
	parameter [47:0] PATTERN = 48'h000000000000,
	parameter SEL_MASK = "MASK",
	parameter SEL_PATTERN = "PATTERN",
	parameter USE_PATTERN_DETECT = "NO_PATDET",
	parameter integer ACASCREG = 1,
	parameter integer ADREG = 1,
	parameter integer ALUMODEREG = 1,
	parameter integer AREG = 1,
	parameter integer BCASCREG = 1,
	parameter integer BREG = 1,
	parameter integer CARRYINREG = 1,
	parameter integer CARRYINSELREG = 1,
	parameter integer CREG = 1,
	parameter integer DREG = 1,
	parameter integer INMODEREG = 1,
	parameter integer MREG = 1,
	parameter integer OPMODEREG = 1,
	parameter integer PREG = 1
) (
	output wire [29:0] ACOUT,
	output wire [17:0] BCOUT,
	output wire CARRYCASCOUT,
	output wire [3:0] CARRYOUT,
	output wire MULTSIGNOUT,
	output wire OVERFLOW,
	output wire [47:0] P,
	output wire PATTERNBDETECT,
	output wire PATTERNDETECT,
	output wire [47:0] PCOUT,
	output wire UNDERFLOW,
	input wire [29:0] A,
	input wire [29:0] ACIN,
	input wire [3:0] ALUMODE,
	input wire [17:0] B,
	input wire [17:0] BCIN,
	input wire [47:0] C,
	input wire CARRYCASCIN,
	input wire CARRYIN,
	input wire [2:0] CARRYINSEL,
	input wire CEA1,
	input wire CEA2,
	input wire CEAD,
	input wire CEALUMODE,
	input wire CEB1,
	input wire CEB2,
	input wire CEC,
	input wire CECARRYIN,
	input wire CECTRL,
	input wire CED,
	input wire CEINMODE,
	input wire CEM,
	input wire CEP,
	input wire CLK,
	input wire [24:0] D,
	input wire [4:0] INMODE,
	input wire MULTSIGNIN,
	input wire [6:0] OPMODE,
	input wire [47:0] PCIN,
	input wire RSTA,
	input wire RSTALLCARRYIN,
	input wire RSTALUMODE,
	input wire RSTB,
	input wire RSTC,
	input wire RSTCTRL,
	input wire RSTD,
	input wire RSTINMODE,
	input wire RSTM,
	input wire RSTP
);
	/* Input source selection */
	wire [29:0] a_in = (A_INPUT == "CASCADE") ? ACIN : A;
	wire [17:0] b_in = (B_INPUT == "CASCADE") ? BCIN : B;

	/* A input registers (AREG = 0, 1, 2) */
	reg [29:0] a1_r, a2_r;
	initial begin
		a1_r = 30'd0;
		a2_r = 30'd0;
	end
	always @(posedge CLK) begin
		if (RSTA) begin
			a1_r <= 30'd0;
			a2_r <= 30'd0;
		end else begin
			if (CEA1)
				a1_r <= a_in;
			if (CEA2)
				a2_r <= (AREG == 2) ? a1_r : a_in;
		end
	end
	wire [29:0] a_mux = (AREG == 0) ? a_in : a2_r;
	assign ACOUT = (ACASCREG == 0) ? a_in : ((ACASCREG == 1 && AREG == 2) ? a1_r : a2_r);

	/* B input registers (BREG = 0, 1, 2) */
	reg [17:0] b1_r, b2_r;
	initial begin
		b1_r = 18'd0;
		b2_r = 18'd0;
	end
	always @(posedge CLK) begin
		if (RSTB) begin
			b1_r <= 18'd0;
			b2_r <= 18'd0;
		end else begin
			if (CEB1)
				b1_r <= b_in;
			if (CEB2)
				b2_r <= (BREG == 2) ? b1_r : b_in;
		end
	end
	wire [17:0] b_mux = (BREG == 0) ? b_in : b2_r;
	assign BCOUT = (BCASCREG == 0) ? b_in : ((BCASCREG == 1 && BREG == 2) ? b1_r : b2_r);

	/* C, D, control registers */
	reg [47:0] c_r;
	reg [24:0] d_r;
	reg [6:0] opmode_r;
	reg [3:0] alumode_r;
	reg [4:0] inmode_r;
	reg carryin_r;
	reg [2:0] carryinsel_r;
	initial begin
		c_r = 48'd0;
		d_r = 25'd0;
		opmode_r = 7'd0;
		alumode_r = 4'd0;
		inmode_r = 5'd0;
		carryin_r = 1'b0;
		carryinsel_r = 3'd0;
	end
	always @(posedge CLK) begin
		if (RSTC) c_r <= 48'd0;
		else if (CEC) c_r <= C;

		if (RSTD) d_r <= 25'd0;
		else if (CED) d_r <= D;

		if (RSTCTRL) begin
			opmode_r <= 7'd0;
			carryinsel_r <= 3'd0;
		end else if (CECTRL) begin
			opmode_r <= OPMODE;
			carryinsel_r <= CARRYINSEL;
		end

		if (RSTALUMODE) alumode_r <= 4'd0;
		else if (CEALUMODE) alumode_r <= ALUMODE;

		if (RSTINMODE) inmode_r <= 5'd0;
		else if (CEINMODE) inmode_r <= INMODE;

		if (RSTALLCARRYIN) carryin_r <= 1'b0;
		else if (CECARRYIN) carryin_r <= CARRYIN;
	end
	wire [47:0] c_mux = (CREG == 0) ? C : c_r;
	wire [24:0] d_mux = (DREG == 0) ? D : d_r;
	wire [6:0] opmode_m = (OPMODEREG == 0) ? OPMODE : opmode_r;
	wire [3:0] alumode_m = (ALUMODEREG == 0) ? ALUMODE : alumode_r;
	wire [4:0] inmode_m = (INMODEREG == 0) ? INMODE : inmode_r;
	wire cin_m = (CARRYINREG == 0) ? CARRYIN : carryin_r;
	wire [2:0] cinsel_m = (CARRYINSELREG == 0) ? CARRYINSEL : carryinsel_r;

	/* Pre-adder (when USE_DPORT == "TRUE") and INMODE selection */
	wire [24:0] a_inm = inmode_m[0] ? ((AREG == 0) ? a_in[24:0] : a1_r[24:0]) : a_mux[24:0];
	wire [24:0] a_gated = inmode_m[1] ? 25'd0 : a_inm;
	wire [24:0] d_gated = inmode_m[2] ? d_mux : 25'd0;
	wire [24:0] ad_comb = inmode_m[3] ? (d_gated - a_gated) : (d_gated + a_gated);
	reg [24:0] ad_r;
	initial ad_r = 25'd0;
	always @(posedge CLK) begin
		if (RSTD) ad_r <= 25'd0;
		else if (CEAD) ad_r <= ad_comb;
	end
	wire [24:0] a_mult = (USE_DPORT == "TRUE") ? ((ADREG == 0) ? ad_comb : ad_r) : a_gated;
	wire [17:0] b_mult = inmode_m[4] ? ((BREG == 0) ? b_in : b1_r) : b_mux;

	/* 25 x 18 signed multiplier -> 43-bit signed -> 48-bit sign-extended */
	wire signed [42:0] mult_raw = (USE_MULT == "NONE") ? 43'sd0 :
		($signed(a_mult) * $signed(b_mult));
	wire [47:0] mult_ext = {{5{mult_raw[42]}}, mult_raw};

	reg [47:0] m_r;
	initial m_r = 48'd0;
	always @(posedge CLK) begin
		if (RSTM) m_r <= 48'd0;
		else if (CEM) m_r <= mult_ext;
	end
	wire [47:0] m_mux = (MREG == 0) ? mult_ext : m_r;

	/* P output register */
	reg [47:0] p_r;
	initial p_r = 48'd0;

	/* X, Y, Z muxes (UG479) */
	reg [47:0] x_val, y_val, z_val;
	always @(*) begin
		case (opmode_m[1:0])
			2'b00: x_val = 48'd0;
			2'b01: x_val = m_mux;
			2'b10: x_val = p_r;
			2'b11: x_val = {a_mux, b_mux};
		endcase
		case (opmode_m[3:2])
			2'b00: y_val = 48'd0;
			2'b01: y_val = 48'd0;	/* completes M partial product with X=01 */
			2'b10: y_val = 48'hFFFFFFFFFFFF;
			2'b11: y_val = c_mux;
		endcase
		case (opmode_m[6:4])
			3'b000: z_val = 48'd0;
			3'b001: z_val = PCIN;
			3'b010: z_val = p_r;
			3'b011: z_val = c_mux;
			3'b100: z_val = p_r;
			3'b101: z_val = {{17{PCIN[47]}}, PCIN[47:17]};
			3'b110: z_val = {{17{p_r[47]}}, p_r[47:17]};
			default: z_val = 48'd0;
		endcase
	end

	wire cin_eff = (cinsel_m == 3'b010) ? CARRYCASCIN : cin_m;

	/* 48-bit ALU */
	reg [48:0] alu_ext;
	always @(*) begin
		case (alumode_m)
			4'b0000: alu_ext = {1'b0, z_val} + {1'b0, x_val} + {1'b0, y_val} + {48'd0, cin_eff};
			4'b0011: alu_ext = {1'b0, z_val} - ({1'b0, x_val} + {1'b0, y_val} + {48'd0, cin_eff});
			4'b0001: alu_ext = {1'b0, ~z_val} + {1'b0, x_val} + {1'b0, y_val} + {48'd0, cin_eff};
			4'b0010: alu_ext = ~({1'b0, z_val} + {1'b0, x_val} + {1'b0, y_val} + {48'd0, cin_eff});
			default: alu_ext = {1'b0, z_val} + {1'b0, x_val} + {1'b0, y_val} + {48'd0, cin_eff};
		endcase
	end
	wire [47:0] alu_out = alu_ext[47:0];

	always @(posedge CLK) begin
		if (RSTP) p_r <= 48'd0;
		else if (CEP) p_r <= alu_out;
	end

	assign P = (PREG == 0) ? alu_out : p_r;
	assign PCOUT = P;
	assign CARRYOUT = {alu_ext[48], 3'b000};
	assign CARRYCASCOUT = alu_ext[48];
	assign MULTSIGNOUT = m_mux[47];
	assign PATTERNDETECT = 1'b0;
	assign PATTERNBDETECT = 1'b0;
	assign OVERFLOW = 1'b0;
	assign UNDERFLOW = 1'b0;

	wire unused_ok = &{1'b0, MULTSIGNIN};
endmodule

`default_nettype wire
