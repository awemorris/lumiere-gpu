/*
 * Behavioral simulation models for Synopsys DesignWare primitives
 * wrapped by the dw library (atg3-asic/lib/dw). Used only for simulation and lint.
 */

`timescale 1ns / 1ps
`default_nettype none

module DW01_add #(
	parameter width = 8
) (
	input wire [width-1:0] A,
	input wire [width-1:0] B,
	input wire CI,
	output wire [width-1:0] SUM,
	output wire CO
);
	assign {CO, SUM} = {1'b0, A} + {1'b0, B} + {{width{1'b0}}, CI};
endmodule

module DW01_sub #(
	parameter width = 8
) (
	input wire [width-1:0] A,
	input wire [width-1:0] B,
	input wire CI,
	output wire [width-1:0] DIFF,
	output wire CO
);
	assign {CO, DIFF} = {1'b0, A} - {1'b0, B} - {{width{1'b0}}, CI};
endmodule

module DW01_addsub #(
	parameter width = 8
) (
	input wire [width-1:0] A,
	input wire [width-1:0] B,
	input wire CI,
	input wire ADD_SUB,
	output wire [width-1:0] SUM,
	output wire CO
);
	assign {CO, SUM} = ADD_SUB
		? ({1'b0, A} - {1'b0, B} - {{width{1'b0}}, CI})
		: ({1'b0, A} + {1'b0, B} + {{width{1'b0}}, CI});
endmodule

module DW02_mult #(
	parameter A_width = 8,
	parameter B_width = 8
) (
	input wire [A_width-1:0] A,
	input wire [B_width-1:0] B,
	input wire TC,
	output reg [A_width+B_width-1:0] PRODUCT
);
	always @(*) begin
		if (TC)
			PRODUCT = $signed(A) * $signed(B);
		else
			PRODUCT = A * B;
	end
endmodule

module DW_mult_pipe #(
	parameter a_width = 8,
	parameter b_width = 8,
	parameter num_stages = 2,
	parameter stall_mode = 1,
	parameter rst_mode = 0,
	parameter op_iso_mode = 0
) (
	input wire clk,
	input wire rst_n,
	input wire en,
	input wire tc,
	input wire [a_width-1:0] a,
	input wire [b_width-1:0] b,
	output wire [a_width+b_width-1:0] product
);
	localparam ST = (num_stages > 1) ? (num_stages - 1) : 1;
	reg [a_width+b_width-1:0] prod_c;
	always @(*) begin
		if (tc)
			prod_c = $signed(a) * $signed(b);
		else
			prod_c = a * b;
	end
	reg [a_width+b_width-1:0] pipe [0:ST-1];
	integer i;
	always @(posedge clk) begin
		if (rst_mode != 0 && !rst_n) begin
			for (i = 0; i < ST; i = i + 1)
				pipe[i] <= {(a_width+b_width){1'b0}};
		end else if (stall_mode == 0 || en) begin
			pipe[0] <= prod_c;
			for (i = 1; i < ST; i = i + 1)
				pipe[i] <= pipe[i - 1];
		end
	end
	assign product = pipe[ST - 1];
	wire unused_ok = &{1'b0, op_iso_mode[0], rst_n};
endmodule

module DW_fp_addsub #(
	parameter sig_width = 23,
	parameter exp_width = 8,
	parameter ieee_compliance = 0
) (
	input wire [sig_width+exp_width:0] a,
	input wire [sig_width+exp_width:0] b,
	input wire [2:0] rnd,
	input wire op,
	output reg [sig_width+exp_width:0] z,
	output reg [7:0] status
);
	/* Behavioral IEEE-754 single-precision add/sub (FTZ/DAZ, RNE) */
	function [31:0] fp32_addsub_fn;
		input [31:0] fa;
		input [31:0] fb;
		input fop;
		reg sa, sb, sr;
		reg [7:0] ea, eb, e_big, e_diff;
		reg [23:0] ma, mb, m_big, m_sml;
		reg [26:0] ext_sml;
		reg [27:0] ext_sum;
		reg [4:0] lz;
		reg [23:0] m_norm;
		reg [8:0] e_norm;
		reg g, r_bit, s_bit, rnd_up, nan_a, nan_b, inf_a, inf_b, za, zb;
		integer i;
		begin
			sa = fa[31];
			sb = fb[31] ^ fop;
			ea = fa[30:23];
			eb = fb[30:23];
			za = (ea == 8'd0);
			zb = (eb == 8'd0);
			nan_a = (ea == 8'hFF) && (fa[22:0] != 23'd0);
			nan_b = (eb == 8'hFF) && (fb[22:0] != 23'd0);
			inf_a = (ea == 8'hFF) && (fa[22:0] == 23'd0);
			inf_b = (eb == 8'hFF) && (fb[22:0] == 23'd0);
			ma = za ? 24'd0 : {1'b1, fa[22:0]};
			mb = zb ? 24'd0 : {1'b1, fb[22:0]};
			if (nan_a || nan_b) begin
				fp32_addsub_fn = 32'h7FC00000;
			end else if (inf_a && inf_b) begin
				fp32_addsub_fn = (sa == sb) ? {sa, 8'hFF, 23'd0} : 32'h7FC00000;
			end else if (inf_a) begin
				fp32_addsub_fn = {sa, 8'hFF, 23'd0};
			end else if (inf_b) begin
				fp32_addsub_fn = {sb, 8'hFF, 23'd0};
			end else if (za && zb) begin
				fp32_addsub_fn = {sa & sb, 31'd0};
			end else begin
				if ({ea, ma} >= {eb, mb}) begin
					sr = sa; e_big = ea; m_big = ma; m_sml = mb; e_diff = ea - eb;
				end else begin
					sr = sb; e_big = eb; m_big = mb; m_sml = ma; e_diff = eb - ea;
				end
				if (e_diff >= 8'd27) begin
					ext_sml = {26'd0, |m_sml};
				end else begin
					ext_sml = {m_sml, 3'b000} >> e_diff;
					if (e_diff > 8'd3) begin
						for (i = 0; i < 24; i = i + 1)
							if (i < (e_diff - 3) && m_sml[i])
								ext_sml[0] = 1'b1;
					end
				end
				if (sa == sb) begin
					ext_sum = {1'b0, m_big, 3'b000} + {1'b0, ext_sml};
					if (ext_sum[27]) begin
						e_norm = {1'b0, e_big} + 9'd1;
						m_norm = ext_sum[27:4];
						g = ext_sum[3]; r_bit = ext_sum[2]; s_bit = ext_sum[1] | ext_sum[0];
					end else begin
						e_norm = {1'b0, e_big};
						m_norm = ext_sum[26:3];
						g = ext_sum[2]; r_bit = ext_sum[1]; s_bit = ext_sum[0];
					end
				end else begin
					ext_sum = {1'b0, m_big, 3'b000} - {1'b0, ext_sml};
					if (ext_sum == 28'd0) begin
						fp32_addsub_fn = 32'd0;
						e_norm = 9'd0;
						m_norm = 24'd0;
						g = 1'b0; r_bit = 1'b0; s_bit = 1'b0;
					end else begin
						lz = 5'd0;
						for (i = 26; i >= 0; i = i - 1)
							if (ext_sum[26:0] >> (26 - i) == 0 && lz == (26 - i))
								lz = lz + 5'd1;
						/* simpler CLZ */
						lz = 5'd0;
						while (lz < 5'd27 && ext_sum[26 - lz] == 1'b0)
							lz = lz + 5'd1;
						if ({4'd0, lz} >= {1'b0, e_big}) begin
							e_norm = 9'd0;
							m_norm = 24'd0;
							g = 1'b0; r_bit = 1'b0; s_bit = 1'b0;
						end else begin
							e_norm = {1'b0, e_big} - {4'd0, lz};
							ext_sum = ext_sum << lz;
							m_norm = ext_sum[26:3];
							g = ext_sum[2]; r_bit = ext_sum[1]; s_bit = ext_sum[0];
						end
					end
				end
				if (e_norm == 9'd0 && m_norm == 24'd0) begin
					fp32_addsub_fn = 32'd0;
				end else begin
					rnd_up = g && (r_bit || s_bit || m_norm[0]);
					if (rnd_up) begin
						if (m_norm == 24'hFFFFFF) begin
							m_norm = 24'h800000;
							e_norm = e_norm + 9'd1;
						end else begin
							m_norm = m_norm + 24'd1;
						end
					end
					if (e_norm >= 9'd255)
						fp32_addsub_fn = {sr, 8'hFF, 23'd0};
					else if (e_norm == 9'd0)
						fp32_addsub_fn = {sr, 31'd0};
					else
						fp32_addsub_fn = {sr, e_norm[7:0], m_norm[22:0]};
				end
			end
		end
	endfunction

	always @(*) begin
		z = fp32_addsub_fn(a, b, op);
		status = 8'd0;
	end
	wire unused_ok = &{1'b0, rnd, ieee_compliance[0]};
endmodule

module DW_fp_mult #(
	parameter sig_width = 23,
	parameter exp_width = 8,
	parameter ieee_compliance = 0
) (
	input wire [sig_width+exp_width:0] a,
	input wire [sig_width+exp_width:0] b,
	input wire [2:0] rnd,
	output reg [sig_width+exp_width:0] z,
	output reg [7:0] status
);
	function [31:0] fp32_mul_fn;
		input [31:0] fa;
		input [31:0] fb;
		reg sr, za, zb, nan_a, nan_b, inf_a, inf_b;
		reg [7:0] ea, eb;
		reg [23:0] ma, mb, m_norm;
		reg [47:0] prod;
		reg signed [9:0] e_norm;
		reg g, r_bit, s_bit, rnd_up;
		begin
			sr = fa[31] ^ fb[31];
			ea = fa[30:23]; eb = fb[30:23];
			za = (ea == 8'd0); zb = (eb == 8'd0);
			nan_a = (ea == 8'hFF) && (fa[22:0] != 23'd0);
			nan_b = (eb == 8'hFF) && (fb[22:0] != 23'd0);
			inf_a = (ea == 8'hFF) && (fa[22:0] == 23'd0);
			inf_b = (eb == 8'hFF) && (fb[22:0] == 23'd0);
			if (nan_a || nan_b || (inf_a && zb) || (inf_b && za)) begin
				fp32_mul_fn = 32'h7FC00000;
			end else if (inf_a || inf_b) begin
				fp32_mul_fn = {sr, 8'hFF, 23'd0};
			end else if (za || zb) begin
				fp32_mul_fn = {sr, 31'd0};
			end else begin
				ma = {1'b1, fa[22:0]};
				mb = {1'b1, fb[22:0]};
				prod = ma * mb;
				e_norm = $signed({2'b00, ea}) + $signed({2'b00, eb}) - 10'sd127;
				if (prod[47]) begin
					m_norm = prod[47:24];
					g = prod[23]; r_bit = prod[22]; s_bit = |prod[21:0];
					e_norm = e_norm + 10'sd1;
				end else begin
					m_norm = prod[46:23];
					g = prod[22]; r_bit = prod[21]; s_bit = |prod[20:0];
				end
				rnd_up = g && (r_bit || s_bit || m_norm[0]);
				if (rnd_up) begin
					if (m_norm == 24'hFFFFFF) begin
						m_norm = 24'h800000;
						e_norm = e_norm + 10'sd1;
					end else begin
						m_norm = m_norm + 24'd1;
					end
				end
				if (e_norm >= 10'sd255)
					fp32_mul_fn = {sr, 8'hFF, 23'd0};
				else if (e_norm <= 10'sd0)
					fp32_mul_fn = {sr, 31'd0};
				else
					fp32_mul_fn = {sr, e_norm[7:0], m_norm[22:0]};
			end
		end
	endfunction

	always @(*) begin
		z = fp32_mul_fn(a, b);
		status = 8'd0;
	end
	wire unused_ok = &{1'b0, rnd, ieee_compliance[0]};
endmodule

`default_nettype wire
