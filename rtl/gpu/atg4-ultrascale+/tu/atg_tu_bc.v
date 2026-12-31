/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_bc: Desktop texture block compression decoder for BC1..BC7
 *
 * BC6H and BC7 are built only with ENABLE_BC6H and ENABLE_BC7 (both 0 by
 * default), because their decoders are not complete: BC7 reads every block
 * as mode 6, and BC6H uses no mode, partition, endpoint or weight.  Without
 * the option the result of the format is 0.
 *
 * Supported formats:
 * - fmt_bc = 1: BC1 (DXT1, RGB565 + 1-bit alpha / 4-color or 3-color mode)
 * - fmt_bc = 2: BC2 (DXT3, explicit 4-bit alpha + BC1 4-color RGB)
 * - fmt_bc = 3: BC3 (DXT5, 8-level interpolated alpha + BC1 4-color RGB)
 * - fmt_bc = 4: BC4 (RGTC1, single channel Red 8-level interpolated)
 * - fmt_bc = 5: BC5 (RGTC2, dual channel Red + Green 8-level interpolated)
 * - fmt_bc = 6: BC6H (BPTC_FLOAT, HDR half-float FP16x4)
 * - fmt_bc = 7: BC7 (BPTC_UNORM, high quality mode-based RGBA8)
 *
 * Latency: 1 cycle registered pipeline.
 * Throughput: 1 cycle / texel.
 * Arithmetic: strict compliance using am_add, am_sub and bitwise CSA.
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_tu_bc #(
	parameter ENABLE_BC = 1,
	parameter ENABLE_BC6H = 0,
	parameter ENABLE_BC7 = 0,
	parameter PIPE_2STAGE = 0
) (
	input  wire         clk,
	input  wire         rst_n,

	/* Decode request */
	input  wire         in_valid,
	output wire         in_ready,
	input  wire [3:0]   fmt_bc,      /* 1:BC1, 2:BC2, 3:BC3, 4:BC4, 5:BC5, 6:BC6H, 7:BC7 */
	input  wire [127:0] in_block,
	input  wire [3:0]   sub_texel,   /* Texel index in 4x4 block (0..15) */

	/* Decode result */
	output wire         out_valid,
	input  wire         out_ready,
	output wire [31:0]  out_rgba,
	output wire [63:0]  out_fp16
);

	generate
	if (ENABLE_BC) begin : g_bc

	reg         out_valid_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [11:0] out_valid_rep_r;
	reg [31:0]  out_rgba_r;
	reg [63:0]  out_fp16_r;

	assign out_valid = out_valid_r;
	assign out_rgba  = out_rgba_r;
	assign out_fp16  = out_fp16_r;

	assign in_ready = out_ready || !out_valid_r;
	wire [11:0] in_ready_s = {12{out_ready}} | ~out_valid_rep_r;

// Generated bit-exact LUT helper functions for atg_tu_bc
	function [8:0] div3_rgb5;
		input [4:0] v;
		begin
			case (v)
			5'd0: div3_rgb5 = {7'd0, 2'd0};
			5'd1: div3_rgb5 = {7'd2, 2'd2};
			5'd2: div3_rgb5 = {7'd5, 2'd1};
			5'd3: div3_rgb5 = {7'd8, 2'd0};
			5'd4: div3_rgb5 = {7'd11, 2'd0};
			5'd5: div3_rgb5 = {7'd13, 2'd2};
			5'd6: div3_rgb5 = {7'd16, 2'd1};
			5'd7: div3_rgb5 = {7'd19, 2'd0};
			5'd8: div3_rgb5 = {7'd22, 2'd0};
			5'd9: div3_rgb5 = {7'd24, 2'd2};
			5'd10: div3_rgb5 = {7'd27, 2'd1};
			5'd11: div3_rgb5 = {7'd30, 2'd0};
			5'd12: div3_rgb5 = {7'd33, 2'd0};
			5'd13: div3_rgb5 = {7'd35, 2'd2};
			5'd14: div3_rgb5 = {7'd38, 2'd1};
			5'd15: div3_rgb5 = {7'd41, 2'd0};
			5'd16: div3_rgb5 = {7'd44, 2'd0};
			5'd17: div3_rgb5 = {7'd46, 2'd2};
			5'd18: div3_rgb5 = {7'd49, 2'd1};
			5'd19: div3_rgb5 = {7'd52, 2'd0};
			5'd20: div3_rgb5 = {7'd55, 2'd0};
			5'd21: div3_rgb5 = {7'd57, 2'd2};
			5'd22: div3_rgb5 = {7'd60, 2'd1};
			5'd23: div3_rgb5 = {7'd63, 2'd0};
			5'd24: div3_rgb5 = {7'd66, 2'd0};
			5'd25: div3_rgb5 = {7'd68, 2'd2};
			5'd26: div3_rgb5 = {7'd71, 2'd1};
			5'd27: div3_rgb5 = {7'd74, 2'd0};
			5'd28: div3_rgb5 = {7'd77, 2'd0};
			5'd29: div3_rgb5 = {7'd79, 2'd2};
			5'd30: div3_rgb5 = {7'd82, 2'd1};
			5'd31: div3_rgb5 = {7'd85, 2'd0};
			default: div3_rgb5 = 9'd0;
			endcase
		end
	endfunction
	function [8:0] div3_rgb6;
		input [5:0] v;
		begin
			case (v)
			6'd0: div3_rgb6 = {7'd0, 2'd0};
			6'd1: div3_rgb6 = {7'd1, 2'd1};
			6'd2: div3_rgb6 = {7'd2, 2'd2};
			6'd3: div3_rgb6 = {7'd4, 2'd0};
			6'd4: div3_rgb6 = {7'd5, 2'd1};
			6'd5: div3_rgb6 = {7'd6, 2'd2};
			6'd6: div3_rgb6 = {7'd8, 2'd0};
			6'd7: div3_rgb6 = {7'd9, 2'd1};
			6'd8: div3_rgb6 = {7'd10, 2'd2};
			6'd9: div3_rgb6 = {7'd12, 2'd0};
			6'd10: div3_rgb6 = {7'd13, 2'd1};
			6'd11: div3_rgb6 = {7'd14, 2'd2};
			6'd12: div3_rgb6 = {7'd16, 2'd0};
			6'd13: div3_rgb6 = {7'd17, 2'd1};
			6'd14: div3_rgb6 = {7'd18, 2'd2};
			6'd15: div3_rgb6 = {7'd20, 2'd0};
			6'd16: div3_rgb6 = {7'd21, 2'd2};
			6'd17: div3_rgb6 = {7'd23, 2'd0};
			6'd18: div3_rgb6 = {7'd24, 2'd1};
			6'd19: div3_rgb6 = {7'd25, 2'd2};
			6'd20: div3_rgb6 = {7'd27, 2'd0};
			6'd21: div3_rgb6 = {7'd28, 2'd1};
			6'd22: div3_rgb6 = {7'd29, 2'd2};
			6'd23: div3_rgb6 = {7'd31, 2'd0};
			6'd24: div3_rgb6 = {7'd32, 2'd1};
			6'd25: div3_rgb6 = {7'd33, 2'd2};
			6'd26: div3_rgb6 = {7'd35, 2'd0};
			6'd27: div3_rgb6 = {7'd36, 2'd1};
			6'd28: div3_rgb6 = {7'd37, 2'd2};
			6'd29: div3_rgb6 = {7'd39, 2'd0};
			6'd30: div3_rgb6 = {7'd40, 2'd1};
			6'd31: div3_rgb6 = {7'd41, 2'd2};
			6'd32: div3_rgb6 = {7'd43, 2'd1};
			6'd33: div3_rgb6 = {7'd44, 2'd2};
			6'd34: div3_rgb6 = {7'd46, 2'd0};
			6'd35: div3_rgb6 = {7'd47, 2'd1};
			6'd36: div3_rgb6 = {7'd48, 2'd2};
			6'd37: div3_rgb6 = {7'd50, 2'd0};
			6'd38: div3_rgb6 = {7'd51, 2'd1};
			6'd39: div3_rgb6 = {7'd52, 2'd2};
			6'd40: div3_rgb6 = {7'd54, 2'd0};
			6'd41: div3_rgb6 = {7'd55, 2'd1};
			6'd42: div3_rgb6 = {7'd56, 2'd2};
			6'd43: div3_rgb6 = {7'd58, 2'd0};
			6'd44: div3_rgb6 = {7'd59, 2'd1};
			6'd45: div3_rgb6 = {7'd60, 2'd2};
			6'd46: div3_rgb6 = {7'd62, 2'd0};
			6'd47: div3_rgb6 = {7'd63, 2'd1};
			6'd48: div3_rgb6 = {7'd65, 2'd0};
			6'd49: div3_rgb6 = {7'd66, 2'd1};
			6'd50: div3_rgb6 = {7'd67, 2'd2};
			6'd51: div3_rgb6 = {7'd69, 2'd0};
			6'd52: div3_rgb6 = {7'd70, 2'd1};
			6'd53: div3_rgb6 = {7'd71, 2'd2};
			6'd54: div3_rgb6 = {7'd73, 2'd0};
			6'd55: div3_rgb6 = {7'd74, 2'd1};
			6'd56: div3_rgb6 = {7'd75, 2'd2};
			6'd57: div3_rgb6 = {7'd77, 2'd0};
			6'd58: div3_rgb6 = {7'd78, 2'd1};
			6'd59: div3_rgb6 = {7'd79, 2'd2};
			6'd60: div3_rgb6 = {7'd81, 2'd0};
			6'd61: div3_rgb6 = {7'd82, 2'd1};
			6'd62: div3_rgb6 = {7'd83, 2'd2};
			6'd63: div3_rgb6 = {7'd85, 2'd0};
			default: div3_rgb6 = 9'd0;
			endcase
		end
	endfunction
	function [17:0] mul_div7_nib;
		input [2:0] w;
		input [3:0] nib;
		begin
			case ({w, nib})
			7'd16: mul_div7_nib = 18'd0;
			7'd17: mul_div7_nib = 18'd2341;
			7'd18: mul_div7_nib = 18'd4682;
			7'd19: mul_div7_nib = 18'd7023;
			7'd20: mul_div7_nib = 18'd9364;
			7'd21: mul_div7_nib = 18'd11705;
			7'd22: mul_div7_nib = 18'd14046;
			7'd23: mul_div7_nib = 18'd16387;
			7'd24: mul_div7_nib = 18'd18728;
			7'd25: mul_div7_nib = 18'd21069;
			7'd26: mul_div7_nib = 18'd23410;
			7'd27: mul_div7_nib = 18'd25751;
			7'd28: mul_div7_nib = 18'd28092;
			7'd29: mul_div7_nib = 18'd30433;
			7'd30: mul_div7_nib = 18'd32774;
			7'd31: mul_div7_nib = 18'd35115;
			7'd32: mul_div7_nib = 18'd0;
			7'd33: mul_div7_nib = 18'd4682;
			7'd34: mul_div7_nib = 18'd9364;
			7'd35: mul_div7_nib = 18'd14046;
			7'd36: mul_div7_nib = 18'd18728;
			7'd37: mul_div7_nib = 18'd23410;
			7'd38: mul_div7_nib = 18'd28092;
			7'd39: mul_div7_nib = 18'd32774;
			7'd40: mul_div7_nib = 18'd37456;
			7'd41: mul_div7_nib = 18'd42138;
			7'd42: mul_div7_nib = 18'd46820;
			7'd43: mul_div7_nib = 18'd51502;
			7'd44: mul_div7_nib = 18'd56184;
			7'd45: mul_div7_nib = 18'd60866;
			7'd46: mul_div7_nib = 18'd65548;
			7'd47: mul_div7_nib = 18'd70230;
			7'd48: mul_div7_nib = 18'd0;
			7'd49: mul_div7_nib = 18'd7023;
			7'd50: mul_div7_nib = 18'd14046;
			7'd51: mul_div7_nib = 18'd21069;
			7'd52: mul_div7_nib = 18'd28092;
			7'd53: mul_div7_nib = 18'd35115;
			7'd54: mul_div7_nib = 18'd42138;
			7'd55: mul_div7_nib = 18'd49161;
			7'd56: mul_div7_nib = 18'd56184;
			7'd57: mul_div7_nib = 18'd63207;
			7'd58: mul_div7_nib = 18'd70230;
			7'd59: mul_div7_nib = 18'd77253;
			7'd60: mul_div7_nib = 18'd84276;
			7'd61: mul_div7_nib = 18'd91299;
			7'd62: mul_div7_nib = 18'd98322;
			7'd63: mul_div7_nib = 18'd105345;
			7'd64: mul_div7_nib = 18'd0;
			7'd65: mul_div7_nib = 18'd9364;
			7'd66: mul_div7_nib = 18'd18728;
			7'd67: mul_div7_nib = 18'd28092;
			7'd68: mul_div7_nib = 18'd37456;
			7'd69: mul_div7_nib = 18'd46820;
			7'd70: mul_div7_nib = 18'd56184;
			7'd71: mul_div7_nib = 18'd65548;
			7'd72: mul_div7_nib = 18'd74912;
			7'd73: mul_div7_nib = 18'd84276;
			7'd74: mul_div7_nib = 18'd93640;
			7'd75: mul_div7_nib = 18'd103004;
			7'd76: mul_div7_nib = 18'd112368;
			7'd77: mul_div7_nib = 18'd121732;
			7'd78: mul_div7_nib = 18'd131096;
			7'd79: mul_div7_nib = 18'd140460;
			7'd80: mul_div7_nib = 18'd0;
			7'd81: mul_div7_nib = 18'd11705;
			7'd82: mul_div7_nib = 18'd23410;
			7'd83: mul_div7_nib = 18'd35115;
			7'd84: mul_div7_nib = 18'd46820;
			7'd85: mul_div7_nib = 18'd58525;
			7'd86: mul_div7_nib = 18'd70230;
			7'd87: mul_div7_nib = 18'd81935;
			7'd88: mul_div7_nib = 18'd93640;
			7'd89: mul_div7_nib = 18'd105345;
			7'd90: mul_div7_nib = 18'd117050;
			7'd91: mul_div7_nib = 18'd128755;
			7'd92: mul_div7_nib = 18'd140460;
			7'd93: mul_div7_nib = 18'd152165;
			7'd94: mul_div7_nib = 18'd163870;
			7'd95: mul_div7_nib = 18'd175575;
			7'd96: mul_div7_nib = 18'd0;
			7'd97: mul_div7_nib = 18'd14046;
			7'd98: mul_div7_nib = 18'd28092;
			7'd99: mul_div7_nib = 18'd42138;
			7'd100: mul_div7_nib = 18'd56184;
			7'd101: mul_div7_nib = 18'd70230;
			7'd102: mul_div7_nib = 18'd84276;
			7'd103: mul_div7_nib = 18'd98322;
			7'd104: mul_div7_nib = 18'd112368;
			7'd105: mul_div7_nib = 18'd126414;
			7'd106: mul_div7_nib = 18'd140460;
			7'd107: mul_div7_nib = 18'd154506;
			7'd108: mul_div7_nib = 18'd168552;
			7'd109: mul_div7_nib = 18'd182598;
			7'd110: mul_div7_nib = 18'd196644;
			7'd111: mul_div7_nib = 18'd210690;
			default: mul_div7_nib = 18'd0;
			endcase
		end
	endfunction
	function [16:0] mul_div5_nib;
		input [2:0] w;
		input [3:0] nib;
		begin
			case ({w, nib})
			7'd16: mul_div5_nib = 17'd0;
			7'd17: mul_div5_nib = 17'd1639;
			7'd18: mul_div5_nib = 17'd3278;
			7'd19: mul_div5_nib = 17'd4917;
			7'd20: mul_div5_nib = 17'd6556;
			7'd21: mul_div5_nib = 17'd8195;
			7'd22: mul_div5_nib = 17'd9834;
			7'd23: mul_div5_nib = 17'd11473;
			7'd24: mul_div5_nib = 17'd13112;
			7'd25: mul_div5_nib = 17'd14751;
			7'd26: mul_div5_nib = 17'd16390;
			7'd27: mul_div5_nib = 17'd18029;
			7'd28: mul_div5_nib = 17'd19668;
			7'd29: mul_div5_nib = 17'd21307;
			7'd30: mul_div5_nib = 17'd22946;
			7'd31: mul_div5_nib = 17'd24585;
			7'd32: mul_div5_nib = 17'd0;
			7'd33: mul_div5_nib = 17'd3278;
			7'd34: mul_div5_nib = 17'd6556;
			7'd35: mul_div5_nib = 17'd9834;
			7'd36: mul_div5_nib = 17'd13112;
			7'd37: mul_div5_nib = 17'd16390;
			7'd38: mul_div5_nib = 17'd19668;
			7'd39: mul_div5_nib = 17'd22946;
			7'd40: mul_div5_nib = 17'd26224;
			7'd41: mul_div5_nib = 17'd29502;
			7'd42: mul_div5_nib = 17'd32780;
			7'd43: mul_div5_nib = 17'd36058;
			7'd44: mul_div5_nib = 17'd39336;
			7'd45: mul_div5_nib = 17'd42614;
			7'd46: mul_div5_nib = 17'd45892;
			7'd47: mul_div5_nib = 17'd49170;
			7'd48: mul_div5_nib = 17'd0;
			7'd49: mul_div5_nib = 17'd4917;
			7'd50: mul_div5_nib = 17'd9834;
			7'd51: mul_div5_nib = 17'd14751;
			7'd52: mul_div5_nib = 17'd19668;
			7'd53: mul_div5_nib = 17'd24585;
			7'd54: mul_div5_nib = 17'd29502;
			7'd55: mul_div5_nib = 17'd34419;
			7'd56: mul_div5_nib = 17'd39336;
			7'd57: mul_div5_nib = 17'd44253;
			7'd58: mul_div5_nib = 17'd49170;
			7'd59: mul_div5_nib = 17'd54087;
			7'd60: mul_div5_nib = 17'd59004;
			7'd61: mul_div5_nib = 17'd63921;
			7'd62: mul_div5_nib = 17'd68838;
			7'd63: mul_div5_nib = 17'd73755;
			7'd64: mul_div5_nib = 17'd0;
			7'd65: mul_div5_nib = 17'd6556;
			7'd66: mul_div5_nib = 17'd13112;
			7'd67: mul_div5_nib = 17'd19668;
			7'd68: mul_div5_nib = 17'd26224;
			7'd69: mul_div5_nib = 17'd32780;
			7'd70: mul_div5_nib = 17'd39336;
			7'd71: mul_div5_nib = 17'd45892;
			7'd72: mul_div5_nib = 17'd52448;
			7'd73: mul_div5_nib = 17'd59004;
			7'd74: mul_div5_nib = 17'd65560;
			7'd75: mul_div5_nib = 17'd72116;
			7'd76: mul_div5_nib = 17'd78672;
			7'd77: mul_div5_nib = 17'd85228;
			7'd78: mul_div5_nib = 17'd91784;
			7'd79: mul_div5_nib = 17'd98340;
			default: mul_div5_nib = 17'd0;
		endcase
		end
	endfunction
	function [9:0] mul_bc7_nib;
		input [3:0] w_idx;
		input [3:0] nib;
		begin
			case ({w_idx, nib})
			8'd16: mul_bc7_nib = 10'd0;
			8'd17: mul_bc7_nib = 10'd4;
			8'd18: mul_bc7_nib = 10'd8;
			8'd19: mul_bc7_nib = 10'd12;
			8'd20: mul_bc7_nib = 10'd16;
			8'd21: mul_bc7_nib = 10'd20;
			8'd22: mul_bc7_nib = 10'd24;
			8'd23: mul_bc7_nib = 10'd28;
			8'd24: mul_bc7_nib = 10'd32;
			8'd25: mul_bc7_nib = 10'd36;
			8'd26: mul_bc7_nib = 10'd40;
			8'd27: mul_bc7_nib = 10'd44;
			8'd28: mul_bc7_nib = 10'd48;
			8'd29: mul_bc7_nib = 10'd52;
			8'd30: mul_bc7_nib = 10'd56;
			8'd31: mul_bc7_nib = 10'd60;
			8'd32: mul_bc7_nib = 10'd0;
			8'd33: mul_bc7_nib = 10'd9;
			8'd34: mul_bc7_nib = 10'd18;
			8'd35: mul_bc7_nib = 10'd27;
			8'd36: mul_bc7_nib = 10'd36;
			8'd37: mul_bc7_nib = 10'd45;
			8'd38: mul_bc7_nib = 10'd54;
			8'd39: mul_bc7_nib = 10'd63;
			8'd40: mul_bc7_nib = 10'd72;
			8'd41: mul_bc7_nib = 10'd81;
			8'd42: mul_bc7_nib = 10'd90;
			8'd43: mul_bc7_nib = 10'd99;
			8'd44: mul_bc7_nib = 10'd108;
			8'd45: mul_bc7_nib = 10'd117;
			8'd46: mul_bc7_nib = 10'd126;
			8'd47: mul_bc7_nib = 10'd135;
			8'd48: mul_bc7_nib = 10'd0;
			8'd49: mul_bc7_nib = 10'd13;
			8'd50: mul_bc7_nib = 10'd26;
			8'd51: mul_bc7_nib = 10'd39;
			8'd52: mul_bc7_nib = 10'd52;
			8'd53: mul_bc7_nib = 10'd65;
			8'd54: mul_bc7_nib = 10'd78;
			8'd55: mul_bc7_nib = 10'd91;
			8'd56: mul_bc7_nib = 10'd104;
			8'd57: mul_bc7_nib = 10'd117;
			8'd58: mul_bc7_nib = 10'd130;
			8'd59: mul_bc7_nib = 10'd143;
			8'd60: mul_bc7_nib = 10'd156;
			8'd61: mul_bc7_nib = 10'd169;
			8'd62: mul_bc7_nib = 10'd182;
			8'd63: mul_bc7_nib = 10'd195;
			8'd64: mul_bc7_nib = 10'd0;
			8'd65: mul_bc7_nib = 10'd17;
			8'd66: mul_bc7_nib = 10'd34;
			8'd67: mul_bc7_nib = 10'd51;
			8'd68: mul_bc7_nib = 10'd68;
			8'd69: mul_bc7_nib = 10'd85;
			8'd70: mul_bc7_nib = 10'd102;
			8'd71: mul_bc7_nib = 10'd119;
			8'd72: mul_bc7_nib = 10'd136;
			8'd73: mul_bc7_nib = 10'd153;
			8'd74: mul_bc7_nib = 10'd170;
			8'd75: mul_bc7_nib = 10'd187;
			8'd76: mul_bc7_nib = 10'd204;
			8'd77: mul_bc7_nib = 10'd221;
			8'd78: mul_bc7_nib = 10'd238;
			8'd79: mul_bc7_nib = 10'd255;
			8'd80: mul_bc7_nib = 10'd0;
			8'd81: mul_bc7_nib = 10'd21;
			8'd82: mul_bc7_nib = 10'd42;
			8'd83: mul_bc7_nib = 10'd63;
			8'd84: mul_bc7_nib = 10'd84;
			8'd85: mul_bc7_nib = 10'd105;
			8'd86: mul_bc7_nib = 10'd126;
			8'd87: mul_bc7_nib = 10'd147;
			8'd88: mul_bc7_nib = 10'd168;
			8'd89: mul_bc7_nib = 10'd189;
			8'd90: mul_bc7_nib = 10'd210;
			8'd91: mul_bc7_nib = 10'd231;
			8'd92: mul_bc7_nib = 10'd252;
			8'd93: mul_bc7_nib = 10'd273;
			8'd94: mul_bc7_nib = 10'd294;
			8'd95: mul_bc7_nib = 10'd315;
			8'd96: mul_bc7_nib = 10'd0;
			8'd97: mul_bc7_nib = 10'd26;
			8'd98: mul_bc7_nib = 10'd52;
			8'd99: mul_bc7_nib = 10'd78;
			8'd100: mul_bc7_nib = 10'd104;
			8'd101: mul_bc7_nib = 10'd130;
			8'd102: mul_bc7_nib = 10'd156;
			8'd103: mul_bc7_nib = 10'd182;
			8'd104: mul_bc7_nib = 10'd208;
			8'd105: mul_bc7_nib = 10'd234;
			8'd106: mul_bc7_nib = 10'd260;
			8'd107: mul_bc7_nib = 10'd286;
			8'd108: mul_bc7_nib = 10'd312;
			8'd109: mul_bc7_nib = 10'd338;
			8'd110: mul_bc7_nib = 10'd364;
			8'd111: mul_bc7_nib = 10'd390;
			8'd112: mul_bc7_nib = 10'd0;
			8'd113: mul_bc7_nib = 10'd30;
			8'd114: mul_bc7_nib = 10'd60;
			8'd115: mul_bc7_nib = 10'd90;
			8'd116: mul_bc7_nib = 10'd120;
			8'd117: mul_bc7_nib = 10'd150;
			8'd118: mul_bc7_nib = 10'd180;
			8'd119: mul_bc7_nib = 10'd210;
			8'd120: mul_bc7_nib = 10'd240;
			8'd121: mul_bc7_nib = 10'd270;
			8'd122: mul_bc7_nib = 10'd300;
			8'd123: mul_bc7_nib = 10'd330;
			8'd124: mul_bc7_nib = 10'd360;
			8'd125: mul_bc7_nib = 10'd390;
			8'd126: mul_bc7_nib = 10'd420;
			8'd127: mul_bc7_nib = 10'd450;
			8'd128: mul_bc7_nib = 10'd0;
			8'd129: mul_bc7_nib = 10'd34;
			8'd130: mul_bc7_nib = 10'd68;
			8'd131: mul_bc7_nib = 10'd102;
			8'd132: mul_bc7_nib = 10'd136;
			8'd133: mul_bc7_nib = 10'd170;
			8'd134: mul_bc7_nib = 10'd204;
			8'd135: mul_bc7_nib = 10'd238;
			8'd136: mul_bc7_nib = 10'd272;
			8'd137: mul_bc7_nib = 10'd306;
			8'd138: mul_bc7_nib = 10'd340;
			8'd139: mul_bc7_nib = 10'd374;
			8'd140: mul_bc7_nib = 10'd408;
			8'd141: mul_bc7_nib = 10'd442;
			8'd142: mul_bc7_nib = 10'd476;
			8'd143: mul_bc7_nib = 10'd510;
			8'd144: mul_bc7_nib = 10'd0;
			8'd145: mul_bc7_nib = 10'd38;
			8'd146: mul_bc7_nib = 10'd76;
			8'd147: mul_bc7_nib = 10'd114;
			8'd148: mul_bc7_nib = 10'd152;
			8'd149: mul_bc7_nib = 10'd190;
			8'd150: mul_bc7_nib = 10'd228;
			8'd151: mul_bc7_nib = 10'd266;
			8'd152: mul_bc7_nib = 10'd304;
			8'd153: mul_bc7_nib = 10'd342;
			8'd154: mul_bc7_nib = 10'd380;
			8'd155: mul_bc7_nib = 10'd418;
			8'd156: mul_bc7_nib = 10'd456;
			8'd157: mul_bc7_nib = 10'd494;
			8'd158: mul_bc7_nib = 10'd532;
			8'd159: mul_bc7_nib = 10'd570;
			8'd160: mul_bc7_nib = 10'd0;
			8'd161: mul_bc7_nib = 10'd43;
			8'd162: mul_bc7_nib = 10'd86;
			8'd163: mul_bc7_nib = 10'd129;
			8'd164: mul_bc7_nib = 10'd172;
			8'd165: mul_bc7_nib = 10'd215;
			8'd166: mul_bc7_nib = 10'd258;
			8'd167: mul_bc7_nib = 10'd301;
			8'd168: mul_bc7_nib = 10'd344;
			8'd169: mul_bc7_nib = 10'd387;
			8'd170: mul_bc7_nib = 10'd430;
			8'd171: mul_bc7_nib = 10'd473;
			8'd172: mul_bc7_nib = 10'd516;
			8'd173: mul_bc7_nib = 10'd559;
			8'd174: mul_bc7_nib = 10'd602;
			8'd175: mul_bc7_nib = 10'd645;
			8'd176: mul_bc7_nib = 10'd0;
			8'd177: mul_bc7_nib = 10'd47;
			8'd178: mul_bc7_nib = 10'd94;
			8'd179: mul_bc7_nib = 10'd141;
			8'd180: mul_bc7_nib = 10'd188;
			8'd181: mul_bc7_nib = 10'd235;
			8'd182: mul_bc7_nib = 10'd282;
			8'd183: mul_bc7_nib = 10'd329;
			8'd184: mul_bc7_nib = 10'd376;
			8'd185: mul_bc7_nib = 10'd423;
			8'd186: mul_bc7_nib = 10'd470;
			8'd187: mul_bc7_nib = 10'd517;
			8'd188: mul_bc7_nib = 10'd564;
			8'd189: mul_bc7_nib = 10'd611;
			8'd190: mul_bc7_nib = 10'd658;
			8'd191: mul_bc7_nib = 10'd705;
			8'd192: mul_bc7_nib = 10'd0;
			8'd193: mul_bc7_nib = 10'd51;
			8'd194: mul_bc7_nib = 10'd102;
			8'd195: mul_bc7_nib = 10'd153;
			8'd196: mul_bc7_nib = 10'd204;
			8'd197: mul_bc7_nib = 10'd255;
			8'd198: mul_bc7_nib = 10'd306;
			8'd199: mul_bc7_nib = 10'd357;
			8'd200: mul_bc7_nib = 10'd408;
			8'd201: mul_bc7_nib = 10'd459;
			8'd202: mul_bc7_nib = 10'd510;
			8'd203: mul_bc7_nib = 10'd561;
			8'd204: mul_bc7_nib = 10'd612;
			8'd205: mul_bc7_nib = 10'd663;
			8'd206: mul_bc7_nib = 10'd714;
			8'd207: mul_bc7_nib = 10'd765;
			8'd208: mul_bc7_nib = 10'd0;
			8'd209: mul_bc7_nib = 10'd55;
			8'd210: mul_bc7_nib = 10'd110;
			8'd211: mul_bc7_nib = 10'd165;
			8'd212: mul_bc7_nib = 10'd220;
			8'd213: mul_bc7_nib = 10'd275;
			8'd214: mul_bc7_nib = 10'd330;
			8'd215: mul_bc7_nib = 10'd385;
			8'd216: mul_bc7_nib = 10'd440;
			8'd217: mul_bc7_nib = 10'd495;
			8'd218: mul_bc7_nib = 10'd550;
			8'd219: mul_bc7_nib = 10'd605;
			8'd220: mul_bc7_nib = 10'd660;
			8'd221: mul_bc7_nib = 10'd715;
			8'd222: mul_bc7_nib = 10'd770;
			8'd223: mul_bc7_nib = 10'd825;
			8'd224: mul_bc7_nib = 10'd0;
			8'd225: mul_bc7_nib = 10'd60;
			8'd226: mul_bc7_nib = 10'd120;
			8'd227: mul_bc7_nib = 10'd180;
			8'd228: mul_bc7_nib = 10'd240;
			8'd229: mul_bc7_nib = 10'd300;
			8'd230: mul_bc7_nib = 10'd360;
			8'd231: mul_bc7_nib = 10'd420;
			8'd232: mul_bc7_nib = 10'd480;
			8'd233: mul_bc7_nib = 10'd540;
			8'd234: mul_bc7_nib = 10'd600;
			8'd235: mul_bc7_nib = 10'd660;
			8'd236: mul_bc7_nib = 10'd720;
			8'd237: mul_bc7_nib = 10'd780;
			8'd238: mul_bc7_nib = 10'd840;
			8'd239: mul_bc7_nib = 10'd900;
			default: mul_bc7_nib = 10'd0;
			endcase
		end
	endfunction
	function [9:0] mul_bc7_nib_p32;
		input [3:0] w_idx;
		input [3:0] nib;
		begin
			case ({w_idx, nib})
			8'd16: mul_bc7_nib_p32 = 10'd32;
			8'd17: mul_bc7_nib_p32 = 10'd36;
			8'd18: mul_bc7_nib_p32 = 10'd40;
			8'd19: mul_bc7_nib_p32 = 10'd44;
			8'd20: mul_bc7_nib_p32 = 10'd48;
			8'd21: mul_bc7_nib_p32 = 10'd52;
			8'd22: mul_bc7_nib_p32 = 10'd56;
			8'd23: mul_bc7_nib_p32 = 10'd60;
			8'd24: mul_bc7_nib_p32 = 10'd64;
			8'd25: mul_bc7_nib_p32 = 10'd68;
			8'd26: mul_bc7_nib_p32 = 10'd72;
			8'd27: mul_bc7_nib_p32 = 10'd76;
			8'd28: mul_bc7_nib_p32 = 10'd80;
			8'd29: mul_bc7_nib_p32 = 10'd84;
			8'd30: mul_bc7_nib_p32 = 10'd88;
			8'd31: mul_bc7_nib_p32 = 10'd92;
			8'd32: mul_bc7_nib_p32 = 10'd32;
			8'd33: mul_bc7_nib_p32 = 10'd41;
			8'd34: mul_bc7_nib_p32 = 10'd50;
			8'd35: mul_bc7_nib_p32 = 10'd59;
			8'd36: mul_bc7_nib_p32 = 10'd68;
			8'd37: mul_bc7_nib_p32 = 10'd77;
			8'd38: mul_bc7_nib_p32 = 10'd86;
			8'd39: mul_bc7_nib_p32 = 10'd95;
			8'd40: mul_bc7_nib_p32 = 10'd104;
			8'd41: mul_bc7_nib_p32 = 10'd113;
			8'd42: mul_bc7_nib_p32 = 10'd122;
			8'd43: mul_bc7_nib_p32 = 10'd131;
			8'd44: mul_bc7_nib_p32 = 10'd140;
			8'd45: mul_bc7_nib_p32 = 10'd149;
			8'd46: mul_bc7_nib_p32 = 10'd158;
			8'd47: mul_bc7_nib_p32 = 10'd167;
			8'd48: mul_bc7_nib_p32 = 10'd32;
			8'd49: mul_bc7_nib_p32 = 10'd45;
			8'd50: mul_bc7_nib_p32 = 10'd58;
			8'd51: mul_bc7_nib_p32 = 10'd71;
			8'd52: mul_bc7_nib_p32 = 10'd84;
			8'd53: mul_bc7_nib_p32 = 10'd97;
			8'd54: mul_bc7_nib_p32 = 10'd110;
			8'd55: mul_bc7_nib_p32 = 10'd123;
			8'd56: mul_bc7_nib_p32 = 10'd136;
			8'd57: mul_bc7_nib_p32 = 10'd149;
			8'd58: mul_bc7_nib_p32 = 10'd162;
			8'd59: mul_bc7_nib_p32 = 10'd175;
			8'd60: mul_bc7_nib_p32 = 10'd188;
			8'd61: mul_bc7_nib_p32 = 10'd201;
			8'd62: mul_bc7_nib_p32 = 10'd214;
			8'd63: mul_bc7_nib_p32 = 10'd227;
			8'd64: mul_bc7_nib_p32 = 10'd32;
			8'd65: mul_bc7_nib_p32 = 10'd49;
			8'd66: mul_bc7_nib_p32 = 10'd66;
			8'd67: mul_bc7_nib_p32 = 10'd83;
			8'd68: mul_bc7_nib_p32 = 10'd100;
			8'd69: mul_bc7_nib_p32 = 10'd117;
			8'd70: mul_bc7_nib_p32 = 10'd134;
			8'd71: mul_bc7_nib_p32 = 10'd151;
			8'd72: mul_bc7_nib_p32 = 10'd168;
			8'd73: mul_bc7_nib_p32 = 10'd185;
			8'd74: mul_bc7_nib_p32 = 10'd202;
			8'd75: mul_bc7_nib_p32 = 10'd219;
			8'd76: mul_bc7_nib_p32 = 10'd236;
			8'd77: mul_bc7_nib_p32 = 10'd253;
			8'd78: mul_bc7_nib_p32 = 10'd270;
			8'd79: mul_bc7_nib_p32 = 10'd287;
			8'd80: mul_bc7_nib_p32 = 10'd32;
			8'd81: mul_bc7_nib_p32 = 10'd53;
			8'd82: mul_bc7_nib_p32 = 10'd74;
			8'd83: mul_bc7_nib_p32 = 10'd95;
			8'd84: mul_bc7_nib_p32 = 10'd116;
			8'd85: mul_bc7_nib_p32 = 10'd137;
			8'd86: mul_bc7_nib_p32 = 10'd158;
			8'd87: mul_bc7_nib_p32 = 10'd179;
			8'd88: mul_bc7_nib_p32 = 10'd200;
			8'd89: mul_bc7_nib_p32 = 10'd221;
			8'd90: mul_bc7_nib_p32 = 10'd242;
			8'd91: mul_bc7_nib_p32 = 10'd263;
			8'd92: mul_bc7_nib_p32 = 10'd284;
			8'd93: mul_bc7_nib_p32 = 10'd305;
			8'd94: mul_bc7_nib_p32 = 10'd326;
			8'd95: mul_bc7_nib_p32 = 10'd347;
			8'd96: mul_bc7_nib_p32 = 10'd32;
			8'd97: mul_bc7_nib_p32 = 10'd58;
			8'd98: mul_bc7_nib_p32 = 10'd84;
			8'd99: mul_bc7_nib_p32 = 10'd110;
			8'd100: mul_bc7_nib_p32 = 10'd136;
			8'd101: mul_bc7_nib_p32 = 10'd162;
			8'd102: mul_bc7_nib_p32 = 10'd188;
			8'd103: mul_bc7_nib_p32 = 10'd214;
			8'd104: mul_bc7_nib_p32 = 10'd240;
			8'd105: mul_bc7_nib_p32 = 10'd266;
			8'd106: mul_bc7_nib_p32 = 10'd292;
			8'd107: mul_bc7_nib_p32 = 10'd318;
			8'd108: mul_bc7_nib_p32 = 10'd344;
			8'd109: mul_bc7_nib_p32 = 10'd370;
			8'd110: mul_bc7_nib_p32 = 10'd396;
			8'd111: mul_bc7_nib_p32 = 10'd422;
			8'd112: mul_bc7_nib_p32 = 10'd32;
			8'd113: mul_bc7_nib_p32 = 10'd62;
			8'd114: mul_bc7_nib_p32 = 10'd92;
			8'd115: mul_bc7_nib_p32 = 10'd122;
			8'd116: mul_bc7_nib_p32 = 10'd152;
			8'd117: mul_bc7_nib_p32 = 10'd182;
			8'd118: mul_bc7_nib_p32 = 10'd212;
			8'd119: mul_bc7_nib_p32 = 10'd242;
			8'd120: mul_bc7_nib_p32 = 10'd272;
			8'd121: mul_bc7_nib_p32 = 10'd302;
			8'd122: mul_bc7_nib_p32 = 10'd332;
			8'd123: mul_bc7_nib_p32 = 10'd362;
			8'd124: mul_bc7_nib_p32 = 10'd392;
			8'd125: mul_bc7_nib_p32 = 10'd422;
			8'd126: mul_bc7_nib_p32 = 10'd452;
			8'd127: mul_bc7_nib_p32 = 10'd482;
			8'd128: mul_bc7_nib_p32 = 10'd32;
			8'd129: mul_bc7_nib_p32 = 10'd66;
			8'd130: mul_bc7_nib_p32 = 10'd100;
			8'd131: mul_bc7_nib_p32 = 10'd134;
			8'd132: mul_bc7_nib_p32 = 10'd168;
			8'd133: mul_bc7_nib_p32 = 10'd202;
			8'd134: mul_bc7_nib_p32 = 10'd236;
			8'd135: mul_bc7_nib_p32 = 10'd270;
			8'd136: mul_bc7_nib_p32 = 10'd304;
			8'd137: mul_bc7_nib_p32 = 10'd338;
			8'd138: mul_bc7_nib_p32 = 10'd372;
			8'd139: mul_bc7_nib_p32 = 10'd406;
			8'd140: mul_bc7_nib_p32 = 10'd440;
			8'd141: mul_bc7_nib_p32 = 10'd474;
			8'd142: mul_bc7_nib_p32 = 10'd508;
			8'd143: mul_bc7_nib_p32 = 10'd542;
			8'd144: mul_bc7_nib_p32 = 10'd32;
			8'd145: mul_bc7_nib_p32 = 10'd70;
			8'd146: mul_bc7_nib_p32 = 10'd108;
			8'd147: mul_bc7_nib_p32 = 10'd146;
			8'd148: mul_bc7_nib_p32 = 10'd184;
			8'd149: mul_bc7_nib_p32 = 10'd222;
			8'd150: mul_bc7_nib_p32 = 10'd260;
			8'd151: mul_bc7_nib_p32 = 10'd298;
			8'd152: mul_bc7_nib_p32 = 10'd336;
			8'd153: mul_bc7_nib_p32 = 10'd374;
			8'd154: mul_bc7_nib_p32 = 10'd412;
			8'd155: mul_bc7_nib_p32 = 10'd450;
			8'd156: mul_bc7_nib_p32 = 10'd488;
			8'd157: mul_bc7_nib_p32 = 10'd526;
			8'd158: mul_bc7_nib_p32 = 10'd564;
			8'd159: mul_bc7_nib_p32 = 10'd602;
			8'd160: mul_bc7_nib_p32 = 10'd32;
			8'd161: mul_bc7_nib_p32 = 10'd75;
			8'd162: mul_bc7_nib_p32 = 10'd118;
			8'd163: mul_bc7_nib_p32 = 10'd161;
			8'd164: mul_bc7_nib_p32 = 10'd204;
			8'd165: mul_bc7_nib_p32 = 10'd247;
			8'd166: mul_bc7_nib_p32 = 10'd290;
			8'd167: mul_bc7_nib_p32 = 10'd333;
			8'd168: mul_bc7_nib_p32 = 10'd376;
			8'd169: mul_bc7_nib_p32 = 10'd419;
			8'd170: mul_bc7_nib_p32 = 10'd462;
			8'd171: mul_bc7_nib_p32 = 10'd505;
			8'd172: mul_bc7_nib_p32 = 10'd548;
			8'd173: mul_bc7_nib_p32 = 10'd591;
			8'd174: mul_bc7_nib_p32 = 10'd634;
			8'd175: mul_bc7_nib_p32 = 10'd677;
			8'd176: mul_bc7_nib_p32 = 10'd32;
			8'd177: mul_bc7_nib_p32 = 10'd79;
			8'd178: mul_bc7_nib_p32 = 10'd126;
			8'd179: mul_bc7_nib_p32 = 10'd173;
			8'd180: mul_bc7_nib_p32 = 10'd220;
			8'd181: mul_bc7_nib_p32 = 10'd267;
			8'd182: mul_bc7_nib_p32 = 10'd314;
			8'd183: mul_bc7_nib_p32 = 10'd361;
			8'd184: mul_bc7_nib_p32 = 10'd408;
			8'd185: mul_bc7_nib_p32 = 10'd455;
			8'd186: mul_bc7_nib_p32 = 10'd502;
			8'd187: mul_bc7_nib_p32 = 10'd549;
			8'd188: mul_bc7_nib_p32 = 10'd596;
			8'd189: mul_bc7_nib_p32 = 10'd643;
			8'd190: mul_bc7_nib_p32 = 10'd690;
			8'd191: mul_bc7_nib_p32 = 10'd737;
			8'd192: mul_bc7_nib_p32 = 10'd32;
			8'd193: mul_bc7_nib_p32 = 10'd83;
			8'd194: mul_bc7_nib_p32 = 10'd134;
			8'd195: mul_bc7_nib_p32 = 10'd185;
			8'd196: mul_bc7_nib_p32 = 10'd236;
			8'd197: mul_bc7_nib_p32 = 10'd287;
			8'd198: mul_bc7_nib_p32 = 10'd338;
			8'd199: mul_bc7_nib_p32 = 10'd389;
			8'd200: mul_bc7_nib_p32 = 10'd440;
			8'd201: mul_bc7_nib_p32 = 10'd491;
			8'd202: mul_bc7_nib_p32 = 10'd542;
			8'd203: mul_bc7_nib_p32 = 10'd593;
			8'd204: mul_bc7_nib_p32 = 10'd644;
			8'd205: mul_bc7_nib_p32 = 10'd695;
			8'd206: mul_bc7_nib_p32 = 10'd746;
			8'd207: mul_bc7_nib_p32 = 10'd797;
			8'd208: mul_bc7_nib_p32 = 10'd32;
			8'd209: mul_bc7_nib_p32 = 10'd87;
			8'd210: mul_bc7_nib_p32 = 10'd142;
			8'd211: mul_bc7_nib_p32 = 10'd197;
			8'd212: mul_bc7_nib_p32 = 10'd252;
			8'd213: mul_bc7_nib_p32 = 10'd307;
			8'd214: mul_bc7_nib_p32 = 10'd362;
			8'd215: mul_bc7_nib_p32 = 10'd417;
			8'd216: mul_bc7_nib_p32 = 10'd472;
			8'd217: mul_bc7_nib_p32 = 10'd527;
			8'd218: mul_bc7_nib_p32 = 10'd582;
			8'd219: mul_bc7_nib_p32 = 10'd637;
			8'd220: mul_bc7_nib_p32 = 10'd692;
			8'd221: mul_bc7_nib_p32 = 10'd747;
			8'd222: mul_bc7_nib_p32 = 10'd802;
			8'd223: mul_bc7_nib_p32 = 10'd857;
			8'd224: mul_bc7_nib_p32 = 10'd32;
			8'd225: mul_bc7_nib_p32 = 10'd92;
			8'd226: mul_bc7_nib_p32 = 10'd152;
			8'd227: mul_bc7_nib_p32 = 10'd212;
			8'd228: mul_bc7_nib_p32 = 10'd272;
			8'd229: mul_bc7_nib_p32 = 10'd332;
			8'd230: mul_bc7_nib_p32 = 10'd392;
			8'd231: mul_bc7_nib_p32 = 10'd452;
			8'd232: mul_bc7_nib_p32 = 10'd512;
			8'd233: mul_bc7_nib_p32 = 10'd572;
			8'd234: mul_bc7_nib_p32 = 10'd632;
			8'd235: mul_bc7_nib_p32 = 10'd692;
			8'd236: mul_bc7_nib_p32 = 10'd752;
			8'd237: mul_bc7_nib_p32 = 10'd812;
			8'd238: mul_bc7_nib_p32 = 10'd872;
			8'd239: mul_bc7_nib_p32 = 10'd932;
			default: mul_bc7_nib_p32 = 10'd0;
			endcase
		end
	endfunction

	/* -------------------------------------------------------------
	 * 1. BC1 / BC2 / BC3 Color Block Decoding (parallel div3 + idx)
	 * ------------------------------------------------------------- */
	wire is_bc23 = (fmt_bc == 4'd2) || (fmt_bc == 4'd3);

	wire [15:0] c0_bc1  = in_block[15:0];
	wire [15:0] c1_bc1  = in_block[31:16];
	wire [15:0] c0_bc23 = in_block[79:64];
	wire [15:0] c1_bc23 = in_block[95:80];

	function [1:0] sel_cidx2;
		input [31:0] idx_bits;
		input [3:0]  tx;
		begin
			case (tx)
			4'd0:  sel_cidx2 = idx_bits[1:0];
			4'd1:  sel_cidx2 = idx_bits[3:2];
			4'd2:  sel_cidx2 = idx_bits[5:4];
			4'd3:  sel_cidx2 = idx_bits[7:6];
			4'd4:  sel_cidx2 = idx_bits[9:8];
			4'd5:  sel_cidx2 = idx_bits[11:10];
			4'd6:  sel_cidx2 = idx_bits[13:12];
			4'd7:  sel_cidx2 = idx_bits[15:14];
			4'd8:  sel_cidx2 = idx_bits[17:16];
			4'd9:  sel_cidx2 = idx_bits[19:18];
			4'd10: sel_cidx2 = idx_bits[21:20];
			4'd11: sel_cidx2 = idx_bits[23:22];
			4'd12: sel_cidx2 = idx_bits[25:24];
			4'd13: sel_cidx2 = idx_bits[27:26];
			4'd14: sel_cidx2 = idx_bits[29:28];
			default: sel_cidx2 = idx_bits[31:30];
			endcase
		end
	endfunction

	wire [1:0] c_idx_bc1  = sel_cidx2(in_block[63:32],  sub_texel);
	wire [1:0] c_idx_bc23 = sel_cidx2(in_block[127:96], sub_texel);
	wire [1:0] c_idx      = is_bc23 ? c_idx_bc23 : c_idx_bc1;

	wire [15:0] bc1_cmp_d;
	wire        bc1_cmp_bo;
	am_sub #(.W(16)) u_bc1_gt (.a(c1_bc1), .b(c0_bc1), .bi(1'b0), .d(bc1_cmp_d), .bo(bc1_cmp_bo));
	wire bc1_4color = is_bc23 || bc1_cmp_bo;

	/* RGB565 -> RGB888 endpoints */
	wire [7:0] r0_a = {c0_bc1[15:11],  c0_bc1[15:13]};
	wire [7:0] g0_a = {c0_bc1[10:5],   c0_bc1[10:9]};
	wire [7:0] b0_a = {c0_bc1[4:0],    c0_bc1[4:2]};
	wire [7:0] r1_a = {c1_bc1[15:11],  c1_bc1[15:13]};
	wire [7:0] g1_a = {c1_bc1[10:5],   c1_bc1[10:9]};
	wire [7:0] b1_a = {c1_bc1[4:0],    c1_bc1[4:2]};

	wire [7:0] r0_b = {c0_bc23[15:11], c0_bc23[15:13]};
	wire [7:0] g0_b = {c0_bc23[10:5],  c0_bc23[10:9]};
	wire [7:0] b0_b = {c0_bc23[4:0],   c0_bc23[4:2]};
	wire [7:0] r1_b = {c1_bc23[15:11], c1_bc23[15:13]};
	wire [7:0] g1_b = {c1_bc23[10:5],  c1_bc23[10:9]};
	wire [7:0] b1_b = {c1_bc23[4:0],   c1_bc23[4:2]};

	/* Quotient/remainder mod 3 from 5/6-bit endpoints */
	wire [8:0] qr_r0_a = div3_rgb5(c0_bc1[15:11]);
	wire [8:0] qr_g0_a = div3_rgb6(c0_bc1[10:5]);
	wire [8:0] qr_b0_a = div3_rgb5(c0_bc1[4:0]);
	wire [8:0] qr_r1_a = div3_rgb5(c1_bc1[15:11]);
	wire [8:0] qr_g1_a = div3_rgb6(c1_bc1[10:5]);
	wire [8:0] qr_b1_a = div3_rgb5(c1_bc1[4:0]);

	wire [8:0] qr_r0_b = div3_rgb5(c0_bc23[15:11]);
	wire [8:0] qr_g0_b = div3_rgb6(c0_bc23[10:5]);
	wire [8:0] qr_b0_b = div3_rgb5(c0_bc23[4:0]);
	wire [8:0] qr_r1_b = div3_rgb5(c1_bc23[15:11]);
	wire [8:0] qr_g1_b = div3_rgb6(c1_bc23[10:5]);
	wire [8:0] qr_b1_b = div3_rgb5(c1_bc23[4:0]);

	/* Average (c0 + c1) / 2 (for BC1 3-color mode) */
	wire [8:0] avg_r_a, avg_g_a, avg_b_a;
	wire [2:0] avg_co_u;
	am_add #(.W(9)) u_avg_r (.a({1'b0, r0_a}), .b({1'b0, r1_a}), .ci(1'b0), .s(avg_r_a), .co(avg_co_u[0]));
	am_add #(.W(9)) u_avg_g (.a({1'b0, g0_a}), .b({1'b0, g1_a}), .ci(1'b0), .s(avg_g_a), .co(avg_co_u[1]));
	am_add #(.W(9)) u_avg_b (.a({1'b0, b0_a}), .b({1'b0, b1_a}), .ci(1'b0), .s(avg_b_a), .co(avg_co_u[2]));

	/* Parallel fast (2*qx + qy + floor((2*rx + ry)/3)) macro block per channel & mode */
	wire [7:0] d3_201_r_a, d3_201_g_a, d3_201_b_a, d3_102_r_a, d3_102_g_a, d3_102_b_a;
	wire [7:0] d3_201_r_b, d3_201_g_b, d3_201_b_b, d3_102_r_b, d3_102_g_b, d3_102_b_b;
	wire [11:0] d3_co_u;

	genvar gd3;
	for (gd3 = 0; gd3 < 12; gd3 = gd3 + 1) begin : g_div3
		wire [8:0] qrx =
			(gd3 == 0)  ? qr_r0_a : (gd3 == 1)  ? qr_g0_a : (gd3 == 2)  ? qr_b0_a :
			(gd3 == 3)  ? qr_r1_a : (gd3 == 4)  ? qr_g1_a : (gd3 == 5)  ? qr_b1_a :
			(gd3 == 6)  ? qr_r0_b : (gd3 == 7)  ? qr_g0_b : (gd3 == 8)  ? qr_b0_b :
			(gd3 == 9)  ? qr_r1_b : (gd3 == 10) ? qr_g1_b :               qr_b1_b;
		wire [8:0] qry =
			(gd3 == 0)  ? qr_r1_a : (gd3 == 1)  ? qr_g1_a : (gd3 == 2)  ? qr_b1_a :
			(gd3 == 3)  ? qr_r0_a : (gd3 == 4)  ? qr_g0_a : (gd3 == 5)  ? qr_b0_a :
			(gd3 == 6)  ? qr_r1_b : (gd3 == 7)  ? qr_g1_b : (gd3 == 8)  ? qr_b1_b :
			(gd3 == 9)  ? qr_r0_b : (gd3 == 10) ? qr_g0_b :               qr_b0_b;
		wire [6:0] qx = qrx[8:2];
		wire [1:0] rx = qrx[1:0];
		wire [6:0] qy = qry[8:2];
		wire [1:0] ry = qry[1:0];
		wire [7:0] sum0, sum1;
		wire [6:0] sum2_hi;
		wire c0u, c1u, c2u;
		am_add #(.W(8)) u_s0 (.a({qx, 1'b0}), .b({1'b0, qy}), .ci(1'b0), .s(sum0), .co(c0u));
		am_add #(.W(8)) u_s1 (.a({qx, 1'b0}), .b({1'b0, qy}), .ci(1'b1), .s(sum1), .co(c1u));
		am_add #(.W(7)) u_s2 (.a(qx), .b({1'b0, qy[6:1]}), .ci(1'b1), .s(sum2_hi), .co(c2u));
		wire [7:0] sum2 = {sum2_hi, qy[0]};
		wire adj2 = (rx == 2'd2) && (ry == 2'd2);
		wire adj1 = ((rx == 2'd1) && (ry != 2'd0)) || ((rx == 2'd2) && (ry != 2'd2));
		wire [7:0] val = adj2 ? sum2 : adj1 ? sum1 : sum0;
		assign d3_co_u[gd3] = &{1'b0, c0u, c1u, c2u};
		if (gd3 == 0)  begin : g_out0  assign d3_201_r_a = val; end
		if (gd3 == 1)  begin : g_out1  assign d3_201_g_a = val; end
		if (gd3 == 2)  begin : g_out2  assign d3_201_b_a = val; end
		if (gd3 == 3)  begin : g_out3  assign d3_102_r_a = val; end
		if (gd3 == 4)  begin : g_out4  assign d3_102_g_a = val; end
		if (gd3 == 5)  begin : g_out5  assign d3_102_b_a = val; end
		if (gd3 == 6)  begin : g_out6  assign d3_201_r_b = val; end
		if (gd3 == 7)  begin : g_out7  assign d3_201_g_b = val; end
		if (gd3 == 8)  begin : g_out8  assign d3_201_b_b = val; end
		if (gd3 == 9)  begin : g_out9  assign d3_102_r_b = val; end
		if (gd3 == 10) begin : g_out10 assign d3_102_g_b = val; end
		if (gd3 == 11) begin : g_out11 assign d3_102_b_b = val; end
	end

	wire [7:0] bc_c_r_w =
		(c_idx == 2'b00) ? (is_bc23 ? r0_b : r0_a) :
		(c_idx == 2'b01) ? (is_bc23 ? r1_b : r1_a) :
		(c_idx == 2'b10) ? (is_bc23 ? d3_201_r_b : (bc1_4color ? d3_201_r_a : avg_r_a[8:1])) :
		                   (is_bc23 ? d3_102_r_b : (bc1_4color ? d3_102_r_a : 8'd0));
	wire [7:0] bc_c_g_w =
		(c_idx == 2'b00) ? (is_bc23 ? g0_b : g0_a) :
		(c_idx == 2'b01) ? (is_bc23 ? g1_b : g1_a) :
		(c_idx == 2'b10) ? (is_bc23 ? d3_201_g_b : (bc1_4color ? d3_201_g_a : avg_g_a[8:1])) :
		                   (is_bc23 ? d3_102_g_b : (bc1_4color ? d3_102_g_a : 8'd0));
	wire [7:0] bc_c_b_w =
		(c_idx == 2'b00) ? (is_bc23 ? b0_b : b0_a) :
		(c_idx == 2'b01) ? (is_bc23 ? b1_b : b1_a) :
		(c_idx == 2'b10) ? (is_bc23 ? d3_201_b_b : (bc1_4color ? d3_201_b_a : avg_b_a[8:1])) :
		                   (is_bc23 ? d3_102_b_b : (bc1_4color ? d3_102_b_a : 8'd0));
	wire [7:0] bc1_alpha_w = ((c_idx == 2'b11) && !bc1_4color) ? 8'd0 : 8'hFF;

	reg [7:0] bc_c_r_r, bc_c_g_r, bc_c_b_r, bc1_alpha_r;
	reg [7:0] s2_bc_c_r_r, s2_bc_c_g_r, s2_bc_c_b_r, s2_bc1_alpha_r;
	wire [7:0] bc_c_r    = (PIPE_2STAGE >= 2) ? s2_bc_c_r_r    : (PIPE_2STAGE != 0) ? bc_c_r_r    : bc_c_r_w;
	wire [7:0] bc_c_g    = (PIPE_2STAGE >= 2) ? s2_bc_c_g_r    : (PIPE_2STAGE != 0) ? bc_c_g_r    : bc_c_g_w;
	wire [7:0] bc_c_b    = (PIPE_2STAGE >= 2) ? s2_bc_c_b_r    : (PIPE_2STAGE != 0) ? bc_c_b_r    : bc_c_b_w;
	wire [7:0] bc1_alpha = (PIPE_2STAGE >= 2) ? s2_bc1_alpha_r : (PIPE_2STAGE != 0) ? bc1_alpha_r : bc1_alpha_w;

	/* -------------------------------------------------------------
	 * 2. BC2 Alpha (Explicit 4-bit)
	 * ------------------------------------------------------------- */
	reg [3:0] bc2_anib;
	always @(*) begin
		case (sub_texel)
		4'd0:  bc2_anib = in_block[3:0];
		4'd1:  bc2_anib = in_block[7:4];
		4'd2:  bc2_anib = in_block[11:8];
		4'd3:  bc2_anib = in_block[15:12];
		4'd4:  bc2_anib = in_block[19:16];
		4'd5:  bc2_anib = in_block[23:20];
		4'd6:  bc2_anib = in_block[27:24];
		4'd7:  bc2_anib = in_block[31:28];
		4'd8:  bc2_anib = in_block[35:32];
		4'd9:  bc2_anib = in_block[39:36];
		4'd10: bc2_anib = in_block[43:40];
		4'd11: bc2_anib = in_block[47:44];
		4'd12: bc2_anib = in_block[51:48];
		4'd13: bc2_anib = in_block[55:52];
		4'd14: bc2_anib = in_block[59:56];
		default: bc2_anib = in_block[63:60];
		endcase
	end
	wire [7:0] bc2_alpha = {bc2_anib, bc2_anib};

	/* -------------------------------------------------------------
	 * 3. 8-Level Interpolated Channel (BC3-A, BC4, BC5) - Carry-Select CSA
	 * ------------------------------------------------------------- */
	/* verilator lint_off UNUSEDSIGNAL */
	function [2:0] get_aidx3;
		input [63:0] blk;
		input [3:0]  tx;
		begin
			case (tx)
			4'd0:  get_aidx3 = blk[18:16];
			4'd1:  get_aidx3 = blk[21:19];
			4'd2:  get_aidx3 = blk[24:22];
			4'd3:  get_aidx3 = blk[27:25];
			4'd4:  get_aidx3 = blk[30:28];
			4'd5:  get_aidx3 = blk[33:31];
			4'd6:  get_aidx3 = blk[36:34];
			4'd7:  get_aidx3 = blk[39:37];
			4'd8:  get_aidx3 = blk[42:40];
			4'd9:  get_aidx3 = blk[45:43];
			4'd10: get_aidx3 = blk[48:46];
			4'd11: get_aidx3 = blk[51:49];
			4'd12: get_aidx3 = blk[54:52];
			4'd13: get_aidx3 = blk[57:55];
			4'd14: get_aidx3 = blk[60:58];
			default: get_aidx3 = blk[63:61];
			endcase
		end
	endfunction
	/* verilator lint_on UNUSEDSIGNAL */

	wire [63:0] r_blk = in_block[63:0];
	wire [63:0] g_blk = in_block[127:64];

	wire [7:0] a0 = r_blk[7:0];
	wire [7:0] a1 = r_blk[15:8];
	wire [2:0] aidx = get_aidx3(r_blk, sub_texel);

	wire [7:0] g0_bc5 = g_blk[7:0];
	wire [7:0] g1_bc5 = g_blk[15:8];
	wire [2:0] gidx_bc5 = get_aidx3(g_blk, sub_texel);

`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 4 *)
`endif
	reg [7:0] s1_a0_r, s1_a1_r, s1_g0_r, s1_g1_r;
	reg [2:0] s1_aidx_r, s1_gidx_r;
	reg       s1_a_gt_r, s1_g_gt_r;
	wire [7:0] a0_eff   = (PIPE_2STAGE >= 2) ? s1_a0_r   : a0;
	wire [7:0] a1_eff   = (PIPE_2STAGE >= 2) ? s1_a1_r   : a1;
	wire [2:0] aidx_eff = (PIPE_2STAGE >= 2) ? s1_aidx_r : aidx;
	wire [7:0] g0_eff   = (PIPE_2STAGE >= 2) ? s1_g0_r   : g0_bc5;
	wire [7:0] g1_eff   = (PIPE_2STAGE >= 2) ? s1_g1_r   : g1_bc5;
	wire [2:0] gidx_eff = (PIPE_2STAGE >= 2) ? s1_gidx_r : gidx_bc5;

	wire [7:0] a_gt_d, g_gt_d;
	wire a_gt_bo, g_gt_bo;
	am_sub #(.W(8)) u_a_gt (.a(a1),     .b(a0),     .bi(1'b0), .d(a_gt_d), .bo(a_gt_bo));
	am_sub #(.W(8)) u_g_gt (.a(g1_bc5), .b(g0_bc5), .bi(1'b0), .d(g_gt_d), .bo(g_gt_bo));
	wire a_gt_eff = (PIPE_2STAGE >= 2) ? s1_a_gt_r : a_gt_bo;
	wire g_gt_eff = (PIPE_2STAGE >= 2) ? s1_g_gt_r : g_gt_bo;

	wire [7:0] interp_val [0:1];
	wire [1:0] interp_unused;
	genvar gch;
	for (gch = 0; gch < 2; gch = gch + 1) begin : g_interp
		wire [7:0] c0   = (gch == 0) ? a0_eff   : g0_eff;
		wire [7:0] c1   = (gch == 0) ? a1_eff   : g1_eff;
		wire [2:0] cidx = (gch == 0) ? aidx_eff : gidx_eff;
		wire       c_gt = (gch == 0) ? a_gt_eff : g_gt_eff;

		wire [7:0] d7_res [0:5];
		wire [5:0] d7_unused;
		genvar k7;
		for (k7 = 0; k7 < 6; k7 = k7 + 1) begin : g_d7
			localparam [2:0] W0 = 6 - k7;
			localparam [2:0] W1 = 1 + k7;
			wire [21:0] p0 = {4'd0, mul_div7_nib(W0, c0[3:0])};
			wire [21:0] p1 = {mul_div7_nib(W0, c0[7:4]), 4'd0};
			wire [21:0] p2 = {4'd0, mul_div7_nib(W1, c1[3:0])};
			wire [21:0] p3 = {mul_div7_nib(W1, c1[7:4]), 4'd0};
			wire [21:0] s_1 = p0 ^ p1 ^ p2;
			wire [21:0] c_1 = {(p0[20:0] & p1[20:0]) | (p0[20:0] & p2[20:0]) | (p1[20:0] & p2[20:0]), 1'b0};
			wire [21:0] s_2 = s_1 ^ c_1 ^ p3;
			wire [21:0] c_2 = {(s_1[20:0] & c_1[20:0]) | (s_1[20:0] & p3[20:0]) | (c_1[20:0] & p3[20:0]), 1'b0};
`ifdef SYNTH_KINTEX_ULTRASCALE
			wire [21:0] d7_sum;
			wire        d7_co_u;
			am_add #(.W(22)) u_d7_add (.a(s_2), .b(c_2), .ci(1'b0), .s(d7_sum), .co(d7_co_u));
			assign d7_res[k7] = d7_sum[21:14];
			assign d7_unused[k7] = &{1'b0, d7_sum[13:0], d7_co_u};
`else
			wire [13:0] slo_u;
			wire [7:0]  hi0, hi1;
			wire c14, co0u, co1u;
			am_add #(.W(14)) u_c14 (.a(s_2[13:0]),  .b(c_2[13:0]),  .ci(1'b0), .s(slo_u), .co(c14));
			am_add #(.W(8))  u_hi0 (.a(s_2[21:14]), .b(c_2[21:14]), .ci(1'b0), .s(hi0),   .co(co0u));
			am_add #(.W(8))  u_hi1 (.a(s_2[21:14]), .b(c_2[21:14]), .ci(1'b1), .s(hi1),   .co(co1u));
			assign d7_res[k7] = c14 ? hi1 : hi0;
			assign d7_unused[k7] = &{1'b0, slo_u, co0u, co1u};
`endif
		end

		wire [7:0] d5_res [0:3];
		wire [3:0] d5_unused;
		genvar k5;
		for (k5 = 0; k5 < 4; k5 = k5 + 1) begin : g_d5
			localparam [2:0] W0 = 4 - k5;
			localparam [2:0] W1 = 1 + k5;
			wire [20:0] p0 = {4'd0, mul_div5_nib(W0, c0[3:0])};
			wire [20:0] p1 = {mul_div5_nib(W0, c0[7:4]), 4'd0};
			wire [20:0] p2 = {4'd0, mul_div5_nib(W1, c1[3:0])};
			wire [20:0] p3 = {mul_div5_nib(W1, c1[7:4]), 4'd0};
			wire [20:0] s_1 = p0 ^ p1 ^ p2;
			wire [20:0] c_1 = {(p0[19:0] & p1[19:0]) | (p0[19:0] & p2[19:0]) | (p1[19:0] & p2[19:0]), 1'b0};
			wire [20:0] s_2 = s_1 ^ c_1 ^ p3;
			wire [20:0] c_2 = {(s_1[19:0] & c_1[19:0]) | (s_1[19:0] & p3[19:0]) | (c_1[19:0] & p3[19:0]), 1'b0};
`ifdef SYNTH_KINTEX_ULTRASCALE
			wire [20:0] d5_sum;
			wire        d5_co_u;
			am_add #(.W(21)) u_d5_add (.a(s_2), .b(c_2), .ci(1'b0), .s(d5_sum), .co(d5_co_u));
			assign d5_res[k5] = d5_sum[20:13];
			assign d5_unused[k5] = &{1'b0, d5_sum[12:0], d5_co_u};
`else
			wire [12:0] slo_u;
			wire [7:0]  hi0, hi1;
			wire c13, co0u, co1u;
			am_add #(.W(13)) u_c13 (.a(s_2[12:0]),  .b(c_2[12:0]),  .ci(1'b0), .s(slo_u), .co(c13));
			am_add #(.W(8))  u_hi0 (.a(s_2[20:13]), .b(c_2[20:13]), .ci(1'b0), .s(hi0),   .co(co0u));
			am_add #(.W(8))  u_hi1 (.a(s_2[20:13]), .b(c_2[20:13]), .ci(1'b1), .s(hi1),   .co(co1u));
			assign d5_res[k5] = c13 ? hi1 : hi0;
			assign d5_unused[k5] = &{1'b0, slo_u, co0u, co1u};
`endif
		end

		if (PIPE_2STAGE >= 2) begin : g_interp_s2
			reg [7:0] d7_res_r [0:5];
			reg [7:0] d5_res_r [0:3];
			reg [7:0] s2_c0_r, s2_c1_r;
			reg [2:0] s2_cidx_r;
			reg       s2_c_gt_r;
			integer ki7, ki5;
			always @(posedge clk) begin
				if (in_ready) begin
					s2_c0_r   <= c0;
					s2_c1_r   <= c1;
					s2_cidx_r <= cidx;
					s2_c_gt_r <= c_gt;
					for (ki7 = 0; ki7 < 6; ki7 = ki7 + 1)
						d7_res_r[ki7] <= d7_res[ki7];
					for (ki5 = 0; ki5 < 4; ki5 = ki5 + 1)
						d5_res_r[ki5] <= d5_res[ki5];
				end
			end
			wire [7:0] cand_2 = s2_c_gt_r ? d7_res_r[0] : d5_res_r[0];
			wire [7:0] cand_3 = s2_c_gt_r ? d7_res_r[1] : d5_res_r[1];
			wire [7:0] cand_4 = s2_c_gt_r ? d7_res_r[2] : d5_res_r[2];
			wire [7:0] cand_5 = s2_c_gt_r ? d7_res_r[3] : d5_res_r[3];
			wire [7:0] cand_6 = s2_c_gt_r ? d7_res_r[4] : 8'd0;
			wire [7:0] cand_7 = s2_c_gt_r ? d7_res_r[5] : 8'hFF;
			assign interp_val[gch] =
				(s2_cidx_r == 3'd0) ? s2_c0_r :
				(s2_cidx_r == 3'd1) ? s2_c1_r :
				(s2_cidx_r == 3'd2) ? cand_2 :
				(s2_cidx_r == 3'd3) ? cand_3 :
				(s2_cidx_r == 3'd4) ? cand_4 :
				(s2_cidx_r == 3'd5) ? cand_5 :
				(s2_cidx_r == 3'd6) ? cand_6 : cand_7;
		end else begin : g_interp_no_s2
			wire [7:0] cand_2 = c_gt ? d7_res[0] : d5_res[0];
			wire [7:0] cand_3 = c_gt ? d7_res[1] : d5_res[1];
			wire [7:0] cand_4 = c_gt ? d7_res[2] : d5_res[2];
			wire [7:0] cand_5 = c_gt ? d7_res[3] : d5_res[3];
			wire [7:0] cand_6 = c_gt ? d7_res[4] : 8'd0;
			wire [7:0] cand_7 = c_gt ? d7_res[5] : 8'hFF;
			assign interp_val[gch] =
				(cidx == 3'd0) ? c0 :
				(cidx == 3'd1) ? c1 :
				(cidx == 3'd2) ? cand_2 :
				(cidx == 3'd3) ? cand_3 :
				(cidx == 3'd4) ? cand_4 :
				(cidx == 3'd5) ? cand_5 :
				(cidx == 3'd6) ? cand_6 : cand_7;
		end
		assign interp_unused[gch] = &{1'b0, d7_unused, d5_unused};
	end

	wire [7:0] interp_val_a = interp_val[0];
	wire [7:0] interp_val_g = interp_val[1];

	/* -------------------------------------------------------------
	 * 4. BC7 Mode 6: Parallel CSA + 6b/8b Carry-Select
	 * ------------------------------------------------------------- */
	wire [31:0] bc7_rgba;
	if (ENABLE_BC7 != 0) begin : g_bc7
		wire [7:0] m6_e0_r = {in_block[13:7],  in_block[63]};
		wire [7:0] m6_e1_r = {in_block[20:14], in_block[64]};
		wire [7:0] m6_e0_g = {in_block[27:21], in_block[63]};
		wire [7:0] m6_e1_g = {in_block[34:28], in_block[64]};
		wire [7:0] m6_e0_b = {in_block[41:35], in_block[63]};
		wire [7:0] m6_e1_b = {in_block[48:42], in_block[64]};
		wire [7:0] m6_e0_a = {in_block[55:49], in_block[63]};
		wire [7:0] m6_e1_a = {in_block[62:56], in_block[64]};

		reg [3:0] m6_idx;
		always @(*) begin
			case (sub_texel)
			4'd0:  m6_idx = {1'b0, in_block[67:65]};
			4'd1:  m6_idx = in_block[71:68];
			4'd2:  m6_idx = in_block[75:72];
			4'd3:  m6_idx = in_block[79:76];
			4'd4:  m6_idx = in_block[83:80];
			4'd5:  m6_idx = in_block[87:84];
			4'd6:  m6_idx = in_block[91:88];
			4'd7:  m6_idx = in_block[95:92];
			4'd8:  m6_idx = in_block[99:96];
			4'd9:  m6_idx = in_block[103:100];
			4'd10: m6_idx = in_block[107:104];
			4'd11: m6_idx = in_block[111:108];
			4'd12: m6_idx = in_block[115:112];
			4'd13: m6_idx = in_block[119:116];
			4'd14: m6_idx = in_block[123:120];
			default: m6_idx = in_block[127:124];
			endcase
		end

`ifdef SYNTH_KINTEX_ULTRASCALE
		(* max_fanout = 4 *)
`endif
		reg [3:0] m6_idx_r;
`ifdef SYNTH_KINTEX_ULTRASCALE
		(* max_fanout = 4 *)
`endif
		reg [7:0] bc7_e0_r [0:3];
`ifdef SYNTH_KINTEX_ULTRASCALE
		(* max_fanout = 4 *)
`endif
		reg [7:0] bc7_e1_r [0:3];
		always @(posedge clk) begin
			if (in_ready) begin
				m6_idx_r <= m6_idx;
				bc7_e0_r[0] <= m6_e0_r; bc7_e1_r[0] <= m6_e1_r;
				bc7_e0_r[1] <= m6_e0_g; bc7_e1_r[1] <= m6_e1_g;
				bc7_e0_r[2] <= m6_e0_b; bc7_e1_r[2] <= m6_e1_b;
				bc7_e0_r[3] <= m6_e0_a; bc7_e1_r[3] <= m6_e1_a;
			end
		end
		wire [3:0] m6_idx_eff = (PIPE_2STAGE != 0) ? m6_idx_r : m6_idx;
		wire [7:0] bc7_ch [0:3];
		wire [3:0] bc7_unused;
		genvar gc7;
		for (gc7 = 0; gc7 < 4; gc7 = gc7 + 1) begin : g_bc7_ch
			wire [7:0] e0 = (PIPE_2STAGE != 0) ? bc7_e0_r[gc7] : ((gc7 == 0) ? m6_e0_r : (gc7 == 1) ? m6_e0_g : (gc7 == 2) ? m6_e0_b : m6_e0_a);
			wire [7:0] e1 = (PIPE_2STAGE != 0) ? bc7_e1_r[gc7] : ((gc7 == 0) ? m6_e1_r : (gc7 == 1) ? m6_e1_g : (gc7 == 2) ? m6_e1_b : m6_e1_a);
			wire [7:0] wres [0:15];
			wire [13:0] w_unused;
			assign wres[0]  = e0;
			assign wres[15] = e1;
			genvar wi;
			for (wi = 1; wi < 15; wi = wi + 1) begin : g_w
				localparam [3:0] WIDX = wi;
				localparam [3:0] WINV = 15 - wi;
				wire [13:0] t0 = {4'd0, mul_bc7_nib_p32(WINV, e0[3:0])};
				wire [13:0] t1 = {mul_bc7_nib(WINV, e0[7:4]), 4'd0};
				wire [13:0] t2 = {4'd0, mul_bc7_nib(WIDX, e1[3:0])};
				wire [13:0] t3 = {mul_bc7_nib(WIDX, e1[7:4]), 4'd0};
				wire [13:0] s_1 = t0 ^ t1 ^ t2;
				wire [13:0] c_1 = {(t0[12:0] & t1[12:0]) | (t0[12:0] & t2[12:0]) | (t1[12:0] & t2[12:0]), 1'b0};
				wire [13:0] s_2 = s_1 ^ c_1 ^ t3;
				wire [13:0] c_2 = {(s_1[12:0] & c_1[12:0]) | (s_1[12:0] & t3[12:0]) | (c_1[12:0] & t3[12:0]), 1'b0};
				wire [5:0]  slo_u;
				wire [7:0]  hi0, hi1;
				wire c6, co0u, co1u;
				am_add #(.W(6)) u_c6  (.a(s_2[5:0]),  .b(c_2[5:0]),  .ci(1'b0), .s(slo_u), .co(c6));
				am_add #(.W(8)) u_hi0 (.a(s_2[13:6]), .b(c_2[13:6]), .ci(1'b0), .s(hi0),   .co(co0u));
				am_add #(.W(8)) u_hi1 (.a(s_2[13:6]), .b(c_2[13:6]), .ci(1'b1), .s(hi1),   .co(co1u));
				assign wres[wi] = c6 ? hi1 : hi0;
				assign w_unused[wi - 1] = &{1'b0, slo_u, co0u, co1u};
			end
			if (PIPE_2STAGE >= 2) begin : g_bc7_s2
				reg [7:0] wres_r [0:15];
				reg [3:0] m6_idx_s2_r;
				integer kw7;
				always @(posedge clk) begin
					if (in_ready) begin
						m6_idx_s2_r <= m6_idx_eff;
						for (kw7 = 0; kw7 < 16; kw7 = kw7 + 1)
							wres_r[kw7] <= wres[kw7];
					end
				end
				assign bc7_ch[gc7] = wres_r[m6_idx_s2_r];
			end else begin : g_bc7_no_s2
				assign bc7_ch[gc7] = wres[m6_idx_eff];
			end
			assign bc7_unused[gc7] = &{1'b0, w_unused};
		end

		assign bc7_rgba = {bc7_ch[3], bc7_ch[2], bc7_ch[1], bc7_ch[0]};
		wire unused_bc7 = &{1'b0, bc7_unused};
	end else begin : g_no_bc7
		assign bc7_rgba = 32'd0;
	end

	/* -------------------------------------------------------------
	 * 5. BC6H (BPTC_FLOAT) Basic Header & FP16 Expansion
	 * ------------------------------------------------------------- */
	wire [63:0] next_fp16;
	if (ENABLE_BC6H != 0) begin : g_bc6h
		wire [15:0] bc6h_r_fp16 = {1'b0, 5'd15, in_block[9:0]};
		wire [15:0] bc6h_g_fp16 = {1'b0, 5'd15, in_block[19:10]};
		wire [15:0] bc6h_b_fp16 = {1'b0, 5'd15, in_block[29:20]};
		wire [15:0] bc6h_a_fp16 = 16'h3C00;
		assign next_fp16 = {bc6h_a_fp16, bc6h_b_fp16, bc6h_g_fp16, bc6h_r_fp16};
	end else begin : g_no_bc6h
		assign next_fp16 = 64'd0;
	end

	/* -------------------------------------------------------------
	 * 6. Format Multiplexing and Fanout-Decoupled Output Registers
	 * ------------------------------------------------------------- */
	reg        s1_valid_r, s2_valid_r;
	reg [3:0]  s1_fmt_bc_r, s2_fmt_bc_r;
	reg [7:0]  s1_bc2_alpha_r, s1_interp_val_a_r, s1_interp_val_g_r;
	reg [7:0]  s2_bc2_alpha_r;
	reg [63:0] s1_next_fp16_r, s2_next_fp16_r;
	wire [3:0]  fmt_bc_eff       = (PIPE_2STAGE >= 2) ? s2_fmt_bc_r       : (PIPE_2STAGE != 0) ? s1_fmt_bc_r       : fmt_bc;
	wire [7:0]  bc2_alpha_eff    = (PIPE_2STAGE >= 2) ? s2_bc2_alpha_r    : (PIPE_2STAGE != 0) ? s1_bc2_alpha_r    : bc2_alpha;
	wire [7:0]  interp_val_a_eff = (PIPE_2STAGE >= 2) ? interp_val_a      : (PIPE_2STAGE != 0) ? s1_interp_val_a_r : interp_val_a;
	wire [7:0]  interp_val_g_eff = (PIPE_2STAGE >= 2) ? interp_val_g      : (PIPE_2STAGE != 0) ? s1_interp_val_g_r : interp_val_g;
	wire [63:0] next_fp16_eff    = (PIPE_2STAGE >= 2) ? s2_next_fp16_r    : (PIPE_2STAGE != 0) ? s1_next_fp16_r    : next_fp16;

	reg [31:0] next_rgba;
	always @(*) begin
		case (fmt_bc_eff)
		4'd1: next_rgba = {bc1_alpha, bc_c_b, bc_c_g, bc_c_r};
		4'd2: next_rgba = {bc2_alpha_eff, bc_c_b, bc_c_g, bc_c_r};
		4'd3: next_rgba = {interp_val_a_eff, bc_c_b, bc_c_g, bc_c_r};
		4'd4: next_rgba = {8'hFF, 8'd0, 8'd0, interp_val_a_eff};
		4'd5: next_rgba = {8'hFF, 8'd0, interp_val_g_eff, interp_val_a_eff};
		4'd6: next_rgba = (ENABLE_BC6H != 0) ? {8'hFF, bc_c_b, bc_c_g, bc_c_r} : 32'd0;
		4'd7: next_rgba = bc7_rgba;
		default: next_rgba = {8'hFF, bc_c_b, bc_c_g, bc_c_r};
		endcase
	end

	always @(posedge clk) begin
		if (in_ready) begin
			s1_fmt_bc_r       <= fmt_bc;
			bc_c_r_r          <= bc_c_r_w;
			bc_c_g_r          <= bc_c_g_w;
			bc_c_b_r          <= bc_c_b_w;
			bc1_alpha_r       <= bc1_alpha_w;
			s1_bc2_alpha_r    <= bc2_alpha;
			s1_interp_val_a_r <= interp_val_a;
			s1_interp_val_g_r <= interp_val_g;
			s1_a0_r           <= a0;
			s1_a1_r           <= a1;
			s1_aidx_r         <= aidx;
			s1_a_gt_r         <= a_gt_bo;
			s1_g0_r           <= g0_bc5;
			s1_g1_r           <= g1_bc5;
			s1_gidx_r         <= gidx_bc5;
			s1_g_gt_r         <= g_gt_bo;
			s1_next_fp16_r    <= next_fp16;
			s2_fmt_bc_r       <= s1_fmt_bc_r;
			s2_bc_c_r_r       <= bc_c_r_r;
			s2_bc_c_g_r       <= bc_c_g_r;
			s2_bc_c_b_r       <= bc_c_b_r;
			s2_bc1_alpha_r    <= bc1_alpha_r;
			s2_bc2_alpha_r    <= s1_bc2_alpha_r;
			s2_next_fp16_r    <= s1_next_fp16_r;
		end
	end

	integer kout;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s1_valid_r      <= 1'b0;
			s2_valid_r      <= 1'b0;
			out_valid_r     <= 1'b0;
			out_valid_rep_r <= 12'd0;
			out_rgba_r      <= 32'd0;
			out_fp16_r      <= 64'd0;
		end else begin
			if (in_ready) begin
				s1_valid_r        <= in_valid;
				s2_valid_r        <= s1_valid_r;
				out_valid_r       <= (PIPE_2STAGE >= 2) ? s2_valid_r : (PIPE_2STAGE != 0) ? s1_valid_r : in_valid;
			end
			for (kout = 0; kout < 12; kout = kout + 1) begin
				if (in_ready_s[kout])
					out_valid_rep_r[kout] <= (PIPE_2STAGE >= 2) ? s2_valid_r : (PIPE_2STAGE != 0) ? s1_valid_r : in_valid;
			end
			for (kout = 0; kout < 4; kout = kout + 1) begin
				if (in_ready_s[kout])
					out_rgba_r[kout*8 +: 8] <= next_rgba[kout*8 +: 8];
			end
			for (kout = 0; kout < 8; kout = kout + 1) begin
				if (in_ready_s[4 + kout])
					out_fp16_r[kout*8 +: 8] <= next_fp16_eff[kout*8 +: 8];
			end
		end
	end

	wire unused_ok = &{1'b0, bc1_cmp_d, a_gt_d, g_gt_d, avg_co_u,
		avg_r_a[0], avg_g_a[0], avg_b_a[0], d3_co_u, interp_unused};

	end else begin : g_no_bc
		assign in_ready  = 1'b1;
		assign out_valid = 1'b0;
		assign out_rgba  = 32'd0;
		assign out_fp16  = 64'd0;
		wire unused_disabled = &{1'b0, clk, rst_n, in_valid, fmt_bc, in_block, sub_texel, out_ready};
	end
	endgenerate

endmodule

`default_nettype wire

