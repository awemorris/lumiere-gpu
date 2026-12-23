/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fmt_srgbenc_core: Stage 4 FPGA UltraScale+ LUT6-optimized XLS RTL.
 * - Replaces one_hot_sel AND-OR trees with clean case statements
 * - Replaces 8-bit am_add(step - 1) with 1-level one-hot mask decode
 * - Moves datapath x register (____state_1) out of reset (fewer control sets)
 * - Clean 256x28 ROM case for LUT6/MUXF7/MUXF8 packing
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_fmt_srgbenc_core (
	input  wire        clk,
	input  wire        rst_n,
	input  wire [31:0] _req,
	input  wire        _req_vld,
	input  wire        _resp_rdy,
	output wire        _req_rdy,
	output wire [7:0]  _resp,
	output wire        _resp_vld
);
	localparam [1:0] S_IDLE = 2'd0, S_RUN = 2'd1, S_OUT = 2'd2;

	function [27:0] srgb_thr28;
		input [7:0] idx;
		begin
			case (idx)
			8'd0: srgb_thr28 = 28'h11f_22b4;
			8'd1: srgb_thr28 = 28'h1ee_b40e;
			8'd2: srgb_thr28 = 28'h246_eb61;
			8'd3: srgb_thr28 = 28'h28b_3e5e;
			8'd4: srgb_thr28 = 28'h2b3_070b;
			8'd5: srgb_thr28 = 28'h2da_cfb8;
			8'd6: srgb_thr28 = 28'h301_4c33;
			8'd7: srgb_thr28 = 28'h315_3089;
			8'd8: srgb_thr28 = 28'h329_14df;
			8'd9: srgb_thr28 = 28'h33c_f936;
			8'd10: srgb_thr28 = 28'h350_f2d1;
			8'd11: srgb_thr28 = 28'h365_fb9b;
			8'd12: srgb_thr28 = 28'h37c_3403;
			8'd13: srgb_thr28 = 28'h389_d060;
			8'd14: srgb_thr28 = 28'h396_2333;
			8'd15: srgb_thr28 = 28'h3a3_14bd;
			8'd16: srgb_thr28 = 28'h3b0_a731;
			8'd17: srgb_thr28 = 28'h3be_dcb7;
			8'd18: srgb_thr28 = 28'h3cd_b76d;
			8'd19: srgb_thr28 = 28'h3dd_3967;
			8'd20: srgb_thr28 = 28'h3ed_64af;
			8'd21: srgb_thr28 = 28'h3fe_3b46;
			8'd22: srgb_thr28 = 28'h407_df91;
			8'd23: srgb_thr28 = 28'h410_f91b;
			8'd24: srgb_thr28 = 28'h41a_6b32;
			8'd25: srgb_thr28 = 28'h424_36c8;
			8'd26: srgb_thr28 = 28'h42e_5cc7;
			8'd27: srgb_thr28 = 28'h438_de1a;
			8'd28: srgb_thr28 = 28'h443_bba4;
			8'd29: srgb_thr28 = 28'h44e_f648;
			8'd30: srgb_thr28 = 28'h45a_8ee4;
			8'd31: srgb_thr28 = 28'h466_8654;
			8'd32: srgb_thr28 = 28'h472_dd71;
			8'd33: srgb_thr28 = 28'h47f_950f;
			8'd34: srgb_thr28 = 28'h486_5702;
			8'd35: srgb_thr28 = 28'h48d_148f;
			8'd36: srgb_thr28 = 28'h494_0396;
			8'd37: srgb_thr28 = 28'h49b_247c;
			8'd38: srgb_thr28 = 28'h4a2_77a6;
			8'd39: srgb_thr28 = 28'h4a9_fd78;
			8'd40: srgb_thr28 = 28'h4b1_b653;
			8'd41: srgb_thr28 = 28'h4b9_a298;
			8'd42: srgb_thr28 = 28'h4c1_c2a9;
			8'd43: srgb_thr28 = 28'h4ca_16e3;
			8'd44: srgb_thr28 = 28'h4d2_9fa4;
			8'd45: srgb_thr28 = 28'h4db_5d4b;
			8'd46: srgb_thr28 = 28'h4e4_5032;
			8'd47: srgb_thr28 = 28'h4ed_78b5;
			8'd48: srgb_thr28 = 28'h4f6_d72e;
			8'd49: srgb_thr28 = 28'h500_35fc;
			8'd50: srgb_thr28 = 28'h505_1bb4;
			8'd51: srgb_thr28 = 28'h50a_1cec;
			8'd52: srgb_thr28 = 28'h50f_39d0;
			8'd53: srgb_thr28 = 28'h514_728a;
			8'd54: srgb_thr28 = 28'h519_c745;
			8'd55: srgb_thr28 = 28'h51f_382c;
			8'd56: srgb_thr28 = 28'h524_c567;
			8'd57: srgb_thr28 = 28'h52a_6f22;
			8'd58: srgb_thr28 = 28'h530_3584;
			8'd59: srgb_thr28 = 28'h536_18b7;
			8'd60: srgb_thr28 = 28'h53c_18e4;
			8'd61: srgb_thr28 = 28'h542_3632;
			8'd62: srgb_thr28 = 28'h548_70ca;
			8'd63: srgb_thr28 = 28'h54e_c8d2;
			8'd64: srgb_thr28 = 28'h555_3e73;
			8'd65: srgb_thr28 = 28'h55b_d1d3;
			8'd66: srgb_thr28 = 28'h562_8318;
			8'd67: srgb_thr28 = 28'h569_526a;
			8'd68: srgb_thr28 = 28'h570_3fee;
			8'd69: srgb_thr28 = 28'h577_4bca;
			8'd70: srgb_thr28 = 28'h57e_7624;
			8'd71: srgb_thr28 = 28'h582_df90;
			8'd72: srgb_thr28 = 28'h586_9372;
			8'd73: srgb_thr28 = 28'h58a_56cb;
			8'd74: srgb_thr28 = 28'h58e_29ab;
			8'd75: srgb_thr28 = 28'h592_0c27;
			8'd76: srgb_thr28 = 28'h595_fe4f;
			8'd77: srgb_thr28 = 28'h59a_0035;
			8'd78: srgb_thr28 = 28'h59e_11ec;
			8'd79: srgb_thr28 = 28'h5a2_3384;
			8'd80: srgb_thr28 = 28'h5a6_6510;
			8'd81: srgb_thr28 = 28'h5aa_a6a0;
			8'd82: srgb_thr28 = 28'h5ae_f847;
			8'd83: srgb_thr28 = 28'h5b3_5a15;
			8'd84: srgb_thr28 = 28'h5b7_cc1b;
			8'd85: srgb_thr28 = 28'h5bc_4e6b;
			8'd86: srgb_thr28 = 28'h5c0_e114;
			8'd87: srgb_thr28 = 28'h5c5_8429;
			8'd88: srgb_thr28 = 28'h5ca_37b9;
			8'd89: srgb_thr28 = 28'h5ce_fbd6;
			8'd90: srgb_thr28 = 28'h5d3_d08f;
			8'd91: srgb_thr28 = 28'h5d8_b5f5;
			8'd92: srgb_thr28 = 28'h5dd_ac19;
			8'd93: srgb_thr28 = 28'h5e2_b30a;
			8'd94: srgb_thr28 = 28'h5e7_cad9;
			8'd95: srgb_thr28 = 28'h5ec_f395;
			8'd96: srgb_thr28 = 28'h5f2_2d50;
			8'd97: srgb_thr28 = 28'h5f7_7817;
			8'd98: srgb_thr28 = 28'h5fc_d3fc;
			8'd99: srgb_thr28 = 28'h601_2087;
			8'd100: srgb_thr28 = 28'h603_dfae;
			8'd101: srgb_thr28 = 28'h606_a77b;
			8'd102: srgb_thr28 = 28'h609_77f6;
			8'd103: srgb_thr28 = 28'h60c_5126;
			8'd104: srgb_thr28 = 28'h60f_3314;
			8'd105: srgb_thr28 = 28'h612_1dc5;
			8'd106: srgb_thr28 = 28'h615_1143;
			8'd107: srgb_thr28 = 28'h618_0d95;
			8'd108: srgb_thr28 = 28'h61b_12c2;
			8'd109: srgb_thr28 = 28'h61e_20d1;
			8'd110: srgb_thr28 = 28'h621_37cb;
			8'd111: srgb_thr28 = 28'h624_57b6;
			8'd112: srgb_thr28 = 28'h627_8099;
			8'd113: srgb_thr28 = 28'h62a_b27d;
			8'd114: srgb_thr28 = 28'h62d_ed68;
			8'd115: srgb_thr28 = 28'h631_3161;
			8'd116: srgb_thr28 = 28'h634_7e70;
			8'd117: srgb_thr28 = 28'h637_d49c;
			8'd118: srgb_thr28 = 28'h63b_33ec;
			8'd119: srgb_thr28 = 28'h63e_9c67;
			8'd120: srgb_thr28 = 28'h642_0e15;
			8'd121: srgb_thr28 = 28'h645_88fb;
			8'd122: srgb_thr28 = 28'h649_0d22;
			8'd123: srgb_thr28 = 28'h64c_9a90;
			8'd124: srgb_thr28 = 28'h650_314c;
			8'd125: srgb_thr28 = 28'h653_d15d;
			8'd126: srgb_thr28 = 28'h657_7aca;
			8'd127: srgb_thr28 = 28'h65b_2d9a;
			8'd128: srgb_thr28 = 28'h65e_e9d4;
			8'd129: srgb_thr28 = 28'h662_af7e;
			8'd130: srgb_thr28 = 28'h666_7e9f;
			8'd131: srgb_thr28 = 28'h66a_573e;
			8'd132: srgb_thr28 = 28'h66e_3962;
			8'd133: srgb_thr28 = 28'h672_2511;
			8'd134: srgb_thr28 = 28'h676_1a52;
			8'd135: srgb_thr28 = 28'h67a_192c;
			8'd136: srgb_thr28 = 28'h67e_21a5;
			8'd137: srgb_thr28 = 28'h681_19e2;
			8'd138: srgb_thr28 = 28'h683_27c7;
			8'd139: srgb_thr28 = 28'h685_3a86;
			8'd140: srgb_thr28 = 28'h687_5222;
			8'd141: srgb_thr28 = 28'h689_6e9d;
			8'd142: srgb_thr28 = 28'h68b_8ffc;
			8'd143: srgb_thr28 = 28'h68d_b641;
			8'd144: srgb_thr28 = 28'h68f_e170;
			8'd145: srgb_thr28 = 28'h692_118b;
			8'd146: srgb_thr28 = 28'h694_4696;
			8'd147: srgb_thr28 = 28'h696_8095;
			8'd148: srgb_thr28 = 28'h698_bf89;
			8'd149: srgb_thr28 = 28'h69b_0377;
			8'd150: srgb_thr28 = 28'h69d_4c62;
			8'd151: srgb_thr28 = 28'h69f_9a4c;
			8'd152: srgb_thr28 = 28'h6a1_ed38;
			8'd153: srgb_thr28 = 28'h6a4_452b;
			8'd154: srgb_thr28 = 28'h6a6_a226;
			8'd155: srgb_thr28 = 28'h6a9_042e;
			8'd156: srgb_thr28 = 28'h6ab_6b44;
			8'd157: srgb_thr28 = 28'h6ad_d76d;
			8'd158: srgb_thr28 = 28'h6b0_48aa;
			8'd159: srgb_thr28 = 28'h6b2_bf00;
			8'd160: srgb_thr28 = 28'h6b5_3a71;
			8'd161: srgb_thr28 = 28'h6b7_bb00;
			8'd162: srgb_thr28 = 28'h6ba_40b1;
			8'd163: srgb_thr28 = 28'h6bc_cb85;
			8'd164: srgb_thr28 = 28'h6bf_5b81;
			8'd165: srgb_thr28 = 28'h6c1_f0a7;
			8'd166: srgb_thr28 = 28'h6c4_8af9;
			8'd167: srgb_thr28 = 28'h6c7_2a7c;
			8'd168: srgb_thr28 = 28'h6c9_cf32;
			8'd169: srgb_thr28 = 28'h6cc_791e;
			8'd170: srgb_thr28 = 28'h6cf_2842;
			8'd171: srgb_thr28 = 28'h6d1_dca2;
			8'd172: srgb_thr28 = 28'h6d4_9641;
			8'd173: srgb_thr28 = 28'h6d7_5521;
			8'd174: srgb_thr28 = 28'h6da_1946;
			8'd175: srgb_thr28 = 28'h6dc_e2b2;
			8'd176: srgb_thr28 = 28'h6df_b168;
			8'd177: srgb_thr28 = 28'h6e2_856a;
			8'd178: srgb_thr28 = 28'h6e5_5ebd;
			8'd179: srgb_thr28 = 28'h6e8_3d63;
			8'd180: srgb_thr28 = 28'h6eb_215d;
			8'd181: srgb_thr28 = 28'h6ee_0ab1;
			8'd182: srgb_thr28 = 28'h6f0_f95f;
			8'd183: srgb_thr28 = 28'h6f3_ed6b;
			8'd184: srgb_thr28 = 28'h6f6_e6d8;
			8'd185: srgb_thr28 = 28'h6f9_e5a8;
			8'd186: srgb_thr28 = 28'h6fc_e9de;
			8'd187: srgb_thr28 = 28'h6ff_f37e;
			8'd188: srgb_thr28 = 28'h701_8145;
			8'd189: srgb_thr28 = 28'h703_0b82;
			8'd190: srgb_thr28 = 28'h704_9877;
			8'd191: srgb_thr28 = 28'h706_2827;
			8'd192: srgb_thr28 = 28'h707_ba92;
			8'd193: srgb_thr28 = 28'h709_4fb9;
			8'd194: srgb_thr28 = 28'h70a_e79f;
			8'd195: srgb_thr28 = 28'h70c_8244;
			8'd196: srgb_thr28 = 28'h70e_1faa;
			8'd197: srgb_thr28 = 28'h70f_bfd2;
			8'd198: srgb_thr28 = 28'h711_62be;
			8'd199: srgb_thr28 = 28'h713_086e;
			8'd200: srgb_thr28 = 28'h714_b0e4;
			8'd201: srgb_thr28 = 28'h716_5c22;
			8'd202: srgb_thr28 = 28'h718_0a29;
			8'd203: srgb_thr28 = 28'h719_bafa;
			8'd204: srgb_thr28 = 28'h71b_6e96;
			8'd205: srgb_thr28 = 28'h71d_24ff;
			8'd206: srgb_thr28 = 28'h71e_de36;
			8'd207: srgb_thr28 = 28'h720_9a3c;
			8'd208: srgb_thr28 = 28'h722_5913;
			8'd209: srgb_thr28 = 28'h724_1abc;
			8'd210: srgb_thr28 = 28'h725_df38;
			8'd211: srgb_thr28 = 28'h727_a689;
			8'd212: srgb_thr28 = 28'h729_70af;
			8'd213: srgb_thr28 = 28'h72b_3dad;
			8'd214: srgb_thr28 = 28'h72d_0d83;
			8'd215: srgb_thr28 = 28'h72e_e032;
			8'd216: srgb_thr28 = 28'h730_b5bd;
			8'd217: srgb_thr28 = 28'h732_8e24;
			8'd218: srgb_thr28 = 28'h734_6968;
			8'd219: srgb_thr28 = 28'h736_478b;
			8'd220: srgb_thr28 = 28'h738_288f;
			8'd221: srgb_thr28 = 28'h73a_0c73;
			8'd222: srgb_thr28 = 28'h73b_f33a;
			8'd223: srgb_thr28 = 28'h73d_dce5;
			8'd224: srgb_thr28 = 28'h73f_c975;
			8'd225: srgb_thr28 = 28'h741_b8eb;
			8'd226: srgb_thr28 = 28'h743_ab48;
			8'd227: srgb_thr28 = 28'h745_a08f;
			8'd228: srgb_thr28 = 28'h747_98bf;
			8'd229: srgb_thr28 = 28'h749_93db;
			8'd230: srgb_thr28 = 28'h74b_91e3;
			8'd231: srgb_thr28 = 28'h74d_92d8;
			8'd232: srgb_thr28 = 28'h74f_96bd;
			8'd233: srgb_thr28 = 28'h751_9d92;
			8'd234: srgb_thr28 = 28'h753_a758;
			8'd235: srgb_thr28 = 28'h755_b411;
			8'd236: srgb_thr28 = 28'h757_c3be;
			8'd237: srgb_thr28 = 28'h759_d65f;
			8'd238: srgb_thr28 = 28'h75b_ebf7;
			8'd239: srgb_thr28 = 28'h75e_0486;
			8'd240: srgb_thr28 = 28'h760_200e;
			8'd241: srgb_thr28 = 28'h762_3e90;
			8'd242: srgb_thr28 = 28'h764_600c;
			8'd243: srgb_thr28 = 28'h766_8485;
			8'd244: srgb_thr28 = 28'h768_abfb;
			8'd245: srgb_thr28 = 28'h76a_d670;
			8'd246: srgb_thr28 = 28'h76d_03e5;
			8'd247: srgb_thr28 = 28'h76f_345a;
			8'd248: srgb_thr28 = 28'h771_67d2;
			8'd249: srgb_thr28 = 28'h773_9e4d;
			8'd250: srgb_thr28 = 28'h775_d7cc;
			8'd251: srgb_thr28 = 28'h778_1451;
			8'd252: srgb_thr28 = 28'h77a_53dd;
			8'd253: srgb_thr28 = 28'h77c_9671;
			8'd254: srgb_thr28 = 28'h77e_dc0e;
			8'd255: srgb_thr28 = 28'hf80_0000;
			default: srgb_thr28 = 28'h0;
			endcase
		end
	endfunction

	/* Skid-buffered input/output registers */
	reg [31:0] ___req_reg, ___req_skid_reg;
	reg        ___req_valid_reg, ___req_valid_skid_reg;
	reg [7:0]  ___resp_reg, ___resp_skid_reg;
	reg        ___resp_valid_reg, ___resp_valid_skid_reg;

	/* FSM & state registers (____state_1 is datapath: no reset) */
	reg [1:0]  ____state_0;
	reg [31:0] ____state_1;
	reg [7:0]  ____state_2;
	reg [7:0]  ____state_3;

	wire [31:0] x = ___req_valid_skid_reg ? ___req_skid_reg : ___req_reg;
	wire req_vld_int  = ___req_valid_reg | ___req_valid_skid_reg;
	wire resp_vld_int = ___resp_valid_reg | ___resp_valid_skid_reg;

	wire is_idle = (____state_0 == S_IDLE);
	wire is_run  = (____state_0 == S_RUN);
	wire is_out  = (____state_0 == S_OUT);

	wire _resp_from_skid_rdy = ~___resp_valid_skid_reg;
	wire _resp_flop_rdy = _resp_from_skid_rdy | ~___resp_valid_reg;

	wire active_inputs_valid_0  = req_vld_int | ~is_idle;
	wire active_outputs_ready_0 = _resp_flop_rdy | ~is_out;
	wire p0_stage_done = active_inputs_valid_0 & active_outputs_ready_0;

	wire _req_from_skid_rdy = ~___req_valid_skid_reg;
	wire _req_flop_rdy = _req_from_skid_rdy | ~___req_valid_reg;
	wire req_take = p0_stage_done & is_idle;

	wire _req_skid_data_load_en  = ___req_valid_reg & _req_from_skid_rdy & ~req_take;
	wire _req_skid_valid_set_zero = ___req_valid_skid_reg & req_take;
	wire _req_skid_valid_load_en  = _req_skid_data_load_en | _req_skid_valid_set_zero;
	wire _req_load_en = _req_vld & _req_flop_rdy;

	wire ___resp_vld_buf = active_inputs_valid_0 & is_out;
	wire _resp_skid_data_load_en  = ___resp_valid_reg & _resp_from_skid_rdy & ~_resp_rdy;
	wire _resp_skid_valid_set_zero = ___resp_valid_skid_reg & _resp_rdy;
	wire _resp_skid_valid_load_en  = _resp_skid_data_load_en | _resp_skid_valid_set_zero;
	wire _resp_load_en = ___resp_vld_buf & _resp_flop_rdy;

	/* IDLE combinational decode */
	wire is_nan = (x[30:23] == 8'hFF) & (x[22:0] != 23'd0);
	wire neg_or_nan = x[31] | is_nan;
	wire ge_one = (x > 32'h3F7F_FFFF);

	/* One-hot step - 1 (0 CARRY8s, 1-level LUT) */
	reg [7:0] step_m1;
	always @(*) begin
		case (____state_3)
			8'h80:   step_m1 = 8'h7F;
			8'h40:   step_m1 = 8'h3F;
			8'h20:   step_m1 = 8'h1F;
			8'h10:   step_m1 = 8'h0F;
			8'h08:   step_m1 = 8'h07;
			8'h04:   step_m1 = 8'h03;
			8'h02:   step_m1 = 8'h01;
			default: step_m1 = 8'h00;
		endcase
	end

	wire [7:0]  idx = ____state_2 | step_m1;
	wire [27:0] thr28 = srgb_thr28(idx);
	wire [31:0] thr32 = {1'b0, thr28[27], 3'b111, thr28[26:0]};
	wire cmp_ge = (____state_1 >= thr32);

	/* Next-state combinational logic via clean case */
	reg [1:0] next_state_0;
	reg [7:0] next_state_2;
	reg [7:0] next_state_3;
	always @(*) begin
		next_state_0 = ____state_0;
		next_state_2 = ____state_2;
		next_state_3 = ____state_3;
		case (____state_0)
			S_IDLE: begin
				if (neg_or_nan) begin
					next_state_0 = S_OUT;
					next_state_2 = 8'h00;
					next_state_3 = 8'h00;
				end else if (ge_one) begin
					next_state_0 = S_OUT;
					next_state_2 = 8'hFF;
					next_state_3 = 8'h00;
				end else begin
					next_state_0 = S_RUN;
					next_state_2 = 8'h00;
					next_state_3 = 8'h80;
				end
			end
			S_RUN: begin
				if (cmp_ge)
					next_state_2 = ____state_2 | ____state_3;
				if (____state_3 == 8'h01) begin
					next_state_0 = S_OUT;
					next_state_3 = 8'h00;
				end else begin
					next_state_3 = {1'b0, ____state_3[7:1]};
				end
			end
			S_OUT: begin
				next_state_0 = S_IDLE;
				next_state_2 = 8'h00;
				next_state_3 = 8'h80;
			end
			default: begin
				next_state_0 = 2'd3;
			end
		endcase
	end

	/* Datapath registers (no reset -> fewer control sets) */
	always @(posedge clk) begin
		if (_req_skid_data_load_en)
			___req_skid_reg <= ___req_reg;
		if (_req_load_en)
			___req_reg <= _req;
		if (_resp_skid_data_load_en)
			___resp_skid_reg <= ___resp_reg;
		if (_resp_load_en)
			___resp_reg <= ____state_2;
		if (p0_stage_done & is_idle)
			____state_1 <= x;
	end

	/* Control registers (synchronous reset) */
	always @(posedge clk) begin
		if (!rst_n) begin
			____state_0 <= S_IDLE;
			____state_2 <= 8'h00;
			____state_3 <= 8'h80;
			___req_valid_skid_reg  <= 1'b0;
			___req_valid_reg       <= 1'b0;
			___resp_valid_skid_reg <= 1'b0;
			___resp_valid_reg      <= 1'b0;
		end else begin
			if (p0_stage_done) begin
				____state_0 <= next_state_0;
				____state_2 <= next_state_2;
				____state_3 <= next_state_3;
			end
			if (_req_skid_valid_load_en)
				___req_valid_skid_reg <= _req_from_skid_rdy;
			if (_req_flop_rdy)
				___req_valid_reg <= _req_vld;
			if (_resp_skid_valid_load_en)
				___resp_valid_skid_reg <= _resp_from_skid_rdy;
			if (_resp_flop_rdy)
				___resp_valid_reg <= ___resp_vld_buf;
		end
	end

	assign _req_rdy  = _req_flop_rdy;
	assign _resp     = ___resp_valid_skid_reg ? ___resp_skid_reg : ___resp_reg;
	assign _resp_vld = resp_vld_int;
endmodule

`default_nettype wire
