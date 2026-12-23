/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fmt_srgbenc_core: Linear IEEE-754 FP32 to 8-bit sRGB encoder.
 *
 * Performs an 8-step binary search over 256 compressed FP32 threshold
 * midpoints (srgb_thr_rom). Negative, -0.0, and NaN inputs clamp to 0;
 * inputs >= 1.0 (0x3F80_0000) clamp to 255.
 *
 * Interface contract:
 *   - Class E (elastic valid/ready on both _req and _resp channels).
 *   - 2-entry skid buffers on _req and _resp preserve zero-bubble throughput
 *     and combinational ready decoupling.
 *   - Synchronous active-low reset (rst_n) on control/FSM FFs; datapath
 *     skid payload FFs are reset-free.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_fmt_srgbenc_core (
	input wire        clk,
	input wire        rst_n,
	input wire [31:0] _req,
	input wire        _req_vld,
	input wire        _resp_rdy,
	output wire       _req_rdy,
	output wire [7:0] _resp,
	output wire       _resp_vld
);
	localparam [1:0]
		ST_IDLE   = 2'd0,
		ST_SEARCH = 2'd1,
		ST_DONE   = 2'd2;

	/* ------------------------------------------------------------------
	 * Channel Skid Buffers (_req input, _resp output)
	 * ------------------------------------------------------------------ */
	reg [31:0] req_buf_q;
	reg        req_buf_vld_q;
	reg [31:0] req_skid_q;
	reg        req_skid_vld_q;

	reg [7:0]  resp_buf_q;
	reg        resp_buf_vld_q;
	reg [7:0]  resp_skid_q;
	reg        resp_skid_vld_q;

	wire        req_core_vld  = req_buf_vld_q | req_skid_vld_q;
	wire [31:0] req_core_data = req_skid_vld_q ? req_skid_q : req_buf_q;
	wire        req_skid_free = ~req_skid_vld_q;
	wire        req_flop_rdy  = req_skid_free | ~req_buf_vld_q;

	wire        resp_skid_free = ~resp_skid_vld_q;
	wire        resp_flop_rdy  = resp_skid_free | ~resp_buf_vld_q;

	/* ------------------------------------------------------------------
	 * Binary-Search FSM State & Datapath Registers
	 * ------------------------------------------------------------------ */
	reg [1:0]  state_q;
	reg [31:0] fp32_in_q;
	reg [7:0]  bs_lo_q;
	reg [7:0]  bs_step_q;

	/* ------------------------------------------------------------------
	 * Threshold Lookup & FP32 Comparison
	 * ------------------------------------------------------------------ */
	/* Probe index = bs_lo_q | (bs_step_q - 1) */
	wire [7:0] step_minus_one;
	/* verilator lint_off PINCONNECTEMPTY */
	am_add #(.W(8)) u_add_step_m1 (
		.a(bs_step_q),
		.b(8'hff),
		.ci(1'b0),
		.s(step_minus_one),
		.co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	wire [7:0]  probe_idx = bs_lo_q | step_minus_one;
	wire [27:0] thr_comp  = srgb_thr_rom(probe_idx);

	/* All 256 sRGB thresholds lie in [2^-16, 1.0), so exponent bits [30:27]
	 * reconstruct as {thr_comp[27], 3'b111} with sign = 0. */
	wire [31:0] thr_fp32  = {1'b0, thr_comp[27], 3'b111, thr_comp[26:0]};
	wire        ge_thr    = (fp32_in_q >= thr_fp32);

	/* Input classification in ST_IDLE */
	wire [31:0] x_in         = (state_q == ST_IDLE) ? req_core_data : 32'd0;
	wire        x_is_nan     = (x_in[30:23] == 8'hff) && (x_in[22:0] != 23'd0);
	wire        x_neg_or_nan = x_in[31] || x_is_nan;
	wire        x_ge_one     = (x_in > 32'h3f7f_ffff);

	/* ------------------------------------------------------------------
	 * Next-State & Handshake Control
	 * ------------------------------------------------------------------ */
	wire fsm_inputs_vld = (state_q != ST_IDLE) || req_core_vld;
	wire fsm_out_rdy    = (state_q != ST_DONE) || resp_flop_rdy;
	wire fsm_step       = fsm_inputs_vld && fsm_out_rdy;

	wire req_core_rdy   = fsm_step && (state_q == ST_IDLE);
	wire resp_core_vld  = fsm_inputs_vld && (state_q == ST_DONE);

	reg [1:0]  state_d;
	reg        fp32_in_en;
	reg [31:0] fp32_in_d;
	reg        bs_lo_en;
	reg [7:0]  bs_lo_d;
	reg        bs_step_en;
	reg [7:0]  bs_step_d;

	always @(*) begin
		state_d    = state_q;
		fp32_in_en = 1'b0;
		fp32_in_d  = fp32_in_q;
		bs_lo_en   = 1'b0;
		bs_lo_d    = bs_lo_q;
		bs_step_en = 1'b0;
		bs_step_d  = bs_step_q;

		case (state_q)
			ST_IDLE: begin
				if (fsm_step) begin
					fp32_in_en = 1'b1;
					fp32_in_d  = x_in;
					bs_lo_en   = 1'b1;
					bs_step_en = 1'b1;
					if (x_neg_or_nan) begin
						state_d   = ST_DONE;
						bs_lo_d   = 8'd0;
						bs_step_d = 8'd0;
					end else if (x_ge_one) begin
						state_d   = ST_DONE;
						bs_lo_d   = 8'hff;
						bs_step_d = 8'd0;
					end else begin
						state_d   = ST_SEARCH;
						bs_lo_d   = 8'd0;
						bs_step_d = 8'h80;
					end
				end
			end

			ST_SEARCH: begin
				if (fsm_step) begin
					bs_step_en = 1'b1;
					bs_step_d  = {1'b0, bs_step_q[7:1]};
					if (ge_thr) begin
						bs_lo_en = 1'b1;
						bs_lo_d  = bs_lo_q | bs_step_q;
					end
					if (bs_step_q == 8'h01)
						state_d = ST_DONE;
				end
			end

			ST_DONE: begin
				if (fsm_step) begin
					state_d    = ST_IDLE;
					fp32_in_en = 1'b1;
					fp32_in_d  = 32'd0;
					bs_lo_en   = 1'b1;
					bs_lo_d    = bs_lo_q | bs_step_q;
					bs_step_en = 1'b1;
					bs_step_d  = 8'h80;
				end
			end

			default: begin
				state_d = ST_IDLE;
			end
		endcase
	end

	/* Skid buffer load/clear strobes */
	wire req_load_en        = _req_vld && req_flop_rdy;
	wire req_skid_load_en   = req_buf_vld_q && req_skid_free && ~req_core_rdy;
	wire req_skid_clear_en  = req_skid_vld_q && req_core_rdy;
	wire req_skid_vld_en    = req_skid_load_en || req_skid_clear_en;

	wire resp_load_en       = resp_core_vld && resp_flop_rdy;
	wire resp_skid_load_en  = resp_buf_vld_q && resp_skid_free && ~_resp_rdy;
	wire resp_skid_clear_en = resp_skid_vld_q && _resp_rdy;
	wire resp_skid_vld_en   = resp_skid_load_en || resp_skid_clear_en;

	/* Datapath registers (reset-free) */
	always @(posedge clk) begin
		if (req_skid_load_en)
			req_skid_q <= req_buf_q;
		if (req_load_en)
			req_buf_q <= _req;
		if (resp_skid_load_en)
			resp_skid_q <= resp_buf_q;
		if (resp_load_en)
			resp_buf_q <= bs_lo_q;
	end

	/* Control & FSM registers (synchronous active-low reset) */
	always @(posedge clk) begin
		if (!rst_n) begin
			state_q         <= ST_IDLE;
			fp32_in_q       <= 32'd0;
			bs_lo_q         <= 8'd0;
			bs_step_q       <= 8'h80;
			req_buf_vld_q   <= 1'b0;
			req_skid_vld_q  <= 1'b0;
			resp_buf_vld_q  <= 1'b0;
			resp_skid_vld_q <= 1'b0;
		end else begin
			state_q <= state_d;
			if (fp32_in_en)
				fp32_in_q <= fp32_in_d;
			if (bs_lo_en)
				bs_lo_q <= bs_lo_d;
			if (bs_step_en)
				bs_step_q <= bs_step_d;
			if (req_skid_vld_en)
				req_skid_vld_q <= req_skid_free;
			if (req_flop_rdy)
				req_buf_vld_q <= _req_vld;
			if (resp_skid_vld_en)
				resp_skid_vld_q <= resp_skid_free;
			if (resp_flop_rdy)
				resp_buf_vld_q <= resp_core_vld;
		end
	end

	assign _req_rdy  = req_flop_rdy;
	assign _resp     = resp_skid_vld_q ? resp_skid_q : resp_buf_q;
	assign _resp_vld = resp_buf_vld_q | resp_skid_vld_q;

	/* ------------------------------------------------------------------
	 * 256-Entry Compressed FP32 sRGB Threshold ROM
	 * ------------------------------------------------------------------ */
	function [27:0] srgb_thr_rom;
		input [7:0] idx;
		begin
			case (idx)
			8'd  0: srgb_thr_rom = 28'h11f_22b4;
			8'd  1: srgb_thr_rom = 28'h1ee_b40e;
			8'd  2: srgb_thr_rom = 28'h246_eb61;
			8'd  3: srgb_thr_rom = 28'h28b_3e5e;
			8'd  4: srgb_thr_rom = 28'h2b3_070b;
			8'd  5: srgb_thr_rom = 28'h2da_cfb8;
			8'd  6: srgb_thr_rom = 28'h301_4c33;
			8'd  7: srgb_thr_rom = 28'h315_3089;
			8'd  8: srgb_thr_rom = 28'h329_14df;
			8'd  9: srgb_thr_rom = 28'h33c_f936;
			8'd 10: srgb_thr_rom = 28'h350_f2d1;
			8'd 11: srgb_thr_rom = 28'h365_fb9b;
			8'd 12: srgb_thr_rom = 28'h37c_3403;
			8'd 13: srgb_thr_rom = 28'h389_d060;
			8'd 14: srgb_thr_rom = 28'h396_2333;
			8'd 15: srgb_thr_rom = 28'h3a3_14bd;
			8'd 16: srgb_thr_rom = 28'h3b0_a731;
			8'd 17: srgb_thr_rom = 28'h3be_dcb7;
			8'd 18: srgb_thr_rom = 28'h3cd_b76d;
			8'd 19: srgb_thr_rom = 28'h3dd_3967;
			8'd 20: srgb_thr_rom = 28'h3ed_64af;
			8'd 21: srgb_thr_rom = 28'h3fe_3b46;
			8'd 22: srgb_thr_rom = 28'h407_df91;
			8'd 23: srgb_thr_rom = 28'h410_f91b;
			8'd 24: srgb_thr_rom = 28'h41a_6b32;
			8'd 25: srgb_thr_rom = 28'h424_36c8;
			8'd 26: srgb_thr_rom = 28'h42e_5cc7;
			8'd 27: srgb_thr_rom = 28'h438_de1a;
			8'd 28: srgb_thr_rom = 28'h443_bba4;
			8'd 29: srgb_thr_rom = 28'h44e_f648;
			8'd 30: srgb_thr_rom = 28'h45a_8ee4;
			8'd 31: srgb_thr_rom = 28'h466_8654;
			8'd 32: srgb_thr_rom = 28'h472_dd71;
			8'd 33: srgb_thr_rom = 28'h47f_950f;
			8'd 34: srgb_thr_rom = 28'h486_5702;
			8'd 35: srgb_thr_rom = 28'h48d_148f;
			8'd 36: srgb_thr_rom = 28'h494_0396;
			8'd 37: srgb_thr_rom = 28'h49b_247c;
			8'd 38: srgb_thr_rom = 28'h4a2_77a6;
			8'd 39: srgb_thr_rom = 28'h4a9_fd78;
			8'd 40: srgb_thr_rom = 28'h4b1_b653;
			8'd 41: srgb_thr_rom = 28'h4b9_a298;
			8'd 42: srgb_thr_rom = 28'h4c1_c2a9;
			8'd 43: srgb_thr_rom = 28'h4ca_16e3;
			8'd 44: srgb_thr_rom = 28'h4d2_9fa4;
			8'd 45: srgb_thr_rom = 28'h4db_5d4b;
			8'd 46: srgb_thr_rom = 28'h4e4_5032;
			8'd 47: srgb_thr_rom = 28'h4ed_78b5;
			8'd 48: srgb_thr_rom = 28'h4f6_d72e;
			8'd 49: srgb_thr_rom = 28'h500_35fc;
			8'd 50: srgb_thr_rom = 28'h505_1bb4;
			8'd 51: srgb_thr_rom = 28'h50a_1cec;
			8'd 52: srgb_thr_rom = 28'h50f_39d0;
			8'd 53: srgb_thr_rom = 28'h514_728a;
			8'd 54: srgb_thr_rom = 28'h519_c745;
			8'd 55: srgb_thr_rom = 28'h51f_382c;
			8'd 56: srgb_thr_rom = 28'h524_c567;
			8'd 57: srgb_thr_rom = 28'h52a_6f22;
			8'd 58: srgb_thr_rom = 28'h530_3584;
			8'd 59: srgb_thr_rom = 28'h536_18b7;
			8'd 60: srgb_thr_rom = 28'h53c_18e4;
			8'd 61: srgb_thr_rom = 28'h542_3632;
			8'd 62: srgb_thr_rom = 28'h548_70ca;
			8'd 63: srgb_thr_rom = 28'h54e_c8d2;
			8'd 64: srgb_thr_rom = 28'h555_3e73;
			8'd 65: srgb_thr_rom = 28'h55b_d1d3;
			8'd 66: srgb_thr_rom = 28'h562_8318;
			8'd 67: srgb_thr_rom = 28'h569_526a;
			8'd 68: srgb_thr_rom = 28'h570_3fee;
			8'd 69: srgb_thr_rom = 28'h577_4bca;
			8'd 70: srgb_thr_rom = 28'h57e_7624;
			8'd 71: srgb_thr_rom = 28'h582_df90;
			8'd 72: srgb_thr_rom = 28'h586_9372;
			8'd 73: srgb_thr_rom = 28'h58a_56cb;
			8'd 74: srgb_thr_rom = 28'h58e_29ab;
			8'd 75: srgb_thr_rom = 28'h592_0c27;
			8'd 76: srgb_thr_rom = 28'h595_fe4f;
			8'd 77: srgb_thr_rom = 28'h59a_0035;
			8'd 78: srgb_thr_rom = 28'h59e_11ec;
			8'd 79: srgb_thr_rom = 28'h5a2_3384;
			8'd 80: srgb_thr_rom = 28'h5a6_6510;
			8'd 81: srgb_thr_rom = 28'h5aa_a6a0;
			8'd 82: srgb_thr_rom = 28'h5ae_f847;
			8'd 83: srgb_thr_rom = 28'h5b3_5a15;
			8'd 84: srgb_thr_rom = 28'h5b7_cc1b;
			8'd 85: srgb_thr_rom = 28'h5bc_4e6b;
			8'd 86: srgb_thr_rom = 28'h5c0_e114;
			8'd 87: srgb_thr_rom = 28'h5c5_8429;
			8'd 88: srgb_thr_rom = 28'h5ca_37b9;
			8'd 89: srgb_thr_rom = 28'h5ce_fbd6;
			8'd 90: srgb_thr_rom = 28'h5d3_d08f;
			8'd 91: srgb_thr_rom = 28'h5d8_b5f5;
			8'd 92: srgb_thr_rom = 28'h5dd_ac19;
			8'd 93: srgb_thr_rom = 28'h5e2_b30a;
			8'd 94: srgb_thr_rom = 28'h5e7_cad9;
			8'd 95: srgb_thr_rom = 28'h5ec_f395;
			8'd 96: srgb_thr_rom = 28'h5f2_2d50;
			8'd 97: srgb_thr_rom = 28'h5f7_7817;
			8'd 98: srgb_thr_rom = 28'h5fc_d3fc;
			8'd 99: srgb_thr_rom = 28'h601_2087;
			8'd100: srgb_thr_rom = 28'h603_dfae;
			8'd101: srgb_thr_rom = 28'h606_a77b;
			8'd102: srgb_thr_rom = 28'h609_77f6;
			8'd103: srgb_thr_rom = 28'h60c_5126;
			8'd104: srgb_thr_rom = 28'h60f_3314;
			8'd105: srgb_thr_rom = 28'h612_1dc5;
			8'd106: srgb_thr_rom = 28'h615_1143;
			8'd107: srgb_thr_rom = 28'h618_0d95;
			8'd108: srgb_thr_rom = 28'h61b_12c2;
			8'd109: srgb_thr_rom = 28'h61e_20d1;
			8'd110: srgb_thr_rom = 28'h621_37cb;
			8'd111: srgb_thr_rom = 28'h624_57b6;
			8'd112: srgb_thr_rom = 28'h627_8099;
			8'd113: srgb_thr_rom = 28'h62a_b27d;
			8'd114: srgb_thr_rom = 28'h62d_ed68;
			8'd115: srgb_thr_rom = 28'h631_3161;
			8'd116: srgb_thr_rom = 28'h634_7e70;
			8'd117: srgb_thr_rom = 28'h637_d49c;
			8'd118: srgb_thr_rom = 28'h63b_33ec;
			8'd119: srgb_thr_rom = 28'h63e_9c67;
			8'd120: srgb_thr_rom = 28'h642_0e15;
			8'd121: srgb_thr_rom = 28'h645_88fb;
			8'd122: srgb_thr_rom = 28'h649_0d22;
			8'd123: srgb_thr_rom = 28'h64c_9a90;
			8'd124: srgb_thr_rom = 28'h650_314c;
			8'd125: srgb_thr_rom = 28'h653_d15d;
			8'd126: srgb_thr_rom = 28'h657_7aca;
			8'd127: srgb_thr_rom = 28'h65b_2d9a;
			8'd128: srgb_thr_rom = 28'h65e_e9d4;
			8'd129: srgb_thr_rom = 28'h662_af7e;
			8'd130: srgb_thr_rom = 28'h666_7e9f;
			8'd131: srgb_thr_rom = 28'h66a_573e;
			8'd132: srgb_thr_rom = 28'h66e_3962;
			8'd133: srgb_thr_rom = 28'h672_2511;
			8'd134: srgb_thr_rom = 28'h676_1a52;
			8'd135: srgb_thr_rom = 28'h67a_192c;
			8'd136: srgb_thr_rom = 28'h67e_21a5;
			8'd137: srgb_thr_rom = 28'h681_19e2;
			8'd138: srgb_thr_rom = 28'h683_27c7;
			8'd139: srgb_thr_rom = 28'h685_3a86;
			8'd140: srgb_thr_rom = 28'h687_5222;
			8'd141: srgb_thr_rom = 28'h689_6e9d;
			8'd142: srgb_thr_rom = 28'h68b_8ffc;
			8'd143: srgb_thr_rom = 28'h68d_b641;
			8'd144: srgb_thr_rom = 28'h68f_e170;
			8'd145: srgb_thr_rom = 28'h692_118b;
			8'd146: srgb_thr_rom = 28'h694_4696;
			8'd147: srgb_thr_rom = 28'h696_8095;
			8'd148: srgb_thr_rom = 28'h698_bf89;
			8'd149: srgb_thr_rom = 28'h69b_0377;
			8'd150: srgb_thr_rom = 28'h69d_4c62;
			8'd151: srgb_thr_rom = 28'h69f_9a4c;
			8'd152: srgb_thr_rom = 28'h6a1_ed38;
			8'd153: srgb_thr_rom = 28'h6a4_452b;
			8'd154: srgb_thr_rom = 28'h6a6_a226;
			8'd155: srgb_thr_rom = 28'h6a9_042e;
			8'd156: srgb_thr_rom = 28'h6ab_6b44;
			8'd157: srgb_thr_rom = 28'h6ad_d76d;
			8'd158: srgb_thr_rom = 28'h6b0_48aa;
			8'd159: srgb_thr_rom = 28'h6b2_bf00;
			8'd160: srgb_thr_rom = 28'h6b5_3a71;
			8'd161: srgb_thr_rom = 28'h6b7_bb00;
			8'd162: srgb_thr_rom = 28'h6ba_40b1;
			8'd163: srgb_thr_rom = 28'h6bc_cb85;
			8'd164: srgb_thr_rom = 28'h6bf_5b81;
			8'd165: srgb_thr_rom = 28'h6c1_f0a7;
			8'd166: srgb_thr_rom = 28'h6c4_8af9;
			8'd167: srgb_thr_rom = 28'h6c7_2a7c;
			8'd168: srgb_thr_rom = 28'h6c9_cf32;
			8'd169: srgb_thr_rom = 28'h6cc_791e;
			8'd170: srgb_thr_rom = 28'h6cf_2842;
			8'd171: srgb_thr_rom = 28'h6d1_dca2;
			8'd172: srgb_thr_rom = 28'h6d4_9641;
			8'd173: srgb_thr_rom = 28'h6d7_5521;
			8'd174: srgb_thr_rom = 28'h6da_1946;
			8'd175: srgb_thr_rom = 28'h6dc_e2b2;
			8'd176: srgb_thr_rom = 28'h6df_b168;
			8'd177: srgb_thr_rom = 28'h6e2_856a;
			8'd178: srgb_thr_rom = 28'h6e5_5ebd;
			8'd179: srgb_thr_rom = 28'h6e8_3d63;
			8'd180: srgb_thr_rom = 28'h6eb_215d;
			8'd181: srgb_thr_rom = 28'h6ee_0ab1;
			8'd182: srgb_thr_rom = 28'h6f0_f95f;
			8'd183: srgb_thr_rom = 28'h6f3_ed6b;
			8'd184: srgb_thr_rom = 28'h6f6_e6d8;
			8'd185: srgb_thr_rom = 28'h6f9_e5a8;
			8'd186: srgb_thr_rom = 28'h6fc_e9de;
			8'd187: srgb_thr_rom = 28'h6ff_f37e;
			8'd188: srgb_thr_rom = 28'h701_8145;
			8'd189: srgb_thr_rom = 28'h703_0b82;
			8'd190: srgb_thr_rom = 28'h704_9877;
			8'd191: srgb_thr_rom = 28'h706_2827;
			8'd192: srgb_thr_rom = 28'h707_ba92;
			8'd193: srgb_thr_rom = 28'h709_4fb9;
			8'd194: srgb_thr_rom = 28'h70a_e79f;
			8'd195: srgb_thr_rom = 28'h70c_8244;
			8'd196: srgb_thr_rom = 28'h70e_1faa;
			8'd197: srgb_thr_rom = 28'h70f_bfd2;
			8'd198: srgb_thr_rom = 28'h711_62be;
			8'd199: srgb_thr_rom = 28'h713_086e;
			8'd200: srgb_thr_rom = 28'h714_b0e4;
			8'd201: srgb_thr_rom = 28'h716_5c22;
			8'd202: srgb_thr_rom = 28'h718_0a29;
			8'd203: srgb_thr_rom = 28'h719_bafa;
			8'd204: srgb_thr_rom = 28'h71b_6e96;
			8'd205: srgb_thr_rom = 28'h71d_24ff;
			8'd206: srgb_thr_rom = 28'h71e_de36;
			8'd207: srgb_thr_rom = 28'h720_9a3c;
			8'd208: srgb_thr_rom = 28'h722_5913;
			8'd209: srgb_thr_rom = 28'h724_1abc;
			8'd210: srgb_thr_rom = 28'h725_df38;
			8'd211: srgb_thr_rom = 28'h727_a689;
			8'd212: srgb_thr_rom = 28'h729_70af;
			8'd213: srgb_thr_rom = 28'h72b_3dad;
			8'd214: srgb_thr_rom = 28'h72d_0d83;
			8'd215: srgb_thr_rom = 28'h72e_e032;
			8'd216: srgb_thr_rom = 28'h730_b5bd;
			8'd217: srgb_thr_rom = 28'h732_8e24;
			8'd218: srgb_thr_rom = 28'h734_6968;
			8'd219: srgb_thr_rom = 28'h736_478b;
			8'd220: srgb_thr_rom = 28'h738_288f;
			8'd221: srgb_thr_rom = 28'h73a_0c73;
			8'd222: srgb_thr_rom = 28'h73b_f33a;
			8'd223: srgb_thr_rom = 28'h73d_dce5;
			8'd224: srgb_thr_rom = 28'h73f_c975;
			8'd225: srgb_thr_rom = 28'h741_b8eb;
			8'd226: srgb_thr_rom = 28'h743_ab48;
			8'd227: srgb_thr_rom = 28'h745_a08f;
			8'd228: srgb_thr_rom = 28'h747_98bf;
			8'd229: srgb_thr_rom = 28'h749_93db;
			8'd230: srgb_thr_rom = 28'h74b_91e3;
			8'd231: srgb_thr_rom = 28'h74d_92d8;
			8'd232: srgb_thr_rom = 28'h74f_96bd;
			8'd233: srgb_thr_rom = 28'h751_9d92;
			8'd234: srgb_thr_rom = 28'h753_a758;
			8'd235: srgb_thr_rom = 28'h755_b411;
			8'd236: srgb_thr_rom = 28'h757_c3be;
			8'd237: srgb_thr_rom = 28'h759_d65f;
			8'd238: srgb_thr_rom = 28'h75b_ebf7;
			8'd239: srgb_thr_rom = 28'h75e_0486;
			8'd240: srgb_thr_rom = 28'h760_200e;
			8'd241: srgb_thr_rom = 28'h762_3e90;
			8'd242: srgb_thr_rom = 28'h764_600c;
			8'd243: srgb_thr_rom = 28'h766_8485;
			8'd244: srgb_thr_rom = 28'h768_abfb;
			8'd245: srgb_thr_rom = 28'h76a_d670;
			8'd246: srgb_thr_rom = 28'h76d_03e5;
			8'd247: srgb_thr_rom = 28'h76f_345a;
			8'd248: srgb_thr_rom = 28'h771_67d2;
			8'd249: srgb_thr_rom = 28'h773_9e4d;
			8'd250: srgb_thr_rom = 28'h775_d7cc;
			8'd251: srgb_thr_rom = 28'h778_1451;
			8'd252: srgb_thr_rom = 28'h77a_53dd;
			8'd253: srgb_thr_rom = 28'h77c_9671;
			8'd254: srgb_thr_rom = 28'h77e_dc0e;
			8'd255: srgb_thr_rom = 28'hf80_0000;
			default: srgb_thr_rom = 28'd0;
			endcase
		end
	endfunction
endmodule

`default_nettype wire
