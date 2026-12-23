/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fmt_srgbenc_core: Stage 3 ASIC-optimized FP32 -> sRGB8 encoder.
 *   - Class E (valid/ready elastic boundary) via am_skid (Feedthrough = 0)
 *   - 2-stage async-assert / sync-deassert reset tree (core_rst_s0_q -> core_rst_s1_q)
 *   - Reset-free datapath registers (RstInD/EN = 0)
 *   - 2-stage banked 256x28 ROM (4x64 with per-bank idx_b*_q -> 4:1) + 16-bit split comparator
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
	localparam [2:0] ST_IDLE  = 3'd0;
	localparam [2:0] ST_ROM_B = 3'd1;
	localparam [2:0] ST_ROM_M = 3'd2;
	localparam [2:0] ST_CMP   = 3'd3;
	localparam [2:0] ST_UPD   = 3'd4;
	localparam [2:0] ST_OUT   = 3'd5;

	/* 2-stage reset tree (async-assert, sync-deassert) */
	reg core_rst_s0_q;
	reg core_rst_s1_q;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			core_rst_s0_q <= 1'b0;
			core_rst_s1_q <= 1'b0;
		end else begin
			core_rst_s0_q <= 1'b1;
			core_rst_s1_q <= core_rst_s0_q;
		end
	end

	/* Input & Output elastic skid buffers (Feedthrough = 0) */
	wire        in_valid;
	wire        in_ready;
	wire [31:0] in_data;

	am_skid #(.W(32), .RST_DATA(0)) u_in_skid (
		.clk       (clk),
		.rst_n     (core_rst_s1_q),
		.in_valid  (_req_vld),
		.in_ready  (_req_rdy),
		.in_data   (_req),
		.out_valid (in_valid),
		.out_ready (in_ready),
		.out_data  (in_data)
	);

	reg        out_valid_q;
	wire       out_ready;
	reg  [7:0] out_data_q;

	am_skid #(.W(8), .RST_DATA(0)) u_out_skid (
		.clk       (clk),
		.rst_n     (core_rst_s1_q),
		.in_valid  (out_valid_q),
		.in_ready  (out_ready),
		.in_data   (out_data_q),
		.out_valid (_resp_vld),
		.out_ready (_resp_rdy),
		.out_data  (_resp)
	);

	/* 256-entry sRGB threshold ROM split into 4 banks of 64 entries */
	wire [27:0] thr_rom [0:255];
	assign thr_rom[0] = 28'h11f_22b4;
	assign thr_rom[1] = 28'h1ee_b40e;
	assign thr_rom[2] = 28'h246_eb61;
	assign thr_rom[3] = 28'h28b_3e5e;
	assign thr_rom[4] = 28'h2b3_070b;
	assign thr_rom[5] = 28'h2da_cfb8;
	assign thr_rom[6] = 28'h301_4c33;
	assign thr_rom[7] = 28'h315_3089;
	assign thr_rom[8] = 28'h329_14df;
	assign thr_rom[9] = 28'h33c_f936;
	assign thr_rom[10] = 28'h350_f2d1;
	assign thr_rom[11] = 28'h365_fb9b;
	assign thr_rom[12] = 28'h37c_3403;
	assign thr_rom[13] = 28'h389_d060;
	assign thr_rom[14] = 28'h396_2333;
	assign thr_rom[15] = 28'h3a3_14bd;
	assign thr_rom[16] = 28'h3b0_a731;
	assign thr_rom[17] = 28'h3be_dcb7;
	assign thr_rom[18] = 28'h3cd_b76d;
	assign thr_rom[19] = 28'h3dd_3967;
	assign thr_rom[20] = 28'h3ed_64af;
	assign thr_rom[21] = 28'h3fe_3b46;
	assign thr_rom[22] = 28'h407_df91;
	assign thr_rom[23] = 28'h410_f91b;
	assign thr_rom[24] = 28'h41a_6b32;
	assign thr_rom[25] = 28'h424_36c8;
	assign thr_rom[26] = 28'h42e_5cc7;
	assign thr_rom[27] = 28'h438_de1a;
	assign thr_rom[28] = 28'h443_bba4;
	assign thr_rom[29] = 28'h44e_f648;
	assign thr_rom[30] = 28'h45a_8ee4;
	assign thr_rom[31] = 28'h466_8654;
	assign thr_rom[32] = 28'h472_dd71;
	assign thr_rom[33] = 28'h47f_950f;
	assign thr_rom[34] = 28'h486_5702;
	assign thr_rom[35] = 28'h48d_148f;
	assign thr_rom[36] = 28'h494_0396;
	assign thr_rom[37] = 28'h49b_247c;
	assign thr_rom[38] = 28'h4a2_77a6;
	assign thr_rom[39] = 28'h4a9_fd78;
	assign thr_rom[40] = 28'h4b1_b653;
	assign thr_rom[41] = 28'h4b9_a298;
	assign thr_rom[42] = 28'h4c1_c2a9;
	assign thr_rom[43] = 28'h4ca_16e3;
	assign thr_rom[44] = 28'h4d2_9fa4;
	assign thr_rom[45] = 28'h4db_5d4b;
	assign thr_rom[46] = 28'h4e4_5032;
	assign thr_rom[47] = 28'h4ed_78b5;
	assign thr_rom[48] = 28'h4f6_d72e;
	assign thr_rom[49] = 28'h500_35fc;
	assign thr_rom[50] = 28'h505_1bb4;
	assign thr_rom[51] = 28'h50a_1cec;
	assign thr_rom[52] = 28'h50f_39d0;
	assign thr_rom[53] = 28'h514_728a;
	assign thr_rom[54] = 28'h519_c745;
	assign thr_rom[55] = 28'h51f_382c;
	assign thr_rom[56] = 28'h524_c567;
	assign thr_rom[57] = 28'h52a_6f22;
	assign thr_rom[58] = 28'h530_3584;
	assign thr_rom[59] = 28'h536_18b7;
	assign thr_rom[60] = 28'h53c_18e4;
	assign thr_rom[61] = 28'h542_3632;
	assign thr_rom[62] = 28'h548_70ca;
	assign thr_rom[63] = 28'h54e_c8d2;
	assign thr_rom[64] = 28'h555_3e73;
	assign thr_rom[65] = 28'h55b_d1d3;
	assign thr_rom[66] = 28'h562_8318;
	assign thr_rom[67] = 28'h569_526a;
	assign thr_rom[68] = 28'h570_3fee;
	assign thr_rom[69] = 28'h577_4bca;
	assign thr_rom[70] = 28'h57e_7624;
	assign thr_rom[71] = 28'h582_df90;
	assign thr_rom[72] = 28'h586_9372;
	assign thr_rom[73] = 28'h58a_56cb;
	assign thr_rom[74] = 28'h58e_29ab;
	assign thr_rom[75] = 28'h592_0c27;
	assign thr_rom[76] = 28'h595_fe4f;
	assign thr_rom[77] = 28'h59a_0035;
	assign thr_rom[78] = 28'h59e_11ec;
	assign thr_rom[79] = 28'h5a2_3384;
	assign thr_rom[80] = 28'h5a6_6510;
	assign thr_rom[81] = 28'h5aa_a6a0;
	assign thr_rom[82] = 28'h5ae_f847;
	assign thr_rom[83] = 28'h5b3_5a15;
	assign thr_rom[84] = 28'h5b7_cc1b;
	assign thr_rom[85] = 28'h5bc_4e6b;
	assign thr_rom[86] = 28'h5c0_e114;
	assign thr_rom[87] = 28'h5c5_8429;
	assign thr_rom[88] = 28'h5ca_37b9;
	assign thr_rom[89] = 28'h5ce_fbd6;
	assign thr_rom[90] = 28'h5d3_d08f;
	assign thr_rom[91] = 28'h5d8_b5f5;
	assign thr_rom[92] = 28'h5dd_ac19;
	assign thr_rom[93] = 28'h5e2_b30a;
	assign thr_rom[94] = 28'h5e7_cad9;
	assign thr_rom[95] = 28'h5ec_f395;
	assign thr_rom[96] = 28'h5f2_2d50;
	assign thr_rom[97] = 28'h5f7_7817;
	assign thr_rom[98] = 28'h5fc_d3fc;
	assign thr_rom[99] = 28'h601_2087;
	assign thr_rom[100] = 28'h603_dfae;
	assign thr_rom[101] = 28'h606_a77b;
	assign thr_rom[102] = 28'h609_77f6;
	assign thr_rom[103] = 28'h60c_5126;
	assign thr_rom[104] = 28'h60f_3314;
	assign thr_rom[105] = 28'h612_1dc5;
	assign thr_rom[106] = 28'h615_1143;
	assign thr_rom[107] = 28'h618_0d95;
	assign thr_rom[108] = 28'h61b_12c2;
	assign thr_rom[109] = 28'h61e_20d1;
	assign thr_rom[110] = 28'h621_37cb;
	assign thr_rom[111] = 28'h624_57b6;
	assign thr_rom[112] = 28'h627_8099;
	assign thr_rom[113] = 28'h62a_b27d;
	assign thr_rom[114] = 28'h62d_ed68;
	assign thr_rom[115] = 28'h631_3161;
	assign thr_rom[116] = 28'h634_7e70;
	assign thr_rom[117] = 28'h637_d49c;
	assign thr_rom[118] = 28'h63b_33ec;
	assign thr_rom[119] = 28'h63e_9c67;
	assign thr_rom[120] = 28'h642_0e15;
	assign thr_rom[121] = 28'h645_88fb;
	assign thr_rom[122] = 28'h649_0d22;
	assign thr_rom[123] = 28'h64c_9a90;
	assign thr_rom[124] = 28'h650_314c;
	assign thr_rom[125] = 28'h653_d15d;
	assign thr_rom[126] = 28'h657_7aca;
	assign thr_rom[127] = 28'h65b_2d9a;
	assign thr_rom[128] = 28'h65e_e9d4;
	assign thr_rom[129] = 28'h662_af7e;
	assign thr_rom[130] = 28'h666_7e9f;
	assign thr_rom[131] = 28'h66a_573e;
	assign thr_rom[132] = 28'h66e_3962;
	assign thr_rom[133] = 28'h672_2511;
	assign thr_rom[134] = 28'h676_1a52;
	assign thr_rom[135] = 28'h67a_192c;
	assign thr_rom[136] = 28'h67e_21a5;
	assign thr_rom[137] = 28'h681_19e2;
	assign thr_rom[138] = 28'h683_27c7;
	assign thr_rom[139] = 28'h685_3a86;
	assign thr_rom[140] = 28'h687_5222;
	assign thr_rom[141] = 28'h689_6e9d;
	assign thr_rom[142] = 28'h68b_8ffc;
	assign thr_rom[143] = 28'h68d_b641;
	assign thr_rom[144] = 28'h68f_e170;
	assign thr_rom[145] = 28'h692_118b;
	assign thr_rom[146] = 28'h694_4696;
	assign thr_rom[147] = 28'h696_8095;
	assign thr_rom[148] = 28'h698_bf89;
	assign thr_rom[149] = 28'h69b_0377;
	assign thr_rom[150] = 28'h69d_4c62;
	assign thr_rom[151] = 28'h69f_9a4c;
	assign thr_rom[152] = 28'h6a1_ed38;
	assign thr_rom[153] = 28'h6a4_452b;
	assign thr_rom[154] = 28'h6a6_a226;
	assign thr_rom[155] = 28'h6a9_042e;
	assign thr_rom[156] = 28'h6ab_6b44;
	assign thr_rom[157] = 28'h6ad_d76d;
	assign thr_rom[158] = 28'h6b0_48aa;
	assign thr_rom[159] = 28'h6b2_bf00;
	assign thr_rom[160] = 28'h6b5_3a71;
	assign thr_rom[161] = 28'h6b7_bb00;
	assign thr_rom[162] = 28'h6ba_40b1;
	assign thr_rom[163] = 28'h6bc_cb85;
	assign thr_rom[164] = 28'h6bf_5b81;
	assign thr_rom[165] = 28'h6c1_f0a7;
	assign thr_rom[166] = 28'h6c4_8af9;
	assign thr_rom[167] = 28'h6c7_2a7c;
	assign thr_rom[168] = 28'h6c9_cf32;
	assign thr_rom[169] = 28'h6cc_791e;
	assign thr_rom[170] = 28'h6cf_2842;
	assign thr_rom[171] = 28'h6d1_dca2;
	assign thr_rom[172] = 28'h6d4_9641;
	assign thr_rom[173] = 28'h6d7_5521;
	assign thr_rom[174] = 28'h6da_1946;
	assign thr_rom[175] = 28'h6dc_e2b2;
	assign thr_rom[176] = 28'h6df_b168;
	assign thr_rom[177] = 28'h6e2_856a;
	assign thr_rom[178] = 28'h6e5_5ebd;
	assign thr_rom[179] = 28'h6e8_3d63;
	assign thr_rom[180] = 28'h6eb_215d;
	assign thr_rom[181] = 28'h6ee_0ab1;
	assign thr_rom[182] = 28'h6f0_f95f;
	assign thr_rom[183] = 28'h6f3_ed6b;
	assign thr_rom[184] = 28'h6f6_e6d8;
	assign thr_rom[185] = 28'h6f9_e5a8;
	assign thr_rom[186] = 28'h6fc_e9de;
	assign thr_rom[187] = 28'h6ff_f37e;
	assign thr_rom[188] = 28'h701_8145;
	assign thr_rom[189] = 28'h703_0b82;
	assign thr_rom[190] = 28'h704_9877;
	assign thr_rom[191] = 28'h706_2827;
	assign thr_rom[192] = 28'h707_ba92;
	assign thr_rom[193] = 28'h709_4fb9;
	assign thr_rom[194] = 28'h70a_e79f;
	assign thr_rom[195] = 28'h70c_8244;
	assign thr_rom[196] = 28'h70e_1faa;
	assign thr_rom[197] = 28'h70f_bfd2;
	assign thr_rom[198] = 28'h711_62be;
	assign thr_rom[199] = 28'h713_086e;
	assign thr_rom[200] = 28'h714_b0e4;
	assign thr_rom[201] = 28'h716_5c22;
	assign thr_rom[202] = 28'h718_0a29;
	assign thr_rom[203] = 28'h719_bafa;
	assign thr_rom[204] = 28'h71b_6e96;
	assign thr_rom[205] = 28'h71d_24ff;
	assign thr_rom[206] = 28'h71e_de36;
	assign thr_rom[207] = 28'h720_9a3c;
	assign thr_rom[208] = 28'h722_5913;
	assign thr_rom[209] = 28'h724_1abc;
	assign thr_rom[210] = 28'h725_df38;
	assign thr_rom[211] = 28'h727_a689;
	assign thr_rom[212] = 28'h729_70af;
	assign thr_rom[213] = 28'h72b_3dad;
	assign thr_rom[214] = 28'h72d_0d83;
	assign thr_rom[215] = 28'h72e_e032;
	assign thr_rom[216] = 28'h730_b5bd;
	assign thr_rom[217] = 28'h732_8e24;
	assign thr_rom[218] = 28'h734_6968;
	assign thr_rom[219] = 28'h736_478b;
	assign thr_rom[220] = 28'h738_288f;
	assign thr_rom[221] = 28'h73a_0c73;
	assign thr_rom[222] = 28'h73b_f33a;
	assign thr_rom[223] = 28'h73d_dce5;
	assign thr_rom[224] = 28'h73f_c975;
	assign thr_rom[225] = 28'h741_b8eb;
	assign thr_rom[226] = 28'h743_ab48;
	assign thr_rom[227] = 28'h745_a08f;
	assign thr_rom[228] = 28'h747_98bf;
	assign thr_rom[229] = 28'h749_93db;
	assign thr_rom[230] = 28'h74b_91e3;
	assign thr_rom[231] = 28'h74d_92d8;
	assign thr_rom[232] = 28'h74f_96bd;
	assign thr_rom[233] = 28'h751_9d92;
	assign thr_rom[234] = 28'h753_a758;
	assign thr_rom[235] = 28'h755_b411;
	assign thr_rom[236] = 28'h757_c3be;
	assign thr_rom[237] = 28'h759_d65f;
	assign thr_rom[238] = 28'h75b_ebf7;
	assign thr_rom[239] = 28'h75e_0486;
	assign thr_rom[240] = 28'h760_200e;
	assign thr_rom[241] = 28'h762_3e90;
	assign thr_rom[242] = 28'h764_600c;
	assign thr_rom[243] = 28'h766_8485;
	assign thr_rom[244] = 28'h768_abfb;
	assign thr_rom[245] = 28'h76a_d670;
	assign thr_rom[246] = 28'h76d_03e5;
	assign thr_rom[247] = 28'h76f_345a;
	assign thr_rom[248] = 28'h771_67d2;
	assign thr_rom[249] = 28'h773_9e4d;
	assign thr_rom[250] = 28'h775_d7cc;
	assign thr_rom[251] = 28'h778_1451;
	assign thr_rom[252] = 28'h77a_53dd;
	assign thr_rom[253] = 28'h77c_9671;
	assign thr_rom[254] = 28'h77e_dc0e;
	assign thr_rom[255] = 28'hf80_0000;
	/* Control registers (async reset via core_rst_s1_q) */
	reg [2:0] state_q;
	reg [7:0] bit_q;
	reg       hi_gt_q;
	reg       hi_eq_q;
	reg       lo_ge_q;
	reg       en_rom_b0_q;
	reg       en_rom_b1_q;
	reg       en_rom_b2_q;
	reg       en_rom_b3_q;
	reg       en_thr_lo_q;
	reg       en_thr_hi_q;

	/* Datapath registers (reset-free!) */
	reg [31:0] x_q;
	reg [7:0]  lo_q;
	reg [1:0]  bank_sel_q;
	reg [5:0]  idx_b0_q;
	reg [5:0]  idx_b1_q;
	reg [5:0]  idx_b2_q;
	reg [5:0]  idx_b3_q;
	reg [27:0] rom_b0_q;
	reg [27:0] rom_b1_q;
	reg [27:0] rom_b2_q;
	reg [27:0] rom_b3_q;
	reg [27:0] thr_q;

	wire [31:0] thr_32b = {1'b0, thr_q[27], 3'h7, thr_q[26:0]};

	/* Pre-decode input classification */
	wire in_is_nan  = (in_data[30:23] == 8'hff) && (in_data[22:0] != 23'd0);
	wire in_neg_nan = in_data[31] | in_is_nan;
	wire in_ge_one  = !in_neg_nan && (in_data[30:23] >= 8'h7f);

	assign in_ready = (state_q == ST_IDLE);

	/* Split 16-bit comparators for cmos3 <= 12 */
	wire cmp_hi_gt = (x_q[31:16] >  thr_32b[31:16]);
	wire cmp_hi_eq = (x_q[31:16] == thr_32b[31:16]);
	wire cmp_lo_ge = (x_q[15:0]  >= thr_32b[15:0]);
	wire cmp_ge    = hi_gt_q | (hi_eq_q & lo_ge_q);

	wire [7:0] next_lo   = (state_q == ST_UPD && cmp_ge) ? (lo_q | bit_q) : lo_q;
	wire [7:0] next_bit  = {1'b0, bit_q[7:1]};
	reg  [7:0] next_mask;
	always @(*) begin
		case (next_bit)
			8'h40:   next_mask = 8'h3f;
			8'h20:   next_mask = 8'h1f;
			8'h10:   next_mask = 8'h0f;
			8'h08:   next_mask = 8'h07;
			8'h04:   next_mask = 8'h03;
			8'h02:   next_mask = 8'h01;
			default: next_mask = 8'h00;
		endcase
	end

	wire [7:0] next_idx = next_lo | next_mask;

	wire [27:0] rom_mux = (bank_sel_q == 2'd0) ? rom_b0_q :
	                      (bank_sel_q == 2'd1) ? rom_b1_q :
	                      (bank_sel_q == 2'd2) ? rom_b2_q : rom_b3_q;

	wire go_rom_from_idle = (state_q == ST_IDLE) && in_valid && !(in_neg_nan || in_ge_one);
	wire go_rom_from_upd  = (state_q == ST_UPD)  && (bit_q != 8'h01);

	always @(posedge clk or negedge core_rst_s1_q) begin
		if (!core_rst_s1_q) begin
			state_q     <= ST_IDLE;
			bit_q       <= 8'h80;
			out_valid_q <= 1'b0;
			hi_gt_q     <= 1'b0;
			hi_eq_q     <= 1'b0;
			lo_ge_q     <= 1'b0;
			en_rom_b0_q <= 1'b0;
			en_rom_b1_q <= 1'b0;
			en_rom_b2_q <= 1'b0;
			en_rom_b3_q <= 1'b0;
			en_thr_lo_q <= 1'b0;
			en_thr_hi_q <= 1'b0;
		end else begin
			en_rom_b0_q <= go_rom_from_idle || go_rom_from_upd;
			en_rom_b1_q <= go_rom_from_idle || go_rom_from_upd;
			en_rom_b2_q <= go_rom_from_idle || go_rom_from_upd;
			en_rom_b3_q <= go_rom_from_idle || go_rom_from_upd;
			en_thr_lo_q <= (state_q == ST_ROM_B);
			en_thr_hi_q <= (state_q == ST_ROM_B);

			case (state_q)
				ST_IDLE: begin
					if (in_valid) begin
						if (in_neg_nan || in_ge_one) begin
							state_q <= ST_OUT;
						end else begin
							state_q <= ST_ROM_B;
							bit_q   <= 8'h80;
						end
					end
				end
				ST_ROM_B: begin
					state_q <= ST_ROM_M;
				end
				ST_ROM_M: begin
					state_q <= ST_CMP;
				end
				ST_CMP: begin
					state_q <= ST_UPD;
					hi_gt_q <= cmp_hi_gt;
					hi_eq_q <= cmp_hi_eq;
					lo_ge_q <= cmp_lo_ge;
				end
				ST_UPD: begin
					if (bit_q == 8'h01) begin
						state_q <= ST_OUT;
					end else begin
						state_q <= ST_ROM_B;
						bit_q   <= next_bit;
					end
				end
				ST_OUT: begin
					if (!out_valid_q) begin
						out_valid_q <= 1'b1;
					end else if (out_ready) begin
						out_valid_q <= 1'b0;
						state_q     <= ST_IDLE;
					end
				end
				default: state_q <= ST_IDLE;
			endcase
		end
	end

	/* Reset-free datapath FFs with bank-split enables */
	always @(posedge clk) begin
		if (state_q == ST_IDLE && in_valid) begin
			x_q[15:0]  <= in_data[15:0];
			x_q[31:16] <= in_data[31:16];
			lo_q       <= in_neg_nan ? 8'h00 : (in_ge_one ? 8'hff : 8'h00);
			bank_sel_q <= 2'd1;
			idx_b0_q   <= 6'h3f;
			idx_b1_q   <= 6'h3f;
			idx_b2_q   <= 6'h3f;
			idx_b3_q   <= 6'h3f;
		end else if (state_q == ST_UPD) begin
			lo_q       <= next_lo;
			bank_sel_q <= next_idx[7:6];
			idx_b0_q   <= next_idx[5:0];
			idx_b1_q   <= next_idx[5:0];
			idx_b2_q   <= next_idx[5:0];
			idx_b3_q   <= next_idx[5:0];
		end

		if (en_rom_b0_q) rom_b0_q <= thr_rom[{2'd0, idx_b0_q}];
		if (en_rom_b1_q) rom_b1_q <= thr_rom[{2'd1, idx_b1_q}];
		if (en_rom_b2_q) rom_b2_q <= thr_rom[{2'd2, idx_b2_q}];
		if (en_rom_b3_q) rom_b3_q <= thr_rom[{2'd3, idx_b3_q}];

		if (en_thr_lo_q) thr_q[13:0]  <= rom_mux[13:0];
		if (en_thr_hi_q) thr_q[27:14] <= rom_mux[27:14];

		if (state_q == ST_OUT && !out_valid_q) begin
			out_data_q <= lo_q;
		end
	end
endmodule

`default_nettype wire
