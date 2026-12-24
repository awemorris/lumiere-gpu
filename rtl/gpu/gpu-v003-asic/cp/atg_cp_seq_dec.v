/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_seq_dec: atg_cp_seq's decoders, combinational
 * (spec/gpu/cp/atg_cp_seq_dec.md).
 *
 * Header (hdr): h_known (class 0 or 1 and a known op; also DISP_SET and
 * FLIP from the firmware's micro-op FIFO, hdr_fw), h_absent (the op's
 * unit is absent: fault 2; also DISP_SET and FLIP without HAS_DISP),
 * h_need (payload dwords the op needs; SET_REG and DISP_SET: n rounded
 * up to even, so that an odd n is short).
 *
 * Payload (the dword in hand, in_data, at p of the current op): pay_bad is
 * an index of SET_REG (even p) outside 0x000-0x2FF, or an offset of
 * DISP_SET (even p) that is not one of its registers (docs/ghci.md section
 * 7.3: CTRL 0x10, FB_STRIDE 0x28, FB_SIZE 0x2C, the timing and SYNC_POL
 * 0x30-0x50, PCLK_SEL 0x58, CURSOR_POS 0xA4, CURSOR_CTRL 0xA8; FB_NEXT is
 * FLIP's): fault 3 with fault_addr = the dword.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_seq_dec #(
	parameter [7:0] UNITS = 8'h03,	/* Present blocks, STATUS busy-bit order */
	parameter HAS_VSYNC = 0,	/* WAIT_VSYNC is present */
	parameter HAS_DISP = 0,	/* a DISP2 controller: DISP_SET and FLIP are present */
	parameter HAS_CURSOR = 0,
	parameter HAS_I2C = 0,
	parameter HAS_HW_WALKER = 0,
	parameter HAS_PROT = 0,
	parameter HAS_MESH = 0,
	parameter HAS_SECONDARY_RING = 0,
	parameter HAS_CPU = 0,
	parameter HAS_INDIRECT_DRAW = 0,
	parameter GHCI_MINOR = 0,
	parameter ENABLE_SYNC2 = 0,
	parameter ENABLE_INLINE_UNIFORM_BLOCK = 0,
	parameter MAX_VIEWPORTS = 1
) (
	input wire [31:0] hdr,
	input wire hdr_fw,
	input wire is_ghci_in,
	output reg h_known,
	output reg h_absent,
	output reg [7:0] h_need,
	output reg h_short,
	output wire h_zero,
	output wire hdr_fault,
	output wire hdr_short,
	input wire vendor,
	input wire [7:0] op,
	input wire [7:0] p,
	input wire [31:0] in_data,
	output wire pay_bad,
	output wire pay_absent
);
	localparam [7:0] OP_NOP = 8'd0;
	localparam [7:0] OP_SET_REG = 8'd1;
	localparam [7:0] OP_BLIT = 8'd2;
	localparam [7:0] OP_DRAW = 8'd3;
	localparam [7:0] OP_DISPATCH = 8'd4;
	localparam [7:0] OP_FENCE = 8'd5;
	localparam [7:0] OP_WAIT_IDLE = 8'd6;
	localparam [7:0] OP_LOAD_CONST = 8'd7;
	localparam [7:0] OP_LOAD_PROGRAM = 8'd8;
	localparam [7:0] OP_WAIT_FENCE = 8'd9;
	localparam [7:0] OP_PERF_RESET = 8'd10;
	localparam [7:0] OP_WAIT_VSYNC = 8'd11;
	localparam [7:0] OP_INVALIDATE = 8'd12;
	localparam [7:0] OP_RESULT = 8'd13;
	localparam [7:0] OP_QUERY = 8'd14;
	localparam [7:0] OP_DISP_SET = 8'd15;
	localparam [7:0] OP_FLIP = 8'd16;
	localparam [7:0] OP_BARRIER = 8'd20;
	localparam [7:0] OP_SEMAPHORE_SIGNAL = 8'd21;
	localparam [7:0] OP_SEMAPHORE_WAIT = 8'd22;
	localparam [7:0] OP_BIND_DESC = 8'd23;

	/* GHCI 1.0 Structured Command Opcodes */
	localparam [7:0] CMD_VM_MAP                = 8'h10;
	localparam [7:0] CMD_VM_UNMAP              = 8'h11;
	localparam [7:0] CMD_SESSION_OPEN          = 8'h12;
	localparam [7:0] CMD_SESSION_CLOSE         = 8'h13;
	localparam [7:0] CMD_BIND_SESSION          = 8'h14;
	localparam [7:0] CMD_QUERY_CAPS            = 8'h15;
	localparam [7:0] CMD_FAULT_LOG_SETUP       = 8'h16;
	localparam [7:0] CMD_VM_QUERY_PT_MEM       = 8'h17;
	localparam [7:0] CMD_MMU_ENABLE            = 8'h18;

	localparam [7:0] CMD_BIND_PIPELINE         = 8'h20;
	localparam [7:0] CMD_BIND_VERTEX_BUFFERS   = 8'h21;
	localparam [7:0] CMD_BIND_INDEX_BUFFER     = 8'h22;
	localparam [7:0] CMD_BIND_DESCRIPTOR_TABLE = 8'h23;
	localparam [7:0] CMD_SET_VIEWPORT          = 8'h24;
	localparam [7:0] CMD_SET_SCISSOR           = 8'h25;
	localparam [7:0] CMD_SET_DYNAMIC_STATE     = 8'h26;
	localparam [7:0] CMD_DRAW                  = 8'h27;
	localparam [7:0] CMD_DRAW_INDEXED          = 8'h28;
	localparam [7:0] CMD_DRAW_INDIRECT         = 8'h29;
	localparam [7:0] CMD_DRAW_MESH_TASKS       = 8'h2a;
	localparam [7:0] CMD_BEGIN_RENDER_PASS     = 8'h2b;
	localparam [7:0] CMD_END_RENDER_PASS       = 8'h2c;
	localparam [7:0] CMD_LOAD_CONST            = 8'h2d;
	localparam [7:0] CMD_DISPATCH_INDIRECT     = 8'h2e;
	localparam [7:0] CMD_DISPATCH_BASE         = 8'h2f;

	localparam [7:0] CMD_DISPATCH              = 8'h30;
	localparam [7:0] CMD_BARRIER               = 8'h31;
	localparam [7:0] CMD_EXECUTE_COMMANDS      = 8'h32;
	localparam [7:0] CMD_FENCE                 = 8'h33;
	localparam [7:0] CMD_WAIT_FENCE            = 8'h34;
	localparam [7:0] CMD_WRITE_TIMESTAMP       = 8'h35;
	localparam [7:0] CMD_BEGIN_QUERY           = 8'h36;
	localparam [7:0] CMD_END_QUERY             = 8'h37;
	localparam [7:0] CMD_BARRIER2              = 8'h38;
	localparam [7:0] CMD_WRITE_MEM             = 8'h3C;

	localparam [7:0] CMD_COPY_BUFFER           = 8'h40;
	localparam [7:0] CMD_COPY_IMAGE            = 8'h41;
	localparam [7:0] CMD_BLIT                  = 8'h42;
	localparam [7:0] CMD_FILL_BUFFER           = 8'h43;
	localparam [7:0] CMD_RESOLVE_IMAGE         = 8'h44;
	localparam [7:0] CMD_COPY_BUFFER_TO_IMAGE  = 8'h45;
	localparam [7:0] CMD_COPY_IMAGE_TO_BUFFER  = 8'h46;

	localparam [7:0] CMD_DISP_SET              = 8'h50;
	localparam [7:0] CMD_FLIP                  = 8'h51;

	localparam [7:0] VOP_DRAW_RAW = 8'd0;
	localparam [7:0] VOP_DBG_MARK = 8'd1;

	wire is_ghci = is_ghci_in;
	/* Shallow pure-Boolean 8-bit decrementer (hdr[15:8] - 1, <= 6 cmos3). */
	wire [7:0] gn_x = hdr[15:8];
	wire gn_z10 = !(gn_x[1] | gn_x[0]);
	wire gn_z20 = !(gn_x[2] | gn_x[1] | gn_x[0]);
	wire gn_z32 = !(gn_x[3] | gn_x[2]);
	wire gn_z42 = !(gn_x[4] | gn_x[3] | gn_x[2]);
	wire gn_z53 = !(gn_x[5] | gn_x[4] | gn_x[3]);
	wire gn_z64 = !(gn_x[6] | gn_x[5] | gn_x[4]);
	wire gn_z30 = gn_z10 & gn_z32;
	wire [7:0] ghci_n = {
		gn_x[7] ^ (gn_z64 & gn_z30),
		gn_x[6] ^ (gn_z53 & gn_z20),
		gn_x[5] ^ (gn_z42 & gn_z10),
		gn_x[4] ^ gn_z30,
		gn_x[3] ^ gn_z20,
		gn_x[2] ^ gn_z10,
		gn_x[1] ^ !gn_x[0],
		!gn_x[0]
	};
	wire [7:0] h_n = hdr[7:0];

	/* n rounded up to even (the pairs of SET_REG and DISP_SET). */
	wire [7:0] h_n_even = {h_n[7:1], 1'b0};

	wire hz_std_w  = !(hdr[7] | hdr[6] | hdr[5]) && !(hdr[4] | hdr[3] | hdr[2]) && !(hdr[1] | hdr[0]);
	wire hz_ghci_w = !(hdr[15] | hdr[14] | hdr[13]) && !(hdr[12] | hdr[11] | hdr[10]) && !(hdr[9] | !hdr[8]);
	assign h_zero = is_ghci ? hz_ghci_w : hz_std_w;

	/* Precomputed 4-bit length checks on hdr[11:8]; ghci_hi_nz factored out to shorten path (<= 11 cmos3). */
	wire ghci_hi_nz = |hdr[15:12];
	wire [3:0] gl = hdr[11:8];
	wire g_le_1  = !gl[3] && !gl[2] && !gl[1];
	wire g_le_2  = !gl[3] && !gl[2] && !(gl[1] && gl[0]);
	wire g_le_3  = !gl[3] && !gl[2];
	wire g_le_4  = !gl[3] && (!gl[2] || (!gl[1] && !gl[0]));
	wire g_le_5  = !gl[3] && (!gl[2] || !gl[1]);
	wire g_le_6  = !gl[3] && !(gl[2] && gl[1] && gl[0]);
	wire g_le_7  = !gl[3];
	wire g_le_9  = !gl[3] || (!gl[2] && !gl[1]);
	wire g_le_10 = !gl[3] || (!gl[2] && !(gl[1] && gl[0]));
	wire g_le_11 = !gl[3] || !gl[2];

	wire std_hi_nz = |hdr[7:4];
	wire s_lt_1 = !std_hi_nz && (hdr[3:0] < 4'd1);
	wire s_lt_2 = !std_hi_nz && (hdr[3:0] < 4'd2);
	wire s_lt_3 = !std_hi_nz && (hdr[3:0] < 4'd3);
	wire s_lt_4 = !std_hi_nz && (hdr[3:0] < 4'd4);
	wire s_lt_9 = !std_hi_nz && (hdr[3:0] < 4'd9);

	/* Parallel per-group GHCI 1.0 decode with 4-bit Shannon-style SOP (<= 11 cmos3). */
	wire g_hi1 = !hdr[7] && !hdr[6] && (hdr[5:4] == 2'd1);
	wire g_hi2 = !hdr[7] && !hdr[6] && (hdr[5:4] == 2'd2);
	wire g_hi3 = !hdr[7] && !hdr[6] && (hdr[5:4] == 2'd3);
	wire g_hi4 = !hdr[7] &&  hdr[6] && (hdr[5:4] == 2'd0);
	wire g_hi5 = !hdr[7] &&  hdr[6] && (hdr[5:4] == 2'd1);
	wire [3:0] glo = hdr[3:0];

	wire g_lo_0_8  = !glo[3] || !(glo[2] | glo[1] | glo[0]);
	wire g_lo_0_6  = !glo[3] && !(glo[2] && glo[1] && glo[0]);
	wire g_lo_0_7  = !glo[3];
	wire g_lo_0_14 = !(glo[3] && glo[2] && glo[1] && glo[0]);
	wire g_lo_0_1  = !glo[3] && !glo[2] && !glo[1];

	wire g_known_w = (g_hi1 && g_lo_0_8) || (g_hi2 && (g_lo_0_14 || ((GHCI_MINOR != 0) && (glo == 4'hF)))) ||
	                 (g_hi3 && (g_lo_0_7 || (glo == 4'hC) || ((GHCI_MINOR != 0) && (glo == 4'h8)))) || (g_hi4 && g_lo_0_6) ||
	                 (g_hi5 && g_lo_0_7 && !hdr_fw);

	/* W01 §7.2: 0x10/0x11 always accepted; 0x12/0x13/0x16 gated on CAP_MMU || CAP_PROT; 0x17/0x18 gated on CAP_MMU. */
	wire cap_iso = (HAS_HW_WALKER != 0) || (HAS_PROT != 0);
	wire g_abs_h1 = g_hi1 && (
		(((glo == 4'h2) || (glo == 4'h3) || (glo == 4'h6)) && !cap_iso) ||
		(((glo == 4'h7) || (glo == 4'h8)) && (HAS_HW_WALKER == 0))
	);
	wire g_abs_h2_mesh = (glo == 4'hA) && (!UNITS[6] || HAS_MESH == 0);
	wire g_abs_h2_ind  = ((glo == 4'h9) || (glo == 4'hE)) && ((HAS_INDIRECT_DRAW == 0) || (HAS_CPU == 0));
	wire g_abs_h2_lc   = (glo == 4'hD) && hdr[16] && !(|hdr[31:17]) && ((GHCI_MINOR == 0) || (ENABLE_INLINE_UNIFORM_BLOCK == 0));
	wire g_abs_h2_disp = ((glo != 4'hF) || (GHCI_MINOR != 0)) && !UNITS[6];
	wire g_abs_h2 = g_hi2 && ((g_abs_h2_mesh || g_abs_h2_ind) || (g_abs_h2_lc || g_abs_h2_disp));
	wire g_abs_h3 = g_hi3 && (
		((glo == 4'h0) && !UNITS[6]) ||
		((glo == 4'h2) && !HAS_SECONDARY_RING) ||
		((glo == 4'h5) && (HAS_CPU == 0)) ||
		(((glo == 4'h6) || (glo == 4'h7)) && (!UNITS[4] || (HAS_CPU == 0))) ||
		((GHCI_MINOR != 0) && (glo == 4'h8) && (ENABLE_SYNC2 == 0))
	);
	wire g_abs_h4 = g_hi4 && g_lo_0_6 && !UNITS[1];
	wire g_abs_h5 = g_hi5 && g_lo_0_7 && (HAS_DISP == 0);
	wire g_absent_w = (g_abs_h1 || g_abs_h2) || ((g_abs_h3 || g_abs_h4) || g_abs_h5);

	/* Per-group 4-bit need & short using pre-decoded 2-bit halves of glo[3:0]. */
	wire gl0 = !glo[1] && !glo[0];
	wire gl1 = !glo[1] &&  glo[0];
	wire gl2 =  glo[1] && !glo[0];
	wire gl3 =  glo[1] &&  glo[0];
	wire gh0 = !glo[3] && !glo[2];
	wire gh1 = !glo[3] &&  glo[2];
	wire gh2 =  glo[3] && !glo[2];
	wire gh3 =  glo[3] &&  glo[2];

	wire [3:0] g1_need_w = {
		gh0 && gl0,
		(gh0 && gl1) || (gh1 && (gl1 || gl2 || gl3)) || (gh2 && gl0),
		(gh0 && (gl1 || gl2)) || (gh1 && gl2),
		gh0 || (gh1 && (gl0 || gl1)) || (gh2 && gl0)
	};
	wire [3:0] g2_need_w = {
		gh2 && gl3,
		gh1 || (gh2 && (gl0 || gl1)) || (gh3 && (gl2 || gl3)),
		(gh0 && !gl1) || (gh1 && gl0) || (gh2 && (gl1 || gl2)) || (gh3 && (gl1 || gl3)),
		(gh0 && glo[1]) || (gh1 && gl2) || (gh2 && (gl0 || glo[1] || (gl1 && hdr[17]))) || (gh3 && (gl1 || gl2))
	};
	wire [3:0] g3_need_w = {
		gh2 && gl0,
		(gh0 && gl3) || (gh1 && gl0) || (gh3 && gl0),
		(gh0 && !gl3) || (gh1 && !gl0),
		(!glo[3] && !(gh1 && gl0)) || (gh2 && gl0)
	};
	wire [3:0] g4_need_w = {
		(gh0 && (gl1 || gl2)) || (gh1 && !gl3),
		gh0 && (gl0 || gl3),
		(gh0 && !gl3) || (gh1 && gl0),
		(gh0 && (gl0 || gl2)) || (gh1 && (gl1 || gl2))
	};
	reg [3:0] g5_need_w, g5_exp_dw_w;
	always @(*) begin
		case (glo[2:0])
		3'd0: begin g5_need_w = 4'd5; g5_exp_dw_w = 4'd6; end
		3'd1: begin g5_need_w = 4'd9; g5_exp_dw_w = 4'd10; end
		3'd2: begin g5_need_w = 4'd7; g5_exp_dw_w = 4'd8; end
		3'd3: begin g5_need_w = 4'd8; g5_exp_dw_w = 4'd9; end
		3'd4: begin g5_need_w = 4'd3; g5_exp_dw_w = 4'd4; end
		3'd5: begin g5_need_w = 4'd8; g5_exp_dw_w = 4'd9; end
		3'd6: begin g5_need_w = 4'd6; g5_exp_dw_w = 4'd7; end
		default: begin g5_need_w = 4'd9; g5_exp_dw_w = 4'd10; end
		endcase
	end

	/* Flat Boolean multi-viewport (1 + 6*(c+1)) and multi-scissor (1 + 4*(c+1)) length checks (zero bare arithmetic). */
	wire [3:0] vp_c = hdr[23:20];
	wire [7:0] vp_l = hdr[15:8];
	wire vp_v5_c0 = vp_c[2] & (vp_c[1] | vp_c[0]);
	wire vp_v5_c1 = (!vp_c[2] & !vp_c[1]) | (vp_c[2] & vp_c[1] & vp_c[0]);
	wire vp_v5    = vp_c[3] ? vp_v5_c1 : vp_v5_c0;
	wire vp_v6    = vp_c[3] & (vp_c[2] | vp_c[1]);
	wire vp_ne_e  = vp_l[7] | !vp_l[0] | !(vp_l[1] ^ vp_c[0]) | !(vp_l[2] ^ vp_c[1]);
	wire vp_ne3   = (vp_l[3] ^ vp_c[2]) ^ vp_c[0];
	wire vp_ne4   = (vp_l[4] ^ vp_c[3]) ^ ((vp_c[1] & (!vp_c[2] | vp_c[0])) | (vp_c[2] & !vp_c[1] & !vp_c[0]));
	wire vp_ne5   = vp_l[5] ^ vp_v5;
	wire vp_ne6   = vp_l[6] ^ vp_v6;
	wire vp_ne_fast = vp_ne_e | vp_ne3 | vp_ne6;

	wire sc_ne_e  = vp_l[7] | vp_l[1] | !vp_l[0] | !(vp_l[2] ^ vp_c[0]);
	wire sc_ne3   = (vp_l[3] ^ vp_c[1]) ^ vp_c[0];
	wire sc_ne4   = (vp_l[4] ^ vp_c[2]) ^ (vp_c[1] & vp_c[0]);
	wire sc_ne5   = (vp_l[5] ^ vp_c[3]) ^ (vp_c[2] & vp_c[1] & vp_c[0]);
	wire sc_ne6   = vp_l[6] ^ (vp_c[3] & vp_c[2] & vp_c[1] & vp_c[0]);
	wire sc_ne_fast = (sc_ne_e | sc_ne6) | (sc_ne3 | sc_ne4);

	wire g1_short_w = !ghci_hi_nz && (
		(gh0 && ((gl0 && g_le_9) || (gl1 && g_le_7) || (gl2 && g_le_3) || (gl3 && g_le_1))) ||
		(gh1 && ((gl0 && g_le_1) || (gl1 && g_le_4) || (gl2 && g_le_6) || (gl3 && g_le_4))) ||
		(gh2 && gl0 && g_le_5)
	);
	wire g2_short_lo_fast =
		(gh0 && ((!ghci_hi_nz && ((gl0 && g_le_2) || (gl2 && g_le_3))) || (gl3 && (ghci_hi_nz || (gl != 4'd4))))) ||
		(gh1 && !ghci_hi_nz && ((gl2 && g_le_5) || (gl3 && g_le_4)));
	wire g2_short_hi =
		(gh2 && ((!ghci_hi_nz && ((gl0 && g_le_5) || (gl2 && g_le_3) || (gl3 && g_le_9))) ||
		         (gl1 && (ghci_hi_nz || (gl != (hdr[17] ? 4'd8 : 4'd7)))))) ||
		(gh3 && ((!ghci_hi_nz && ((gl1 && g_le_3) || (gl2 && g_le_5))) ||
		         ((GHCI_MINOR != 0) && gl3 && (ghci_hi_nz || (gl != 4'd7)))));
	wire g_hi2_lo = g_hi2 && !glo[3];
	wire g_hi2_hi = g_hi2 &&  glo[3];
	wire g3_short_w =
		(!ghci_hi_nz && ((gh0 && ((gl3 && g_le_5) || (!gl3 && g_le_3))) ||
		                 (gh1 && ((gl0 && g_le_4) || (!gl0 && g_le_3))))) ||
		((GHCI_MINOR != 0) && gh2 && gl0 && (ghci_hi_nz || (gl != 4'd10))) ||
		(gh3 && gl0 && (ghci_hi_nz || (gl != 4'd5)));
	wire g4_short_w = !ghci_hi_nz && (
		(gh0 && ((gl0 && g_le_7) || (gl1 && g_le_10) || (gl2 && g_le_11) || (gl3 && g_le_4))) ||
		(gh1 && ((gl0 && g_le_10) || ((gl1 || gl2) && g_le_9)))
	);
	wire g5_short_w = g_lo_0_7 && !hdr_fw && !g_abs_h5 && (ghci_hi_nz || (gl != g5_exp_dw_w));

	wire g_need_var = g_hi2 && ((gh0 && gl1) || (gh3 && gl1) ||
	                  ((GHCI_MINOR != 0) && gh1 && (gl0 || gl1)));
	wire [3:0] g_need_const4 =
		(({4{g_hi1}} & g1_need_w) | ({4{g_hi2}} & g2_need_w)) |
		(({4{g_hi3}} & g3_need_w) | ({4{g_hi4}} & g4_need_w) | ({4{g_hi5}} & g5_need_w));
	wire g_short_fast = ((g_hi1 && g1_short_w) || (g_hi2_lo && g2_short_lo_fast) || (g_hi2_hi && g2_short_hi)) ||
	                    ((g_hi3 && g3_short_w) || (g_hi4 && g4_short_w) || (g_hi5 && g5_short_w));
	wire sel_vp_g = is_ghci && g_hi2 && gh1 && gl0;
	wire sel_sc_g = is_ghci && g_hi2 && gh1 && gl1;
	wire vp_hit_a_n = (GHCI_MINOR != 0) ? !(sel_vp_g & vp_ne4) : 1'b1;
	wire vp_hit_b_n = (GHCI_MINOR != 0) ? !(sel_vp_g & vp_ne5) : 1'b1;
	wire vp_hit_c_n = !(sel_vp_g & ((GHCI_MINOR != 0) ? vp_ne_fast : (ghci_hi_nz || (gl != 4'd7))));
	wire sc_hit_a_n = (GHCI_MINOR != 0) ? !(sel_sc_g & sc_ne5) : 1'b1;
	wire sc_hit_b_n = !(sel_sc_g & ((GHCI_MINOR != 0) ? sc_ne_fast : (ghci_hi_nz || (gl != 4'd5))));
	wire vpsc_hi    = !(vp_hit_a_n & vp_hit_b_n & sc_hit_a_n);
	wire vpsc_lo    = !(vp_hit_c_n & sc_hit_b_n);

	/* Parallel flat legacy/vendor decode via direct hdr[31:24] bit checks (<= 8 cmos3). */
	wire [5:0] sop = hdr[29:24];
	wire vop_en    = !hdr[31] &&  hdr[30] && !(|sop[5:1]);
	wire std_en    = !hdr[31] && !hdr[30] && !sop[5];
	wire sop_0_16  = std_en && (!sop[4] || !(|sop[3:1]) && !sop[0]);
	wire sop_20_22 = std_en && (sop[4:2] == 3'b101);

	wire s_vdraw   = vop_en && !sop[0];
	wire s_vdbg    = vop_en &&  sop[0];
	wire s_setreg  = std_en && (sop[4:0] == 5'd1);
	wire s_blit    = std_en && (sop[4:0] == 5'd2);
	wire s_draw    = std_en && (sop[4:0] == 5'd3);
	wire s_disp    = std_en && (sop[4:0] == 5'd4);
	wire s_fence   = std_en && (sop[4:0] == 5'd5);
	wire s_lconst  = std_en && (sop[4:0] == 5'd7);
	wire s_lprog   = std_en && (sop[4:0] == 5'd8);
	wire s_wfence  = std_en && (sop[4:0] == 5'd9);
	wire s_wvsync  = std_en && (sop[4:0] == 5'd11);
	wire s_result  = std_en && (sop[4:0] == 5'd13);
	wire s_query   = std_en && (sop[4:0] == 5'd14);
	wire s_dset    = std_en && (sop[4:0] == 5'd15);
	wire s_flip    = std_en && (sop[4:0] == 5'd16);
	wire s_bar     = std_en && (sop[4:0] == 5'd20);
	wire s_sem     = std_en && ((sop[4:0] == 5'd21) || (sop[4:0] == 5'd22));
	wire s_bdesc   = std_en && (sop[4:0] == 5'd23);

	wire s_known_w  = vop_en || ((sop_0_16 || sop_20_22 || s_bdesc) && !(hdr_fw && (s_dset || s_flip)));
	wire s_absent_w = (s_vdraw && !UNITS[3]) ||
	                  (s_blit && !UNITS[1]) ||
	                  (s_draw && !UNITS[2]) ||
	                  ((s_disp || s_lconst || s_bdesc) && !UNITS[6]) ||
	                  (s_wvsync && (HAS_VSYNC == 0)) ||
	                  (s_query && !UNITS[4]) ||
	                  ((s_dset || s_flip) && (HAS_DISP == 0));

	wire s_even_var = s_setreg || s_dset;
	wire s_n1 = s_vdbg || s_lprog || s_query || s_bar;
	wire s_n2 = s_fence || s_wfence;
	wire s_n3 = s_disp || s_lconst || s_result || s_bdesc;
	wire s_n4 = s_flip || s_sem;
	wire s_n9 = s_vdraw;

	wire [7:0] s_need_const = {
		4'd0,
		s_n9,
		s_n4,
		s_n2 | s_n3,
		s_n1 | s_n3 | s_n9
	};
	wire [7:0] s_need_w  = s_even_var ? h_n_even : s_need_const;
	wire s_short_g0 = !sop[4] && !sop[3] && (
		((sop[2:0] == 3'd1) && hdr[0]) ||
		(((sop[2:0] == 3'd4) || (sop[2:0] == 3'd7)) && s_lt_3) ||
		((sop[2:0] == 3'd5) && s_lt_2)
	);
	wire s_short_g1 = !sop[4] && sop[3] && (
		(((sop[2:0] == 3'd0) || (sop[2:0] == 3'd6)) && s_lt_1) ||
		((sop[2:0] == 3'd1) && s_lt_2) ||
		((sop[2:0] == 3'd5) && s_lt_3) ||
		((sop[2:0] == 3'd7) && hdr[0])
	);
	wire s_short_g2 = sop[4] && !sop[3] && (
		((sop[2:0] == 3'd4) && s_lt_1) ||
		((sop[2:0] == 3'd7) && s_lt_3) ||
		((((sop[2:0] == 3'd0) || (sop[2:0] == 3'd5) || (sop[2:0] == 3'd6)) && s_lt_4))
	);
	wire s_short_w = vop_en ? (sop[0] && s_lt_1) : (std_en && (s_short_g0 || s_short_g1 || s_short_g2));

	wire s_fault      = !s_known_w || s_absent_w || s_short_w;
	wire h_short_fast = (is_ghci && g_short_fast) || (!is_ghci && s_short_w);
	wire g_flt_a_n    = !(is_ghci && !g_known_w);
	wire g_flt_b_n    = !(is_ghci && g_absent_w);
	wire g_flt_c_n    = !(is_ghci && g_short_fast);
	wire s_flt_n      = !(!is_ghci && s_fault);
	wire h_fault_fast = !(g_flt_a_n & g_flt_b_n & g_flt_c_n) || !s_flt_n;

	wire [3:0] h_need_hi = ({4{is_ghci && g_need_var}} & ghci_n[7:4]) | ({4{!is_ghci && s_even_var}} & h_n_even[7:4]);
	wire [3:0] h_need_lo = is_ghci ? (g_need_var ? ghci_n[3:0] : g_need_const4) : s_need_w[3:0];

	always @(*) begin
		h_known  = is_ghci ? g_known_w  : s_known_w;
		h_absent = is_ghci ? g_absent_w : s_absent_w;
		h_need   = {h_need_hi, h_need_lo};
		h_short  = h_short_fast || vpsc_hi || vpsc_lo;
	end

	assign hdr_fault = h_fault_fast || vpsc_hi || vpsc_lo;
	assign hdr_short = h_short;

	/* The payload's index or offset dwords (flat balanced 3-input tree, <= 10 cmos3). */
	wire is_set = !vendor && op == OP_SET_REG;
	wire is_dset = !vendor && op == OP_DISP_SET;
	wire pb_z0 = !(in_data[10] | in_data[11] | in_data[12]);
	wire pb_z1 = !(in_data[13] | in_data[14] | in_data[15]);
	wire pb_z2 = !(in_data[16] | in_data[17] | in_data[18]);
	wire pb_z3 = !(in_data[19] | in_data[20] | in_data[21]);
	wire pb_z4 = !(in_data[22] | in_data[23] | in_data[24]);
	wire pb_z5 = !(in_data[25] | in_data[26] | in_data[27]);
	wire pb_z6 = !(in_data[28] | in_data[29] | in_data[30]);
	wire pb_nz_a = ~(pb_z0 & pb_z1 & pb_z2);
	wire pb_nz_b = ~(pb_z3 & pb_z4 & pb_z5);
	wire pb_nz_c = ~(pb_z6 & !in_data[31]);
	wire in_hi22_nz = pb_nz_a | pb_nz_b | pb_nz_c;
	wire [5:0] o = in_data[7:2];
	wire o_ok_00 = !o[5] && !o[4] && ((o[3] && (o[2] || o[1])) || (!o[3] && o[2] && !o[1] && !o[0]));
	wire o_ok_01 = !o[5] &&  o[4] && !o[3] && (!o[2] || !o[0]);
	wire o_ok_10 =  o[5] && !o[4] &&  o[3] && !o[2] && (o[1] ^ o[0]);
	wire o_bad   = !(o_ok_00 || o_ok_01 || o_ok_10);
	wire dset_lo_bad = in_data[9] || in_data[8] || in_data[1] || in_data[0] || o_bad;
	wire set_bad  = is_set  && (in_hi22_nz || (in_data[9] && in_data[8]));
	wire dset_bad = is_dset && (in_hi22_nz || dset_lo_bad);
	assign pay_bad = !p[0] && (set_bad || dset_bad);

	assign pay_absent = 1'b0;

	wire unused_ok = &{1'b0, hdr[23:8], h_n[0], s_need_w[7:4], op == CMD_SESSION_OPEN, op == CMD_DISPATCH_BASE, op == CMD_BARRIER2, MAX_VIEWPORTS[0]};
endmodule

`default_nettype wire
