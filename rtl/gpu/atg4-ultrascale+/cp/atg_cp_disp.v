/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_disp: GHCI 1.0 Display Subsystem Command Processor (DSQ, opcodes
 * 0x50..0x57, Event Ring, I2C master sequencing, BOOT_DISP takeover, and
 * lifecycle/reset handling).
 *
 * Replaces the legacy 0x200 host MMIO display window with three asynchronous
 * per-display service queues (Control, Primary, Cursor, depth 8 each) fed by
 * atg_cp_seq, driving atg_dc over its internal register/flip interface and
 * reading/writing host/VRAM descriptors, flip records, completion pointers,
 * and the event ring over AMB client 3.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_disp #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter NPLANES = 1,		/* 1, or 2 with the cursor plane */
	parameter HAS_CURSOR = (NPLANES > 1),
	parameter HAS_I2C = 0,
	parameter HAS_BOOT_DISP = 0,
	parameter HAS_FMT_SRGB = 1,
	parameter HAS_FMT_RGB565 = 1,
	parameter DC_TEST_MODE = 0,
	parameter FIXED_VGA = 0,	/* 1: the one fixed 640x480@60 mode (SET_MODE compares, no mode programming) */
	parameter [31:0] VGA_PCLK_KHZ = 32'd25200,	/* that mode's pixel_clock_khz (FIXED_VGA) */
	parameter [31:0] LOCAL_BASE = 32'd0,
	parameter [31:0] LOCAL_BYTES = 32'd0,
	parameter [31:0] HOST_LIMIT = 32'd0,
	parameter NUM_DC = 1,
	parameter HAS_PMEM = 0,
	parameter CAP_DISP_PROTECTED = 0
) (
	input wire clk,
	input wire rst_n,

	/* Lifecycle & reset control (from atg_cp_ctl) */
	input wire [2:0] lc_state,
	input wire cp_halted,
	input wire cp_faulted,
	input wire disp_reset_wait,
	input wire disp_reset_pulse,
	output wire disp_reset_busy,
	output wire disp_wait,

	/* Packet decode & DSQ enqueue (from atg_cp_seq) */
	input wire disp_pkt_clr,
	input wire disp_pay_we,
	input wire [3:0] disp_pay_idx,
	input wire [31:0] disp_pay_data,
	input wire [31:0] disp_hdr,
	input wire disp_enq_valid,
	output wire disp_enq_ready,
	output wire disp_pkt_invalid,
	output wire disp_pkt_absent,
	input wire [7:0] seq_tag,

	/* Submission/completion epochs, aperture & constant-rate timestamp */
	input wire [31:0] submit_epoch,
	input wire [31:0] done_epoch,
	input wire [ADDR_W-1:0] aperture_base,
	input wire [ADDR_W-1:0] aperture_limit,
	input wire [31:0] timestamp_lo,
	input wire [31:0] timestamp_hi,

	/* BOOT_DISP takeover pulse (to atg_cp_regs) */
	output reg disp_takeover,

	/* Internal DC bus (to/from atg_dc[0..NUM_DC-1]) */
	output reg [NUM_DC-1:0] d_we,
	output reg [5:0] d_idx,
	output reg [31:0] d_wdata,
	output reg [31:0] d_wmask,
	output reg [5:0] d_ridx,
	input wire [NUM_DC*32-1:0] d_rdata,
	output reg [NUM_DC-1:0] flip_valid,
	output reg flip_plane,
	output reg [31:0] flip_base,
	input wire [NUM_DC*2-1:0] taken,
	input wire [NUM_DC*2-1:0] taken_cancel,
	input wire [NUM_DC*2-1:0] dc_pending,
	input wire [NUM_DC-1:0] dc_idle,
	input wire [NUM_DC*32-1:0] frame_count,
	output reg [NUM_DC*2-1:0] dc_err,
	input wire [NUM_DC*3-1:0] dc_ev,		/* [0] ev_vblank, [1] ev_error, [2] ev_hotplug */

	/* Protected scanout check (to/from atg_mc_prot when HAS_PMEM && !CAP_DISP_PROTECTED) */
	output reg prot_chk_valid,
	output reg [ADDR_W-1:0] prot_chk_pa,
	input wire prot_chk_ready,
	input wire prot_chk_hit,

	/* AMB client port (CP AMB mux client 3) */
	output reg req_valid,
	input wire req_ready,
	output reg req_write,
	output reg [ADDR_W-LINE_SHIFT-1:0] req_line,
	output reg [LINE_BYTES-1:0] req_be,
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* extract_enable = "no" *) output reg [LINE_BYTES*8-1:0] req_wdata,
`else
	output reg [LINE_BYTES*8-1:0] req_wdata,
`endif
	output reg [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error,

	/* Interrupt pulses */
	output reg ev_flip,
	output reg disp_irq
);
	`include "ghci_regs.vh"

	localparam integer NW4 = LINE_BYTES / 4;
	localparam integer HI_BITS = (ADDR_W > 32) ? (ADDR_W - 32) : 0;
	localparam [31:0] NUM_DC_32 = NUM_DC;
	localparam integer DO_PROT_CHK = (HAS_PMEM != 0) && (CAP_DISP_PROTECTED == 0);

	function [NUM_DC-1:0] fn_dc_oh;
		input [2:0] did;
		integer k;
		begin
			fn_dc_oh = {NUM_DC{1'b0}};
			for (k = 0; k < NUM_DC; k = k + 1)
				if ({29'd0, did} == k)
					fn_dc_oh[k] = 1'b1;
		end
	endfunction

	/* Internal DC register indices (matching atg_dc_regs / atg_dc_mode / atg_dc_i2c) */
	localparam [5:0] DC_I_STG_BASE_HI  = 6'h03;	/* 0x0C */
	localparam [5:0] DC_I_CTRL         = 6'h04;	/* 0x10 */
	localparam [5:0] DC_I_STATUS       = 6'h05;	/* 0x14 */
	localparam [5:0] DC_I_FB_SIZE      = 6'h0B;	/* 0x2C */
	localparam [5:0] DC_I_TIMING_0     = 6'h0C;	/* 0x30 H_ACTIVE */
	localparam [5:0] DC_I_TIMING_1     = 6'h0D;	/* 0x34 H_FP */
	localparam [5:0] DC_I_TIMING_2     = 6'h0E;	/* 0x38 H_SYNC */
	localparam [5:0] DC_I_TIMING_3     = 6'h0F;	/* 0x3C H_BP */
	localparam [5:0] DC_I_TIMING_4     = 6'h10;	/* 0x40 V_ACTIVE */
	localparam [5:0] DC_I_TIMING_5     = 6'h11;	/* 0x44 V_FP */
	localparam [5:0] DC_I_TIMING_6     = 6'h12;	/* 0x48 V_SYNC */
	localparam [5:0] DC_I_TIMING_7     = 6'h13;	/* 0x4C V_BP */
	localparam [5:0] DC_I_SYNC_POL     = 6'h14;	/* 0x50 */
	localparam [5:0] DC_I_PCLK_SEL     = 6'h16;	/* 0x58 */
	localparam [5:0] DC_I_STG_STRIDE   = 6'h17;	/* 0x5C */
	localparam [5:0] DC_I_I2C_CTRL     = 6'h18;	/* 0x60 */
	localparam [5:0] DC_I_I2C_DATA     = 6'h19;	/* 0x64 */
	localparam [5:0] DC_I_I2C_STATUS   = 6'h1A;	/* 0x68 */
	localparam [5:0] DC_I_STG_META     = 6'h1E;	/* 0x78 */
	localparam [5:0] DC_I_CURSOR_POS   = 6'h29;	/* 0xA4 */
	localparam [5:0] DC_I_CURSOR_CTRL  = 6'h2A;	/* 0xA8 */

	/* GHCI 1.0 Display opcodes 0x50..0x57 */
	localparam [7:0] OP_DISP_SET         = 8'h50;
	localparam [7:0] OP_FLIP             = 8'h51;
	localparam [7:0] OP_DISP_SET_MODE    = 8'h52;
	localparam [7:0] OP_DISP_QUERY_STATE = 8'h53;
	localparam [7:0] OP_DISP_SET_CURSOR  = 8'h54;
	localparam [7:0] OP_DISP_QUERY_MODES = 8'h55;
	localparam [7:0] OP_DISP_EVENT_SETUP = 8'h56;
	localparam [7:0] OP_DISP_I2C_XFER    = 8'h57;

	localparam [31:0] TOTAL_MODES = (DC_TEST_MODE != 0 || FIXED_VGA != 0) ? 32'd1 : 32'd2;

	/* ------------------------------------------------ Pure LUT/carry helpers */
	function [2:0] fn_inc3;
		input [2:0] v;
		begin
			case (v)
			3'd0: fn_inc3 = 3'd1;
			3'd1: fn_inc3 = 3'd2;
			3'd2: fn_inc3 = 3'd3;
			3'd3: fn_inc3 = 3'd4;
			3'd4: fn_inc3 = 3'd5;
			3'd5: fn_inc3 = 3'd6;
			3'd6: fn_inc3 = 3'd7;
			3'd7: fn_inc3 = 3'd0;
			endcase
		end
	endfunction

`ifdef SYNTH_KINTEX_ULTRASCALE
	localparam DSQ_HI = 1;
	localparam [3:0] DSQ_DEPTH = 4'd2;
	function [2:0] fn_inc_dsq;
		input [2:0] v;
		begin
			fn_inc_dsq = {2'd0, ~v[0]};
		end
	endfunction
`else
	localparam DSQ_HI = 7;
	localparam [3:0] DSQ_DEPTH = 4'd8;
	function [2:0] fn_inc_dsq;
		input [2:0] v;
		begin
			fn_inc_dsq = fn_inc3(v);
		end
	endfunction
`endif

	function [3:0] fn_inc4;
		input [3:0] v;
		begin
			case (v)
			4'd0:  fn_inc4 = 4'd1;  4'd1:  fn_inc4 = 4'd2;
			4'd2:  fn_inc4 = 4'd3;  4'd3:  fn_inc4 = 4'd4;
			4'd4:  fn_inc4 = 4'd5;  4'd5:  fn_inc4 = 4'd6;
			4'd6:  fn_inc4 = 4'd7;  4'd7:  fn_inc4 = 4'd8;
			4'd8:  fn_inc4 = 4'd9;  4'd9:  fn_inc4 = 4'd10;
			4'd10: fn_inc4 = 4'd11; 4'd11: fn_inc4 = 4'd12;
			4'd12: fn_inc4 = 4'd13; 4'd13: fn_inc4 = 4'd14;
			4'd14: fn_inc4 = 4'd15; default: fn_inc4 = 4'd0;
			endcase
		end
	endfunction

	function [3:0] fn_dec4;
		input [3:0] v;
		begin
			case (v)
			4'd1:  fn_dec4 = 4'd0;  4'd2:  fn_dec4 = 4'd1;
			4'd3:  fn_dec4 = 4'd2;  4'd4:  fn_dec4 = 4'd3;
			4'd5:  fn_dec4 = 4'd4;  4'd6:  fn_dec4 = 4'd5;
			4'd7:  fn_dec4 = 4'd6;  4'd8:  fn_dec4 = 4'd7;
			4'd9:  fn_dec4 = 4'd8;  4'd10: fn_dec4 = 4'd9;
			4'd11: fn_dec4 = 4'd10; 4'd12: fn_dec4 = 4'd11;
			4'd13: fn_dec4 = 4'd12; 4'd14: fn_dec4 = 4'd13;
			4'd15: fn_dec4 = 4'd14; default: fn_dec4 = 4'd0;
			endcase
		end
	endfunction

	function [6:0] fn_inc7;
		input [6:0] a;
		integer b;
		reg c;
		begin
			c = 1'b1;
			for (b = 0; b < 7; b = b + 1) begin
				fn_inc7[b] = a[b] ^ c;
				c = a[b] & c;
			end
		end
	endfunction

	function [7:0] fn_dec8;
		input [7:0] a;
		integer b;
		reg br;
		begin
			br = 1'b1;
			for (b = 0; b < 8; b = b + 1) begin
				fn_dec8[b] = a[b] ^ br;
				br = ~a[b] & br;
			end
		end
	endfunction

	function fn_gseq_lt;
		input [6:0] a;
		input [6:0] b;
		integer i;
		reg br;
		reg [6:0] diff;
		begin
			br = 1'b0;
			for (i = 0; i < 7; i = i + 1) begin
				diff[i] = b[i] ^ a[i] ^ br;
				br = (~b[i] & a[i]) | ((~(b[i] ^ a[i])) & br);
			end
			fn_gseq_lt = (diff != 7'd0) && !diff[6];
		end
	endfunction

	function fn_pa_oob;
		input [31:0] hi;
		integer b;
		begin
			fn_pa_oob = 1'b0;
			for (b = 0; b < 32; b = b + 1) begin
				if (b >= HI_BITS && hi[b])
					fn_pa_oob = 1'b1;
			end
		end
	endfunction

	localparam [31:0] HOST_LIM_NZ = (HOST_LIMIT != 32'd0) ? HOST_LIMIT : 32'd1;
	function fn_flip_pa_bad;
		input [31:0] pa_hi;
		input [31:0] pa_lo;
		reg [63:0] pa64;
		reg in_vram;
		begin
			pa64 = {pa_hi, pa_lo};
			/* verilator lint_off UNSIGNED */
			in_vram = (LOCAL_BYTES != 32'd0) &&
				(pa64 >= {32'd0, LOCAL_BASE}) &&
				(pa64 < ({32'd0, LOCAL_BASE} + {32'd0, LOCAL_BYTES}));
			/* verilator lint_on UNSIGNED */
			if (fn_pa_oob(pa_hi))
				fn_flip_pa_bad = 1'b1;
			else if (in_vram)
				fn_flip_pa_bad = 1'b0;
			else if (HOST_LIMIT != 32'd0)
				fn_flip_pa_bad = (pa64 >= {32'd0, HOST_LIM_NZ});
			else
				fn_flip_pa_bad = 1'b0;
		end
	endfunction

	function fn_pow2_ge2;
		input [15:0] x;
		integer b;
		reg seen1, multi;
		begin
			seen1 = 1'b0;
			multi = 1'b0;
			if (x[0])
				multi = 1'b1;
			for (b = 1; b < 16; b = b + 1) begin
				if (x[b]) begin
					if (seen1)
						multi = 1'b1;
					seen1 = 1'b1;
				end
			end
			fn_pow2_ge2 = seen1 && !multi;
		end
	endfunction

	function [15:0] fn_pow2_mask16;
		input [15:0] x;
		integer b, j;
		reg any_hi;
		begin
			for (b = 0; b < 16; b = b + 1) begin
				any_hi = 1'b0;
				for (j = b + 1; j < 16; j = j + 1)
					if (x[j])
						any_hi = 1'b1;
				fn_pow2_mask16[b] = any_hi;
			end
		end
	endfunction

	/* Scanout format lookup: returns {valid, dc_fmt[1:0]} */
	function [2:0] fn_scanout_fmt;
		input [7:0] fmt8;
		begin
			case (fmt8)
			8'h28: fn_scanout_fmt = {1'b1, 2'd0};				/* B8G8R8A8_UNORM */
			8'h20: fn_scanout_fmt = {1'b1, 2'd1};				/* R8G8B8A8_UNORM */
			8'h02: fn_scanout_fmt = {(HAS_FMT_RGB565 != 0), 2'd2};		/* R5G6B5_UNORM_P16 */
			8'h04: fn_scanout_fmt = {1'b1, 2'd3};				/* A2B10G10R10_UNORM_P32 */
			8'h2C: fn_scanout_fmt = {(HAS_FMT_SRGB != 0), 2'd0};		/* B8G8R8A8_SRGB */
			8'h24: fn_scanout_fmt = {(HAS_FMT_SRGB != 0), 2'd1};		/* R8G8B8A8_SRGB */
			default: fn_scanout_fmt = 3'b000;
			endcase
		end
	endfunction

	/* Mode table helper: idx 0 or 1 -> mode descriptor fields */
	function [223:0] fn_mode_entry;
		input idx;
		begin
			if (DC_TEST_MODE == 2) begin
				fn_mode_entry = {
					32'd0,		/* [223:192] mode_id */
					32'd0,		/* [191:160] flags */
					16'd20,		/* [159:144] vtotal */
					16'd19,		/* [143:128] vsync_end */
					16'd17,		/* [127:112] vsync_start */
					16'd16,		/* [111:96]  vactive */
					16'd76,		/* [95:80]   htotal */
					16'd72,		/* [79:64]   hsync_end */
					16'd68,		/* [63:48]   hsync_start */
					16'd64,		/* [47:32]   hactive */
					32'd25000	/* [31:0]    pixel_clock_khz */
				};
			end else if (DC_TEST_MODE != 0) begin
				fn_mode_entry = {
					32'd0,		/* [223:192] mode_id */
					32'd0,		/* [191:160] flags */
					16'd246,	/* [159:144] vtotal */
					16'd244,	/* [143:128] vsync_end */
					16'd242,	/* [127:112] vsync_start */
					16'd240,	/* [111:96]  vactive */
					16'd344,	/* [95:80]   htotal */
					16'd336,	/* [79:64]   hsync_end */
					16'd328,	/* [63:48]   hsync_start */
					16'd320,	/* [47:32]   hactive */
					32'd25000	/* [31:0]    pixel_clock_khz */
				};
			end else if (!idx) begin
				fn_mode_entry = {
					32'd0, 32'd0,
					16'd525, 16'd492, 16'd490, 16'd480,
					16'd800, 16'd752, 16'd656, 16'd640,
					VGA_PCLK_KHZ
				};
			end else begin
				fn_mode_entry = {
					32'd1, 32'd3,
					16'd750, 16'd730, 16'd725, 16'd720,
					16'd1650, 16'd1430, 16'd1390, 16'd1280,
					32'd74250
				};
			end
		end
	endfunction

	/* ------------------------------------------------ Packet capture & validation */
	reg [31:0] pkt_dw [1:9];
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg        disp_pkt_clr_r, disp_pay_we_r;
	reg [3:0]  disp_pay_idx_r;
	reg [31:0] disp_pay_data_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			disp_pkt_clr_r  <= 1'b0;
			disp_pay_we_r   <= 1'b0;
			disp_pay_idx_r  <= 4'd0;
		end else begin
			disp_pkt_clr_r  <= disp_pkt_clr;
			disp_pay_we_r   <= disp_pay_we;
			disp_pay_idx_r  <= disp_pay_idx;
		end
	end
	always @(posedge clk) begin
		disp_pay_data_r <= disp_pay_data;
	end
	wire        pkt_clr_eff  = disp_pkt_clr_r;
	wire        pay_we_eff   = disp_pay_we_r;
	wire [3:0]  pay_idx_eff  = disp_pay_idx_r;
	wire [31:0] pay_data_eff = disp_pay_data_r;
`else
	wire        pkt_clr_eff  = disp_pkt_clr;
	wire        pay_we_eff   = disp_pay_we;
	wire [3:0]  pay_idx_eff  = disp_pay_idx;
	wire [31:0] pay_data_eff = disp_pay_data;
`endif
	integer pk;
`ifdef SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk) begin
		if (pkt_clr_eff) begin
			for (pk = 1; pk <= 9; pk = pk + 1)
				pkt_dw[pk] <= 32'd0;
		end else if (pay_we_eff) begin
			case (pay_idx_eff)
			4'd0: pkt_dw[1] <= pay_data_eff;
			4'd1: pkt_dw[2] <= pay_data_eff;
			4'd2: pkt_dw[3] <= pay_data_eff;
			4'd3: pkt_dw[4] <= pay_data_eff;
			4'd4: pkt_dw[5] <= pay_data_eff;
			4'd5: pkt_dw[6] <= pay_data_eff;
			4'd6: pkt_dw[7] <= pay_data_eff;
			4'd7: pkt_dw[8] <= pay_data_eff;
			4'd8: pkt_dw[9] <= pay_data_eff;
			default: ;
			endcase
		end
	end
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (pk = 1; pk <= 9; pk = pk + 1)
				pkt_dw[pk] <= 32'd0;
		end else if (pkt_clr_eff) begin
			for (pk = 1; pk <= 9; pk = pk + 1)
				pkt_dw[pk] <= 32'd0;
		end else if (pay_we_eff) begin
			case (pay_idx_eff)
			4'd0: pkt_dw[1] <= pay_data_eff;
			4'd1: pkt_dw[2] <= pay_data_eff;
			4'd2: pkt_dw[3] <= pay_data_eff;
			4'd3: pkt_dw[4] <= pay_data_eff;
			4'd4: pkt_dw[5] <= pay_data_eff;
			4'd5: pkt_dw[6] <= pay_data_eff;
			4'd6: pkt_dw[7] <= pay_data_eff;
			4'd7: pkt_dw[8] <= pay_data_eff;
			4'd8: pkt_dw[9] <= pay_data_eff;
			default: ;
			endcase
		end
	end
`endif

	wire [7:0]  dec_op        = disp_hdr[7:0];
	wire [15:0] dec_hflags    = disp_hdr[31:16];
	wire        dec_cw        = dec_hflags[8];
	wire        dec_disp_bad  = (pkt_dw[1] >= NUM_DC_32);
	wire        dec_hflags_hi = |dec_hflags[15:10];

	wire        dec_f_cur     = pkt_dw[6][2];
	wire [2:0]  dec_f_fmt_map = fn_scanout_fmt(pkt_dw[5][7:0]);
	wire        dec_f_abs     = (dec_op == OP_FLIP) && dec_f_cur && (HAS_CURSOR == 0);
	wire        dec_f_rec_en  = pkt_dw[6][3];
	wire        dec_f_rec_irq = pkt_dw[6][5];
	wire        dec_f_inv     = dec_disp_bad || (|dec_hflags) ||
		(|pkt_dw[6][31:6]) || pkt_dw[7][31] ||
		(|pkt_dw[2][5:0]) || fn_flip_pa_bad(pkt_dw[3], pkt_dw[2]) ||
		(!dec_f_cur && ((pkt_dw[4] == 32'd0) || (|pkt_dw[4][5:0]) || (|pkt_dw[5][31:8]) || !dec_f_fmt_map[2])) ||
		(dec_f_cur && (HAS_CURSOR != 0) && ((pkt_dw[4] != 32'd0) || (pkt_dw[5] != 32'd0))) ||
		(dec_f_rec_irq && !dec_f_rec_en) ||
		(dec_f_rec_en && ((|pkt_dw[8][2:0]) || fn_pa_oob(pkt_dw[9])));

	wire c50_bad = dec_cw && ((|pkt_dw[2][2:0]) || fn_pa_oob(pkt_dw[3]) || (|pkt_dw[5][31:24]));
	wire c52_bad = dec_cw && ((|pkt_dw[4][2:0]) || fn_pa_oob(pkt_dw[5]) || (|pkt_dw[7][31:24]));
	wire c53_bad = dec_cw && ((|pkt_dw[5][2:0]) || fn_pa_oob(pkt_dw[6]) || (|pkt_dw[8][31:24]));
	wire c55_bad = dec_cw && ((|pkt_dw[5][2:0]) || fn_pa_oob(pkt_dw[6]) || (|pkt_dw[8][31:24]));
	wire c56_bad = dec_cw && ((|pkt_dw[5][2:0]) || fn_pa_oob(pkt_dw[6]));
	wire c57_bad = dec_cw && ((|pkt_dw[6][2:0]) || fn_pa_oob(pkt_dw[7]) || (|pkt_dw[9][31:24]));

	wire dec_50_inv = dec_disp_bad || dec_hflags_hi || (|dec_hflags[7:3]) || c50_bad;
	wire dec_52_inv = dec_disp_bad || dec_hflags_hi || (|dec_hflags[7:1]) ||
		(|pkt_dw[2][5:0]) || fn_pa_oob(pkt_dw[3]) || c52_bad;
	wire dec_53_inv = dec_disp_bad || dec_hflags_hi || (|dec_hflags[7:0]) ||
		(|pkt_dw[2][5:0]) || fn_pa_oob(pkt_dw[3]) ||
		(pkt_dw[4][31:7] == 25'd0) || (|pkt_dw[4][5:0]) || c53_bad;
	wire dec_54_abs = (dec_op == OP_DISP_SET_CURSOR) && (HAS_CURSOR == 0);
	wire dec_54_inv = dec_disp_bad || (|dec_hflags) || (|pkt_dw[3][31:1]);
	wire dec_55_inv = dec_disp_bad || dec_hflags_hi || (|dec_hflags[7:0]) ||
		(|pkt_dw[2][5:0]) || fn_pa_oob(pkt_dw[3]) || c55_bad;
	wire dec_56_en  = dec_hflags[0];
	wire dec_56_inv = dec_disp_bad || dec_hflags_hi || (|dec_hflags[7:1]) ||
		(|pkt_dw[4][31:21]) ||
		(dec_56_en && (!fn_pow2_ge2(pkt_dw[4][15:0]) || (|pkt_dw[2][5:0]) || fn_pa_oob(pkt_dw[3]))) ||
		(!dec_56_en && (pkt_dw[4][15:0] != 16'd0)) ||
		c56_bad;
	wire dec_57_abs = (dec_op == OP_DISP_I2C_XFER) && (HAS_I2C == 0);
	wire dec_57_xb_bad = (pkt_dw[3] == 32'd0) || (|pkt_dw[3][31:9]) || (pkt_dw[3][8] && (|pkt_dw[3][7:0]));
	wire dec_57_inv = dec_disp_bad || dec_hflags_hi || (|dec_hflags[7:3]) ||
		pkt_dw[2][7] || (|pkt_dw[2][31:24]) ||
		(!dec_hflags[1] && (pkt_dw[2][15:8] != 8'd0)) ||
		(!dec_hflags[2] && (pkt_dw[2][23:16] != 8'd0)) ||
		dec_57_xb_bad ||
		(|pkt_dw[4][1:0]) || fn_pa_oob(pkt_dw[5]) ||
		c57_bad;

	assign disp_pkt_absent = 1'b0;
	wire disp_pkt_invalid_comb = dec_f_abs || dec_54_abs || dec_57_abs || (
		(dec_op == OP_DISP_SET         && dec_50_inv) ||
		(dec_op == OP_FLIP             && dec_f_inv)  ||
		(dec_op == OP_DISP_SET_MODE    && dec_52_inv) ||
		(dec_op == OP_DISP_QUERY_STATE && dec_53_inv) ||
		(dec_op == OP_DISP_SET_CURSOR  && dec_54_inv) ||
		(dec_op == OP_DISP_QUERY_MODES && dec_55_inv) ||
		(dec_op == OP_DISP_EVENT_SETUP && dec_56_inv) ||
		(dec_op == OP_DISP_I2C_XFER    && dec_57_inv)
	);
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg dec_f_inv_r, dec_50_inv_r, dec_52_inv_r, dec_53_inv_r;
	reg dec_54_inv_r, dec_55_inv_r, dec_56_inv_r, dec_57_inv_r;
	reg disp_pkt_inv_f_r, disp_pkt_inv_a_r, disp_pkt_inv_b_r, disp_pkt_invalid_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			dec_f_inv_r        <= 1'b0;
			dec_50_inv_r       <= 1'b0;
			dec_52_inv_r       <= 1'b0;
			dec_53_inv_r       <= 1'b0;
			dec_54_inv_r       <= 1'b0;
			dec_55_inv_r       <= 1'b0;
			dec_56_inv_r       <= 1'b0;
			dec_57_inv_r       <= 1'b0;
			disp_pkt_inv_f_r   <= 1'b0;
			disp_pkt_inv_a_r   <= 1'b0;
			disp_pkt_inv_b_r   <= 1'b0;
			disp_pkt_invalid_r <= 1'b0;
		end else begin
			dec_f_inv_r        <= dec_f_abs || ((dec_op == OP_FLIP) && dec_f_inv);
			dec_50_inv_r       <= (dec_op == OP_DISP_SET) && dec_50_inv;
			dec_52_inv_r       <= (dec_op == OP_DISP_SET_MODE) && dec_52_inv;
			dec_53_inv_r       <= (dec_op == OP_DISP_QUERY_STATE) && dec_53_inv;
			dec_54_inv_r       <= dec_54_abs || ((dec_op == OP_DISP_SET_CURSOR) && dec_54_inv);
			dec_55_inv_r       <= (dec_op == OP_DISP_QUERY_MODES) && dec_55_inv;
			dec_56_inv_r       <= (dec_op == OP_DISP_EVENT_SETUP) && dec_56_inv;
			dec_57_inv_r       <= dec_57_abs || ((dec_op == OP_DISP_I2C_XFER) && dec_57_inv);
			disp_pkt_inv_f_r   <= dec_f_inv_r;
			disp_pkt_inv_a_r   <= dec_50_inv_r || dec_52_inv_r || dec_53_inv_r || dec_54_inv_r;
			disp_pkt_inv_b_r   <= dec_55_inv_r || dec_56_inv_r || dec_57_inv_r;
			disp_pkt_invalid_r <= disp_pkt_inv_f_r || disp_pkt_inv_a_r || disp_pkt_inv_b_r;
		end
	end
	/* The verdict of a payload dword taken at T is in disp_pkt_invalid_r at T + 5
	 * (pay_we_r, pkt_dw, dec_*_inv_r, disp_pkt_inv_*_r, disp_pkt_invalid_r): hold the
	 * verdict and the enqueue back until it has settled. */
	reg [3:0] disp_settle_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			disp_settle_r <= 4'd0;
		else if (disp_pkt_clr || disp_pay_we)
			disp_settle_r <= 4'b1111;
		else
			disp_settle_r <= {1'b0, disp_settle_r[3:1]};
	end
	wire disp_settled = !disp_settle_r[0];
`else
	reg disp_pkt_invalid_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			disp_pkt_invalid_r <= 1'b0;
		else
			disp_pkt_invalid_r <= disp_pkt_invalid_comb;
	end
	wire disp_settled = 1'b1;
`endif
	assign disp_pkt_invalid = disp_pkt_invalid_r && disp_settled;

	/* ------------------------------------------------ Three DSQ Queues (depth 8) */
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg enq_is_pri_r, enq_is_cur_r, enq_is_ctl_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			enq_is_pri_r <= 1'b0;
			enq_is_cur_r <= 1'b0;
			enq_is_ctl_r <= 1'b1;
		end else begin
			enq_is_pri_r <= (dec_op == OP_FLIP) && !dec_f_cur;
			enq_is_cur_r <= (HAS_CURSOR != 0) && ((dec_op == OP_DISP_SET_CURSOR) || ((dec_op == OP_FLIP) && dec_f_cur));
			enq_is_ctl_r <= !((dec_op == OP_FLIP) && !dec_f_cur) &&
				!((HAS_CURSOR != 0) && ((dec_op == OP_DISP_SET_CURSOR) || ((dec_op == OP_FLIP) && dec_f_cur)));
		end
	end
	wire enq_is_pri = enq_is_pri_r;
	wire enq_is_cur = enq_is_cur_r;
	wire enq_is_ctl = enq_is_ctl_r;
`else
	wire enq_is_pri = (dec_op == OP_FLIP) && !dec_f_cur;
	wire enq_is_cur = (HAS_CURSOR != 0) && ((dec_op == OP_DISP_SET_CURSOR) || ((dec_op == OP_FLIP) && dec_f_cur));
	wire enq_is_ctl = !enq_is_pri && !enq_is_cur;
`endif

	reg [2:0]  cq_head, cq_tail;
	reg [3:0]  cq_count;
	reg        cq_has_space_r;
	reg [2:0]  pq_head, pq_tail;
	reg [3:0]  pq_count;
	reg        pq_has_space_r;
	reg [2:0]  rq_head, rq_tail;
	reg [3:0]  rq_count;
	reg        rq_has_space_r;
	(* ram_style = "distributed" *) reg [207:0] rq_ram [0:7];

`ifdef SYNTH_KINTEX_ULTRASCALE
	/* Narrowed KU DSQ RAMs: drop address bits >= ADDR_W, aligned LSBs, and constant header bits. */
	localparam integer CQ_ARG0_W = (HAS_I2C != 0) ? 25 : 22;
	localparam integer CQ_PA0_O  = 15;
	localparam integer CQ_CPA_O  = CQ_PA0_O + ADDR_W;
	localparam integer CQ_CV_O   = CQ_CPA_O + ADDR_W;
	localparam integer CQ_A0_O   = CQ_CV_O + 56;
	localparam integer CQ_DID_O  = CQ_A0_O + CQ_ARG0_W;
	localparam integer CQ_W_KU   = CQ_DID_O + 3;

	localparam integer PQ_BASE_W = ADDR_W - 6;
	localparam integer PQ_RCPA_W = ADDR_W - 3;
	localparam integer PQ_BASE_O = 7;
	localparam integer PQ_STR_O  = PQ_BASE_O + PQ_BASE_W;
	localparam integer PQ_FMT_O  = PQ_STR_O + 26;
	localparam integer PQ_DCF_O  = PQ_FMT_O + 8;
	localparam integer PQ_FF_O   = PQ_DCF_O + 2;
	localparam integer PQ_VAL_O  = PQ_FF_O + 6;
	localparam integer PQ_RCPA_O = PQ_VAL_O + 31;
	localparam integer PQ_EP_O   = PQ_RCPA_O + PQ_RCPA_W;
	localparam integer PQ_DID_O  = PQ_EP_O + 32;
	localparam integer PQ_W_KU   = PQ_DID_O + 3;

	(* ram_style = "distributed" *) reg [CQ_W_KU-1:0] cq_ram [0:DSQ_HI];
	(* ram_style = "distributed" *) reg [PQ_W_KU-1:0] pq_ram [0:DSQ_HI];

	initial begin : g_dsq_ram_init
		integer qi;
		for (qi = 0; qi <= DSQ_HI; qi = qi + 1) begin
			cq_ram[qi] = {CQ_W_KU{1'b0}};
			pq_ram[qi] = {PQ_W_KU{1'b0}};
		end
		for (qi = 0; qi < 8; qi = qi + 1)
			rq_ram[qi] = 208'd0;
	end

	wire [CQ_W_KU-1:0] cq_head_entry = cq_ram[cq_head];
	wire [7:0]   cq_op_h       = {5'b01010, cq_head_entry[2:0]};
	wire [6:0]   cq_gseq_h     = cq_head_entry[9:3];
	wire [15:0]  cq_hflags_h   = {6'd0, cq_head_entry[14:13], 5'd0, cq_head_entry[12:10]};
	wire [63:0]  cq_pa0_h      = {{(64-ADDR_W){1'b0}}, cq_head_entry[CQ_PA0_O +: ADDR_W]};
	wire [63:0]  cq_comp_pa_h  = {{(64-ADDR_W){1'b0}}, cq_head_entry[CQ_CPA_O +: ADDR_W]};
	wire [63:0]  cq_comp_v_h   = {8'd0, cq_head_entry[CQ_CV_O +: 56]};
	wire [31:0]  cq_arg0_h     = {{(32-CQ_ARG0_W){1'b0}}, cq_head_entry[CQ_A0_O +: CQ_ARG0_W]};
	wire [31:0]  cq_arg1_h;
	wire [2:0]   cq_did_h      = cq_head_entry[CQ_DID_O +: 3];

	wire [PQ_W_KU-1:0] pq_head_entry = pq_ram[pq_head];
	wire [6:0]   pq_gseq_h     = pq_head_entry[6:0];
	wire [63:0]  pq_base_h     = {{(64-ADDR_W){1'b0}}, pq_head_entry[PQ_BASE_O +: PQ_BASE_W], 6'd0};
	wire [31:0]  pq_stride_h   = {pq_head_entry[PQ_STR_O +: 26], 6'd0};
	wire [7:0]   pq_fmt8_h     = pq_head_entry[PQ_FMT_O +: 8];
	wire [1:0]   pq_dcfmt_h    = pq_head_entry[PQ_DCF_O +: 2];
	wire [5:0]   pq_fflags_h   = pq_head_entry[PQ_FF_O +: 6];
	wire [30:0]  pq_val_h      = pq_head_entry[PQ_VAL_O +: 31];
	wire [63:0]  pq_rec_pa_h   = {{(64-ADDR_W){1'b0}}, pq_head_entry[PQ_RCPA_O +: PQ_RCPA_W], 3'd0};
	wire [31:0]  pq_epoch_h    = pq_head_entry[PQ_EP_O +: 32];
	wire [2:0]   pq_did_h      = pq_head_entry[PQ_DID_O +: 3];
`else
	(* ram_style = "distributed" *) reg [289:0] cq_ram [0:DSQ_HI];
	(* ram_style = "distributed" *) reg [248:0] pq_ram [0:DSQ_HI];

	initial begin : g_dsq_ram_init
		integer qi;
		for (qi = 0; qi <= DSQ_HI; qi = qi + 1) begin
			cq_ram[qi] = 290'd0;
			pq_ram[qi] = 249'd0;
		end
		for (qi = 0; qi < 8; qi = qi + 1)
			rq_ram[qi] = 208'd0;
	end

	wire [289:0] cq_head_entry = cq_ram[cq_head];
	wire [7:0]   cq_op_h       = cq_head_entry[7:0];
	wire [6:0]   cq_gseq_h     = cq_head_entry[14:8];
	wire [15:0]  cq_hflags_h   = cq_head_entry[30:15];
	wire [63:0]  cq_pa0_h      = cq_head_entry[94:31];
	wire [63:0]  cq_comp_pa_h  = cq_head_entry[158:95];
	wire [63:0]  cq_comp_v_h   = cq_head_entry[222:159];
	wire [31:0]  cq_arg0_h     = cq_head_entry[254:223];
	wire [31:0]  cq_arg1_h     = cq_head_entry[286:255];
	wire [2:0]   cq_did_h      = cq_head_entry[289:287];

	wire [248:0] pq_head_entry = pq_ram[pq_head];
	wire [6:0]   pq_gseq_h     = pq_head_entry[6:0];
	wire [63:0]  pq_base_h     = pq_head_entry[70:7];
	wire [31:0]  pq_stride_h   = pq_head_entry[102:71];
	wire [7:0]   pq_fmt8_h     = pq_head_entry[110:103];
	wire [1:0]   pq_dcfmt_h    = pq_head_entry[112:111];
	wire [5:0]   pq_fflags_h   = pq_head_entry[118:113];
	wire [30:0]  pq_val_h      = pq_head_entry[149:119];
	wire [63:0]  pq_rec_pa_h   = pq_head_entry[213:150];
	wire [31:0]  pq_epoch_h    = pq_head_entry[245:214];
	wire [2:0]   pq_did_h      = pq_head_entry[248:246];
`endif

	wire [207:0] rq_head_entry = rq_ram[rq_head];
	wire         rq_is_set_h   = rq_head_entry[0];
	wire [6:0]   rq_gseq_h     = rq_head_entry[7:1];
	wire [63:0]  rq_base_h     = rq_head_entry[71:8];
	wire [5:0]   rq_fflags_h   = rq_head_entry[77:72];
	wire [30:0]  rq_val_h      = rq_head_entry[108:78];
	wire [63:0]  rq_rec_pa_h   = rq_head_entry[172:109];
	wire [31:0]  rq_epoch_h    = rq_head_entry[204:173];
	wire [2:0]   rq_did_h      = rq_head_entry[207:205];

	reg [6:0] enq_seq;
	/* Registered queue-space flags for the enqueue ready and wait outputs. */
	wire enq_space_ok = (HAS_CURSOR != 0) ?
		(enq_is_ctl ? cq_has_space_r : (enq_is_pri ? pq_has_space_r : rq_has_space_r)) :
		(enq_is_ctl ? cq_has_space_r : pq_has_space_r);
	wire do_enq = disp_enq_valid && disp_enq_ready;
	assign disp_enq_ready = disp_settled && !disp_reset_wait && enq_space_ok;
	assign disp_wait = disp_enq_valid && !(disp_settled && !disp_reset_wait && enq_space_ok);

	/* ------------------------------------------------ Live Display & Event State (per DC) */
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	reg [2:0]  cur_disp_id;
	reg [2:0]  ctrl_act_did, pri_dc_did, cur_dc_did;
	reg        prot_chk_is_cur;
	wire [2:0] cq_did_eff   = (NUM_DC <= 1) ? 3'd0 : cq_did_h;
	wire [2:0] pq_did_eff   = (NUM_DC <= 1) ? 3'd0 : pq_did_h;
	wire [2:0] rq_did_eff   = (NUM_DC <= 1) ? 3'd0 : rq_did_h;
	wire [2:0] cur_did_eff  = (NUM_DC <= 1) ? 3'd0 : cur_disp_id;
	wire [2:0] ctrl_did_eff = (NUM_DC <= 1) ? 3'd0 : ctrl_act_did;
	wire [2:0] pri_did_eff  = (NUM_DC <= 1) ? 3'd0 : pri_dc_did;
	wire [2:0] curp_did_eff = (NUM_DC <= 1) ? 3'd0 : cur_dc_did;

	reg [NUM_DC-1:0] boot_disp_active_q;
	reg [NUM_DC-1:0] r_enable, r_test, mode_valid, has_image, has_cursor_image, cursor_visible;
	reg [NUM_DC-1:0] underflow_sticky, flip_rec_wr_err, blank_clr_pend;
	reg [7:0]  active_scanout_fmt   [0:NUM_DC-1];
	reg [1:0]  active_dc_fmt        [0:NUM_DC-1];
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg [ADDR_W-7:0] active_fb_base [0:NUM_DC-1];
	reg [25:0] active_fb_stride     [0:NUM_DC-1];
`else
	reg [63:0] active_fb_base       [0:NUM_DC-1];
	reg [31:0] active_fb_stride     [0:NUM_DC-1];
`endif
	reg [63:0] active_cursor_base   [0:NUM_DC-1];
	reg [31:0] active_cursor_pos    [0:NUM_DC-1];
	reg [31:0] last_flip_cookie_pri [0:NUM_DC-1];
	reg [31:0] last_flip_cookie_cur [0:NUM_DC-1];

	/* The mode in use per DC; FIXED_VGA has only its one mode (gated by mode_valid where read). */
	reg [31:0] act_pclk_khz_q    [0:NUM_DC-1];
	reg [31:0] act_mode_flags_q  [0:NUM_DC-1];
	reg [31:0] act_mode_id_q     [0:NUM_DC-1];
	reg [15:0] act_hactive_q     [0:NUM_DC-1];
	reg [15:0] act_hsync_start_q [0:NUM_DC-1];
	reg [15:0] act_hsync_end_q   [0:NUM_DC-1];
	reg [15:0] act_htotal_q      [0:NUM_DC-1];
	reg [15:0] act_vactive_q     [0:NUM_DC-1];
	reg [15:0] act_vsync_start_q [0:NUM_DC-1];
	reg [15:0] act_vsync_end_q   [0:NUM_DC-1];
	reg [15:0] act_vtotal_q      [0:NUM_DC-1];

	reg        ctrl_busy, ctrl_i2c_started;
	reg [7:0]  ctrl_act_op;
	reg [6:0]  ctrl_act_gseq;
	reg [15:0] ctrl_act_hflags;
	reg [63:0] ctrl_act_pa0, ctrl_act_comp_pa, ctrl_act_comp_v;
	reg [31:0] ctrl_act_arg0, ctrl_act_arg1;

	reg        pri_dc_busy, pri_dc_imm, pri_rec_due, pri_rec_en_q, pri_rec_irq_q, pri_rec_cancel_q;
	reg [6:0]  pri_dc_gseq;
	reg [63:0] pri_dc_base, pri_dc_rec_pa;
	reg [31:0] pri_dc_stride, pri_rec_fc_q, pri_rec_ts_lo_q, pri_rec_ts_hi_q;
	reg [7:0]  pri_dc_fmt8;
	reg [1:0]  pri_dc_dcfmt;
	reg [30:0] pri_dc_val;

	reg        cur_dc_busy, cur_dc_imm, cur_dc_internal, cur_rec_due, cur_rec_en_q, cur_rec_irq_q, cur_rec_cancel_q;
	reg [6:0]  cur_dc_gseq;
	reg [63:0] cur_dc_base, cur_dc_rec_pa;
	reg [31:0] cur_rec_fc_q, cur_rec_ts_lo_q, cur_rec_ts_hi_q;
	reg [30:0] cur_dc_val;

	reg [NUM_DC-1:0] ev_ring_en, ev_irq_en, ev_ring_dma_err;
	reg [3:0]  ev_enable_mask [0:NUM_DC-1];
	reg [ADDR_W-1:0] ev_ring_pa [0:NUM_DC-1];
	reg [15:0] ev_cap_mask [0:NUM_DC-1];
	reg [15:0] ev_wptr     [0:NUM_DC-1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	reg [63:0] ev_seq_next [0:NUM_DC-1];
`endif
	reg [63:0] last_event_seq [0:NUM_DC-1];
	reg [NUM_DC-1:0] ev_seq_lo_all1_r;
	wire [NUM_DC-1:0] ev_seq_lo_all1;
	reg [NUM_DC-1:0] ev_pend_vsync, ev_pend_hotplug, ev_pend_underflow, ev_pend_err;
	reg [NUM_DC-1:0] ev_latch_hotplug, ev_pend_dc_err_chk;
	reg [31:0] ev_vs_fc    [0:NUM_DC-1];
	reg [31:0] ev_vs_ts_lo [0:NUM_DC-1];
	reg [31:0] ev_vs_ts_hi [0:NUM_DC-1];
	reg [31:0] ev_hp_fc    [0:NUM_DC-1];
	reg [31:0] ev_hp_ts_lo [0:NUM_DC-1];
	reg [31:0] ev_hp_ts_hi [0:NUM_DC-1];
	reg [31:0] ev_uf_fc    [0:NUM_DC-1];
	reg [31:0] ev_uf_ts_lo [0:NUM_DC-1];
	reg [31:0] ev_uf_ts_hi [0:NUM_DC-1];
	reg [31:0] ev_er_fc    [0:NUM_DC-1];
	reg [31:0] ev_er_ts_lo [0:NUM_DC-1];
	reg [31:0] ev_er_ts_hi [0:NUM_DC-1];
`ifdef SYNTH_KINTEX_ULTRASCALE
	localparam integer ERR_CODE_W = 3;
	reg [2:0]  ev_er_payload [0:NUM_DC-1];
	reg [NUM_DC-1:0] qstate_snap_conn;
	reg [NUM_DC-1:0] pending_err_ev;
	reg [2:0]  pending_err_code [0:NUM_DC-1];
`else
	localparam integer ERR_CODE_W = 32;
	reg [31:0] ev_er_payload [0:NUM_DC-1];
	reg [NUM_DC-1:0] qstate_snap_conn;
	reg [NUM_DC-1:0] pending_err_ev;
	reg [31:0] pending_err_code [0:NUM_DC-1];
`endif
	localparam [ERR_CODE_W-1:0] DISP_ERR_NONE      = 0;
	localparam [ERR_CODE_W-1:0] DISP_ERR_SCANOUT   = 1;
	localparam [ERR_CODE_W-1:0] DISP_ERR_FLIP_REC  = 2;
	localparam [ERR_CODE_W-1:0] DISP_ERR_COMP_WR   = 3;
	localparam [ERR_CODE_W-1:0] DISP_ERR_OUT_WR    = 4;
	localparam [ERR_CODE_W-1:0] DISP_ERR_PROT_SCAN = 5;

	/* Flattened per-DC vectors for @(*) combinational selector (avoids iverilog @* array warnings) */
	wire [NUM_DC*8-1:0]      active_scanout_fmt_p;
	wire [NUM_DC*2-1:0]      active_dc_fmt_p;
	wire [NUM_DC*64-1:0]     active_fb_base_p, active_cursor_base_p;
	wire [NUM_DC*32-1:0]     active_fb_stride_p, active_cursor_pos_p;
	wire [NUM_DC*32-1:0]     last_flip_cookie_pri_p, last_flip_cookie_cur_p;
	wire [NUM_DC*32-1:0]     act_pclk_khz_q_p, act_mode_flags_q_p, act_mode_id_q_p;
	wire [NUM_DC*16-1:0]     act_hactive_q_p, act_hsync_start_q_p, act_hsync_end_q_p, act_htotal_q_p;
	wire [NUM_DC*16-1:0]     act_vactive_q_p, act_vsync_start_q_p, act_vsync_end_q_p, act_vtotal_q_p;
	wire [NUM_DC*4-1:0]      ev_enable_mask_p;
	wire [NUM_DC*ADDR_W-1:0] ev_ring_pa_p;
	wire [NUM_DC*16-1:0]     ev_cap_mask_p, ev_wptr_p;
`ifndef SYNTH_KINTEX_ULTRASCALE
	wire [NUM_DC*64-1:0]     ev_seq_next_p;
`endif
	wire [NUM_DC*64-1:0]     last_event_seq_p;
	wire [NUM_DC*32-1:0]     ev_vs_fc_p, ev_vs_ts_lo_p, ev_vs_ts_hi_p;
	wire [NUM_DC*32-1:0]     ev_hp_fc_p, ev_hp_ts_lo_p, ev_hp_ts_hi_p;
	wire [NUM_DC*32-1:0]     ev_uf_fc_p, ev_uf_ts_lo_p, ev_uf_ts_hi_p;
	wire [NUM_DC*32-1:0]     ev_er_fc_p, ev_er_ts_lo_p, ev_er_ts_hi_p, ev_er_payload_p;
	genvar gpk;
	generate
		for (gpk = 0; gpk < NUM_DC; gpk = gpk + 1) begin : g_dc_pack
			assign active_scanout_fmt_p[gpk*8 +: 8]       = active_scanout_fmt[gpk];
			assign active_dc_fmt_p[gpk*2 +: 2]            = active_dc_fmt[gpk];
`ifdef SYNTH_KINTEX_ULTRASCALE
			assign active_fb_base_p[gpk*64 +: 64]         = {{(64-ADDR_W){1'b0}}, active_fb_base[gpk], 6'd0};
			assign active_fb_stride_p[gpk*32 +: 32]       = {active_fb_stride[gpk], 6'd0};
`else
			assign active_fb_base_p[gpk*64 +: 64]         = active_fb_base[gpk];
			assign active_fb_stride_p[gpk*32 +: 32]       = active_fb_stride[gpk];
`endif
			assign active_cursor_base_p[gpk*64 +: 64]     = active_cursor_base[gpk];
			assign active_cursor_pos_p[gpk*32 +: 32]      = active_cursor_pos[gpk];
			assign last_flip_cookie_pri_p[gpk*32 +: 32]   = last_flip_cookie_pri[gpk];
			assign last_flip_cookie_cur_p[gpk*32 +: 32]   = last_flip_cookie_cur[gpk];
			assign act_pclk_khz_q_p[gpk*32 +: 32]         = act_pclk_khz_q[gpk];
			assign act_mode_flags_q_p[gpk*32 +: 32]       = act_mode_flags_q[gpk];
			assign act_mode_id_q_p[gpk*32 +: 32]          = act_mode_id_q[gpk];
			assign act_hactive_q_p[gpk*16 +: 16]          = act_hactive_q[gpk];
			assign act_hsync_start_q_p[gpk*16 +: 16]      = act_hsync_start_q[gpk];
			assign act_hsync_end_q_p[gpk*16 +: 16]        = act_hsync_end_q[gpk];
			assign act_htotal_q_p[gpk*16 +: 16]           = act_htotal_q[gpk];
			assign act_vactive_q_p[gpk*16 +: 16]          = act_vactive_q[gpk];
			assign act_vsync_start_q_p[gpk*16 +: 16]      = act_vsync_start_q[gpk];
			assign act_vsync_end_q_p[gpk*16 +: 16]        = act_vsync_end_q[gpk];
			assign act_vtotal_q_p[gpk*16 +: 16]           = act_vtotal_q[gpk];
			assign ev_enable_mask_p[gpk*4 +: 4]           = ev_enable_mask[gpk];
			assign ev_ring_pa_p[gpk*ADDR_W +: ADDR_W]     = ev_ring_pa[gpk];
			assign ev_cap_mask_p[gpk*16 +: 16]            = ev_cap_mask[gpk];
			assign ev_wptr_p[gpk*16 +: 16]                = ev_wptr[gpk];
`ifndef SYNTH_KINTEX_ULTRASCALE
			assign ev_seq_next_p[gpk*64 +: 64]            = ev_seq_next[gpk];
`endif
			assign ev_seq_lo_all1[gpk]                    = ev_seq_lo_all1_r[gpk];
			assign last_event_seq_p[gpk*64 +: 64]         = last_event_seq[gpk];
			assign ev_vs_fc_p[gpk*32 +: 32]               = ev_vs_fc[gpk];
			assign ev_vs_ts_lo_p[gpk*32 +: 32]            = ev_vs_ts_lo[gpk];
			assign ev_vs_ts_hi_p[gpk*32 +: 32]            = ev_vs_ts_hi[gpk];
			assign ev_hp_fc_p[gpk*32 +: 32]               = ev_hp_fc[gpk];
			assign ev_hp_ts_lo_p[gpk*32 +: 32]            = ev_hp_ts_lo[gpk];
			assign ev_hp_ts_hi_p[gpk*32 +: 32]            = ev_hp_ts_hi[gpk];
			assign ev_uf_fc_p[gpk*32 +: 32]               = ev_uf_fc[gpk];
			assign ev_uf_ts_lo_p[gpk*32 +: 32]            = ev_uf_ts_lo[gpk];
			assign ev_uf_ts_hi_p[gpk*32 +: 32]            = ev_uf_ts_hi[gpk];
			assign ev_er_fc_p[gpk*32 +: 32]               = ev_er_fc[gpk];
			assign ev_er_ts_lo_p[gpk*32 +: 32]            = ev_er_ts_lo[gpk];
			assign ev_er_ts_hi_p[gpk*32 +: 32]            = ev_er_ts_hi[gpk];
`ifdef SYNTH_KINTEX_ULTRASCALE
			assign ev_er_payload_p[gpk*32 +: 32]          = {29'd0, ev_er_payload[gpk]};
`else
			assign ev_er_payload_p[gpk*32 +: 32]          = ev_er_payload[gpk];
`endif
		end
	endgenerate

	/* Combinational per-DC selectors (constant-fold to index 0 when NUM_DC == 1) */
	integer di_c;
	reg        cur_r_enable, cur_r_test, cur_mode_valid, cur_has_image, cur_has_cursor_image, cur_cursor_visible;
	reg        cur_underflow_sticky, cur_flip_rec_wr_err;
	reg [7:0]  cur_active_scanout_fmt;
	reg [1:0]  cur_active_dc_fmt;
	reg [63:0] cur_active_fb_base, cur_active_cursor_base;
	reg [31:0] cur_active_fb_stride, cur_active_cursor_pos, cur_last_flip_cookie_pri, cur_last_flip_cookie_cur;
	reg [31:0] cur_act_pclk_khz_q, cur_act_mode_flags_q, cur_act_mode_id_q;
	reg [15:0] cur_act_hactive_q, cur_act_hsync_start_q, cur_act_hsync_end_q, cur_act_htotal_q;
	reg [15:0] cur_act_vactive_q, cur_act_vsync_start_q, cur_act_vsync_end_q, cur_act_vtotal_q;
	reg        cur_ev_ring_en, cur_ev_irq_en, cur_ev_ring_dma_err;
	reg [ADDR_W-1:0] cur_ev_ring_pa;
	reg [15:0] cur_ev_cap_mask, cur_ev_wptr;
`ifdef SYNTH_KINTEX_ULTRASCALE
	/* ev_seq_lo_all1 declared above */
	wire [63:0] cur_ev_seq_next;
	reg  [63:0] cur_last_event_seq;
`else
	reg [63:0] cur_ev_seq_next, cur_last_event_seq;
`endif
	reg        cur_ev_latch_hotplug, cur_ev_pend_dc_err_chk;
	reg        cur_dc_idle, pri_taken, pri_taken_cancel, curp_taken, curp_taken_cancel;
	reg [31:0] cur_d_rdata, cur_frame_count, pri_frame_count, curp_frame_count, pq_frame_count, rq_frame_count;
	reg        rq_r_enable;
	reg        any_evchk, any_evwr, any_blank_clr;
	reg [2:0]  evchk_did, evwr_did, blank_clr_did;
	reg [2:0]  evwr_kind;
	reg [31:0] evwr_fc, evwr_ts_lo, evwr_ts_hi, evwr_payload;

	always @(*) begin
		cur_r_enable             = r_enable[0];
		cur_r_test               = r_test[0];
		cur_mode_valid           = mode_valid[0];
		cur_has_image            = has_image[0];
		cur_has_cursor_image     = has_cursor_image[0];
		cur_cursor_visible       = cursor_visible[0];
		cur_underflow_sticky     = underflow_sticky[0];
		cur_flip_rec_wr_err      = flip_rec_wr_err[0];
		cur_active_scanout_fmt   = active_scanout_fmt_p[7:0];
		cur_active_dc_fmt        = active_dc_fmt_p[1:0];
		cur_active_fb_base       = active_fb_base_p[63:0];
		cur_active_fb_stride     = active_fb_stride_p[31:0];
		cur_active_cursor_base   = active_cursor_base_p[63:0];
		cur_active_cursor_pos    = active_cursor_pos_p[31:0];
		cur_last_flip_cookie_pri = last_flip_cookie_pri_p[31:0];
		cur_last_flip_cookie_cur = last_flip_cookie_cur_p[31:0];
		cur_act_pclk_khz_q       = act_pclk_khz_q_p[31:0];
		cur_act_mode_flags_q     = act_mode_flags_q_p[31:0];
		cur_act_mode_id_q        = act_mode_id_q_p[31:0];
		cur_act_hactive_q        = act_hactive_q_p[15:0];
		cur_act_hsync_start_q    = act_hsync_start_q_p[15:0];
		cur_act_hsync_end_q      = act_hsync_end_q_p[15:0];
		cur_act_htotal_q         = act_htotal_q_p[15:0];
		cur_act_vactive_q        = act_vactive_q_p[15:0];
		cur_act_vsync_start_q    = act_vsync_start_q_p[15:0];
		cur_act_vsync_end_q      = act_vsync_end_q_p[15:0];
		cur_act_vtotal_q         = act_vtotal_q_p[15:0];
		cur_ev_ring_en           = ev_ring_en[0];
		cur_ev_irq_en            = ev_irq_en[0];
		cur_ev_ring_dma_err      = ev_ring_dma_err[0];
		cur_ev_ring_pa           = ev_ring_pa_p[ADDR_W-1:0];
		cur_ev_cap_mask          = ev_cap_mask_p[15:0];
		cur_ev_wptr              = ev_wptr_p[15:0];
`ifndef SYNTH_KINTEX_ULTRASCALE
		cur_ev_seq_next          = ev_seq_next_p[63:0];
`endif
		cur_last_event_seq       = last_event_seq_p[63:0];
		cur_ev_latch_hotplug     = ev_latch_hotplug[0];
		cur_ev_pend_dc_err_chk   = ev_pend_dc_err_chk[0];
		cur_d_rdata              = d_rdata[31:0];
		cur_dc_idle              = dc_idle[0];
		cur_frame_count          = frame_count[31:0];
		pri_frame_count          = frame_count[31:0];
		curp_frame_count         = frame_count[31:0];
		pq_frame_count           = frame_count[31:0];
		rq_frame_count           = frame_count[31:0];
		pri_taken                = taken[0];
		pri_taken_cancel         = taken_cancel[0];
		curp_taken               = taken[1];
		curp_taken_cancel        = taken_cancel[1];
		rq_r_enable              = r_enable[0];
		any_evchk                = 1'b0;
		evchk_did                = 3'd0;
		any_evwr                 = 1'b0;
		evwr_did                 = 3'd0;
		evwr_kind                = 3'd0;
		evwr_fc                  = 32'd0;
		evwr_ts_lo               = 32'd0;
		evwr_ts_hi               = 32'd0;
		evwr_payload             = 32'd0;
		any_blank_clr            = 1'b0;
		blank_clr_did            = 3'd0;

		for (di_c = NUM_DC - 1; di_c >= 0; di_c = di_c - 1) begin
			if ({29'd0, cur_did_eff} == di_c) begin
				cur_r_enable             = r_enable[di_c];
				cur_r_test               = r_test[di_c];
				cur_mode_valid           = mode_valid[di_c];
				cur_has_image            = has_image[di_c];
				cur_has_cursor_image     = has_cursor_image[di_c];
				cur_cursor_visible       = cursor_visible[di_c];
				cur_underflow_sticky     = underflow_sticky[di_c];
				cur_flip_rec_wr_err      = flip_rec_wr_err[di_c];
				cur_active_scanout_fmt   = active_scanout_fmt_p[di_c*8 +: 8];
				cur_active_dc_fmt        = active_dc_fmt_p[di_c*2 +: 2];
				cur_active_fb_base       = active_fb_base_p[di_c*64 +: 64];
				cur_active_fb_stride     = active_fb_stride_p[di_c*32 +: 32];
				cur_active_cursor_base   = active_cursor_base_p[di_c*64 +: 64];
				cur_active_cursor_pos    = active_cursor_pos_p[di_c*32 +: 32];
				cur_last_flip_cookie_pri = last_flip_cookie_pri_p[di_c*32 +: 32];
				cur_last_flip_cookie_cur = last_flip_cookie_cur_p[di_c*32 +: 32];
				cur_act_pclk_khz_q       = act_pclk_khz_q_p[di_c*32 +: 32];
				cur_act_mode_flags_q     = act_mode_flags_q_p[di_c*32 +: 32];
				cur_act_mode_id_q        = act_mode_id_q_p[di_c*32 +: 32];
				cur_act_hactive_q        = act_hactive_q_p[di_c*16 +: 16];
				cur_act_hsync_start_q    = act_hsync_start_q_p[di_c*16 +: 16];
				cur_act_hsync_end_q      = act_hsync_end_q_p[di_c*16 +: 16];
				cur_act_htotal_q         = act_htotal_q_p[di_c*16 +: 16];
				cur_act_vactive_q        = act_vactive_q_p[di_c*16 +: 16];
				cur_act_vsync_start_q    = act_vsync_start_q_p[di_c*16 +: 16];
				cur_act_vsync_end_q      = act_vsync_end_q_p[di_c*16 +: 16];
				cur_act_vtotal_q         = act_vtotal_q_p[di_c*16 +: 16];
				cur_ev_ring_en           = ev_ring_en[di_c];
				cur_ev_irq_en            = ev_irq_en[di_c];
				cur_ev_ring_dma_err      = ev_ring_dma_err[di_c];
				cur_ev_ring_pa           = ev_ring_pa_p[di_c*ADDR_W +: ADDR_W];
				cur_ev_cap_mask          = ev_cap_mask_p[di_c*16 +: 16];
				cur_ev_wptr              = ev_wptr_p[di_c*16 +: 16];
`ifndef SYNTH_KINTEX_ULTRASCALE
				cur_ev_seq_next          = ev_seq_next_p[di_c*64 +: 64];
`endif
				cur_last_event_seq       = last_event_seq_p[di_c*64 +: 64];
				cur_ev_latch_hotplug     = ev_latch_hotplug[di_c];
				cur_ev_pend_dc_err_chk   = ev_pend_dc_err_chk[di_c];
				cur_d_rdata              = d_rdata[di_c*32 +: 32];
				cur_dc_idle              = dc_idle[di_c];
				cur_frame_count          = frame_count[di_c*32 +: 32];
			end
			if ({29'd0, pri_did_eff} == di_c) begin
				pri_frame_count  = frame_count[di_c*32 +: 32];
				pri_taken        = taken[di_c*2];
				pri_taken_cancel = taken_cancel[di_c*2];
			end
			if ({29'd0, curp_did_eff} == di_c) begin
				curp_frame_count  = frame_count[di_c*32 +: 32];
				curp_taken        = taken[di_c*2 + 1];
				curp_taken_cancel = taken_cancel[di_c*2 + 1];
			end
			if ({29'd0, pq_did_eff} == di_c)
				pq_frame_count = frame_count[di_c*32 +: 32];
			if ({29'd0, rq_did_eff} == di_c) begin
				rq_frame_count = frame_count[di_c*32 +: 32];
				rq_r_enable    = r_enable[di_c];
			end
			if (ev_pend_dc_err_chk[di_c] || ev_latch_hotplug[di_c]) begin
				any_evchk = 1'b1;
				evchk_did = di_c[2:0];
			end
			if (ev_ring_en[di_c] && (
				(ev_pend_err[di_c] && ev_enable_mask_p[di_c*4 + 3]) ||
				(ev_pend_hotplug[di_c] && ev_enable_mask_p[di_c*4 + 1]) ||
				(ev_pend_underflow[di_c] && ev_enable_mask_p[di_c*4 + 2]) ||
				(ev_pend_vsync[di_c] && ev_enable_mask_p[di_c*4 + 0]))) begin
				any_evwr = 1'b1;
				evwr_did = di_c[2:0];
				if (ev_pend_err[di_c] && ev_enable_mask_p[di_c*4 + 3]) begin
					evwr_kind    = 3'd4;
					evwr_fc      = ev_er_fc_p[di_c*32 +: 32];
					evwr_ts_lo   = ev_er_ts_lo_p[di_c*32 +: 32];
					evwr_ts_hi   = ev_er_ts_hi_p[di_c*32 +: 32];
					evwr_payload = ev_er_payload_p[di_c*32 +: 32];
				end else if (ev_pend_hotplug[di_c] && ev_enable_mask_p[di_c*4 + 1]) begin
					evwr_kind    = 3'd2;
					evwr_fc      = ev_hp_fc_p[di_c*32 +: 32];
					evwr_ts_lo   = ev_hp_ts_lo_p[di_c*32 +: 32];
					evwr_ts_hi   = ev_hp_ts_hi_p[di_c*32 +: 32];
					evwr_payload = {31'd0, qstate_snap_conn[di_c]};
				end else if (ev_pend_underflow[di_c] && ev_enable_mask_p[di_c*4 + 2]) begin
					evwr_kind    = 3'd3;
					evwr_fc      = ev_uf_fc_p[di_c*32 +: 32];
					evwr_ts_lo   = ev_uf_ts_lo_p[di_c*32 +: 32];
					evwr_ts_hi   = ev_uf_ts_hi_p[di_c*32 +: 32];
					evwr_payload = 32'd0;
				end else begin
					evwr_kind    = 3'd1;
					evwr_fc      = ev_vs_fc_p[di_c*32 +: 32];
					evwr_ts_lo   = ev_vs_ts_lo_p[di_c*32 +: 32];
					evwr_ts_hi   = ev_vs_ts_hi_p[di_c*32 +: 32];
					evwr_payload = 32'd0;
				end
			end
			if (blank_clr_pend[di_c]) begin
				any_blank_clr = 1'b1;
				blank_clr_did = di_c[2:0];
			end
		end
	end

	wire [31:0] act_pclk_khz    = (FIXED_VGA != 0) ? VGA_PCLK_KHZ : cur_act_pclk_khz_q;
	wire [31:0] act_mode_flags  = (FIXED_VGA != 0) ? 32'd0        : cur_act_mode_flags_q;
	wire [31:0] act_mode_id     = (FIXED_VGA != 0) ? 32'd0        : cur_act_mode_id_q;
	wire [15:0] act_hactive     = (FIXED_VGA != 0) ? 16'd640      : cur_act_hactive_q;
	wire [15:0] act_hsync_start = (FIXED_VGA != 0) ? 16'd656      : cur_act_hsync_start_q;
	wire [15:0] act_hsync_end   = (FIXED_VGA != 0) ? 16'd752      : cur_act_hsync_end_q;
	wire [15:0] act_htotal      = (FIXED_VGA != 0) ? 16'd800      : cur_act_htotal_q;
	wire [15:0] act_vactive     = (FIXED_VGA != 0) ? 16'd480      : cur_act_vactive_q;
	wire [15:0] act_vsync_start = (FIXED_VGA != 0) ? 16'd490      : cur_act_vsync_start_q;
	wire [15:0] act_vsync_end   = (FIXED_VGA != 0) ? 16'd492      : cur_act_vsync_end_q;
	wire [15:0] act_vtotal      = (FIXED_VGA != 0) ? 16'd525      : cur_act_vtotal_q;

	/* WAIT_GPU_IDLE signed epoch check */
	wire [31:0] pq_epoch_diff;
	wire        pq_epoch_bo_unused;
	am_sub #(.W(32)) u_pq_epoch_sub (
		.a(done_epoch), .b(pq_epoch_h), .bi(1'b0),
		.d(pq_epoch_diff), .bo(pq_epoch_bo_unused)
	);
	wire pq_head_epoch_ok = !pq_fflags_h[4] || !pq_epoch_diff[31];

	wire [31:0] rq_epoch_diff;
	wire        rq_epoch_bo_unused;
	am_sub #(.W(32)) u_rq_epoch_sub (
		.a(done_epoch), .b(rq_epoch_h), .bi(1'b0),
		.d(rq_epoch_diff), .bo(rq_epoch_bo_unused)
	);
	wire rq_head_epoch_ok = rq_is_set_h || !rq_fflags_h[4] || !rq_epoch_diff[31];

	/* DSQ Ordering readiness checks */
	wire [6:0] cq_hg = cq_gseq_h;
	wire [6:0] pq_hg = pq_gseq_h;
	wire [6:0] rq_hg = rq_gseq_h;

	wire cq_wait_pri = (pq_count != 4'd0) && !fn_gseq_lt(cq_hg, pq_hg);
	wire cq_wait_cur = (rq_count != 4'd0) && !fn_gseq_lt(cq_hg, rq_hg);
	wire cq_wait_inflight =
		(pri_dc_busy && !fn_gseq_lt(cq_hg, pri_dc_gseq)) ||
		(pri_rec_due && !fn_gseq_lt(cq_hg, pri_dc_gseq)) ||
		(cur_dc_busy && !fn_gseq_lt(cq_hg, cur_dc_gseq)) ||
		(cur_rec_due && !fn_gseq_lt(cq_hg, cur_dc_gseq));
	wire ctrl_head_ready = (cq_count != 4'd0) && !ctrl_busy &&
		!cq_wait_pri && !cq_wait_cur && !cq_wait_inflight;

	wire pri_wait_ctl =
		(ctrl_busy && !fn_gseq_lt(pq_hg, ctrl_act_gseq)) ||
		((cq_count != 4'd0) && !fn_gseq_lt(pq_hg, cq_hg));
	wire pri_head_ready = (pq_count != 4'd0) && !pri_dc_busy && !pri_rec_due &&
		!pri_wait_ctl && pq_head_epoch_ok;

	wire cur_wait_ctl =
		(ctrl_busy && !fn_gseq_lt(rq_hg, ctrl_act_gseq)) ||
		((cq_count != 4'd0) && !fn_gseq_lt(rq_hg, cq_hg));
	wire cur_head_ready = (rq_count != 4'd0) && !cur_dc_busy && !cur_rec_due &&
		!cur_wait_ctl && rq_head_epoch_ok;
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg ctrl_head_ready_r, pri_head_ready_r, cur_head_ready_r;
	wire ctrl_head_go = ctrl_head_ready_r;
	wire pri_head_go  = pri_head_ready_r;
	wire cur_head_go  = cur_head_ready_r;
`else
	wire ctrl_head_go = ctrl_head_ready;
	wire pri_head_go  = pri_head_ready;
	wire cur_head_go  = cur_head_ready;
`endif

	/* ------------------------------------------------ Shared Arithmetic Units */
	reg  [ADDR_W-1:0] amb_add_a, amb_add_b;
	wire [ADDR_W-1:0] amb_add_s;
	wire              amb_add_co_unused;
	am_add #(.W(ADDR_W)) u_amb_add (
		.a(amb_add_a), .b(amb_add_b), .ci(1'b0), .s(amb_add_s), .co(amb_add_co_unused)
	);

	wire [31:0] ev_seq_inc_lo, ev_seq_inc_hi;
	wire        ev_seq_co_lo, ev_seq_co_hi_unused;
`ifdef SYNTH_KINTEX_ULTRASCALE
	/* Invariant: ev_seq_next[d] == last_event_seq[d] + 1. */
	wire ev_seq_co_lo_fast = ev_seq_lo_all1[cur_disp_id];
	am_add #(.W(32)) u_ev_seq_l (.a(cur_last_event_seq[31:0]),  .b(32'd0), .ci(1'b1),              .s(ev_seq_inc_lo), .co(ev_seq_co_lo));
	am_add #(.W(32)) u_ev_seq_h (.a(cur_last_event_seq[63:32]), .b(32'd0), .ci(ev_seq_co_lo_fast), .s(ev_seq_inc_hi), .co(ev_seq_co_hi_unused));
	assign cur_ev_seq_next = {ev_seq_inc_hi, ev_seq_inc_lo};
`else
	am_add #(.W(32)) u_ev_seq_l (.a(cur_ev_seq_next[31:0]),  .b(32'd0), .ci(1'b1),         .s(ev_seq_inc_lo), .co(ev_seq_co_lo));
	am_add #(.W(32)) u_ev_seq_h (.a(cur_ev_seq_next[63:32]), .b(32'd0), .ci(ev_seq_co_lo), .s(ev_seq_inc_hi), .co(ev_seq_co_hi_unused));
`endif

	wire [15:0] ev_wptr_inc;
	wire        ev_wptr_co_unused;
	am_add #(.W(16)) u_ev_wptr_add (.a(cur_ev_wptr), .b(16'd0), .ci(1'b1), .s(ev_wptr_inc), .co(ev_wptr_co_unused));

	reg [15:0] i2c_bytes_done, i2c_buf_idx;
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg        i2c_dma_last_r, i2c_dma_rd_last_r;
`endif
	wire [15:0] i2c_bytes_done_inc, i2c_buf_idx_p4, i2c_rem_bytes;
	wire        i2c_inc_co0_unused, i2c_inc_co1_unused, i2c_rem_bo_unused;
	am_add #(.W(16)) u_i2c_bd_add  (.a(i2c_bytes_done), .b(16'd0), .ci(1'b1), .s(i2c_bytes_done_inc), .co(i2c_inc_co0_unused));
	am_add #(.W(16)) u_i2c_idx_add (.a(i2c_buf_idx),    .b(16'd4), .ci(1'b0), .s(i2c_buf_idx_p4),     .co(i2c_inc_co1_unused));
	am_sub #(.W(16)) u_i2c_rem_sub (.a(i2c_bytes_done), .b(i2c_buf_idx), .bi(1'b0), .d(i2c_rem_bytes), .bo(i2c_rem_bo_unused));

	/* 64-byte scratch buffer for AMB reads/writes */
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg [511:0] lb_rdata;
	reg         lb_wbe_ev_r;
`else
	reg [511:0] lb_wdata, lb_rdata;
	reg [63:0]  lb_wbe;
`endif

	/* Mode validation subtractors (0x52 SET_MODE, reading from lb_rdata) */
	wire [31:0] md_struct_bytes = lb_rdata[31:0];
	wire [31:0] md_pclk_khz     = lb_rdata[63:32];
	wire [15:0] md_hactive      = lb_rdata[79:64];
	wire [15:0] md_hsync_start  = lb_rdata[95:80];
	wire [15:0] md_hsync_end    = lb_rdata[111:96];
	wire [15:0] md_htotal       = lb_rdata[127:112];
	wire [15:0] md_vactive      = lb_rdata[143:128];
	wire [15:0] md_vsync_start  = lb_rdata[159:144];
	wire [15:0] md_vsync_end    = lb_rdata[175:160];
	wire [15:0] md_vtotal       = lb_rdata[191:176];
	wire [31:0] md_flags        = lb_rdata[223:192];

	wire [15:0] md_hfp, md_hsync, md_hbp, md_vfp, md_vsync, md_vbp;
	wire        md_hfp_bo, md_hsync_bo, md_hbp_bo, md_vfp_bo, md_vsync_bo, md_vbp_bo;
	am_sub #(.W(16)) u_md_hfp (.a(md_hsync_start), .b(md_hactive),     .bi(1'b0), .d(md_hfp),   .bo(md_hfp_bo));
	am_sub #(.W(16)) u_md_hs  (.a(md_hsync_end),   .b(md_hsync_start), .bi(1'b0), .d(md_hsync), .bo(md_hsync_bo));
	am_sub #(.W(16)) u_md_hbp (.a(md_htotal),      .b(md_hsync_end),   .bi(1'b0), .d(md_hbp),   .bo(md_hbp_bo));
	am_sub #(.W(16)) u_md_vfp (.a(md_vsync_start), .b(md_vactive),     .bi(1'b0), .d(md_vfp),   .bo(md_vfp_bo));
	am_sub #(.W(16)) u_md_vs  (.a(md_vsync_end),   .b(md_vsync_start), .bi(1'b0), .d(md_vsync), .bo(md_vsync_bo));
	am_sub #(.W(16)) u_md_vbp (.a(md_vtotal),      .b(md_vsync_end),   .bi(1'b0), .d(md_vbp),   .bo(md_vbp_bo));

	wire md_invalid_desc =
		(md_struct_bytes != 32'd64) ||
		(|md_flags[31:2]) ||
		(|lb_rdata[511:320]) ||
		(md_pclk_khz == 32'd0) ||
		(md_hactive == 16'd0) || (md_vactive == 16'd0) ||
		md_hfp_bo || md_hsync_bo || (md_hsync == 16'd0) || md_hbp_bo ||
		md_vfp_bo || md_vsync_bo || (md_vsync == 16'd0) || md_vbp_bo;

	wire md_limits_bad =
		(md_hactive > 16'd1920) || (md_htotal > 16'd2200) ||
		(md_hfp == 16'd0) || (md_hsync == 16'd0) || (md_hbp == 16'd0) ||
		(md_vactive > 16'd1080) || (md_vtotal > 16'd1125) ||
		(md_vfp == 16'd0) || (md_vsync == 16'd0) || (md_vbp == 16'd0);

	wire [223:0] m_tbl0 = fn_mode_entry(1'b0);
	wire [223:0] m_tbl1 = fn_mode_entry(1'b1);
	wire [191:0] m_req_key = {
		md_flags,
		md_vtotal, md_vsync_end, md_vsync_start, md_vactive,
		md_htotal, md_hsync_end, md_hsync_start, md_hactive,
		md_pclk_khz
	};
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] md_m0_lut, md_m1_lut;
	genvar mk;
	generate
		for (mk = 0; mk < 32; mk = mk + 1) begin : g_md_cmp
			assign md_m0_lut[mk] = (m_req_key[mk*6 +: 6] == m_tbl0[mk*6 +: 6]);
			assign md_m1_lut[mk] = (m_req_key[mk*6 +: 6] == m_tbl1[mk*6 +: 6]);
		end
	endgenerate
	wire md_match0 = (&md_m0_lut[15:0]) && (&md_m0_lut[31:16]);
	wire md_match1 = (DC_TEST_MODE == 0) && (&md_m1_lut[15:0]) && (&md_m1_lut[31:16]);
`else
	wire md_match0 = (m_req_key == m_tbl0[191:0]);
	wire md_match1 = (DC_TEST_MODE == 0) && (m_req_key == m_tbl1[191:0]);
`endif
	wire md_supported = !md_limits_bad && (md_match0 || md_match1);

`ifdef SYNTH_KINTEX_ULTRASCALE
	reg        md_invalid_desc_r, md_supported_r, md_match0_r, md_match1_r;
	reg [15:0] md_hfp_r, md_hsync_r, md_hbp_r, md_vfp_r, md_vsync_r, md_vbp_r;
	wire        md_invalid_desc_ev = md_invalid_desc_r;
	wire        md_supported_ev    = md_supported_r;
	wire        md_match0_ev       = md_match0_r;
	wire        md_match1_ev       = md_match1_r;
	wire [15:0] md_hfp_ev          = md_hfp_r;
	wire [15:0] md_hsync_ev        = md_hsync_r;
	wire [15:0] md_hbp_ev          = md_hbp_r;
	wire [15:0] md_vfp_ev          = md_vfp_r;
	wire [15:0] md_vsync_ev        = md_vsync_r;
	wire [15:0] md_vbp_ev          = md_vbp_r;
`else
	wire        md_invalid_desc_ev = md_invalid_desc;
	wire        md_supported_ev    = md_supported;
	wire        md_match0_ev       = md_match0;
	wire        md_match1_ev       = md_match1;
	wire [15:0] md_hfp_ev          = md_hfp;
	wire [15:0] md_hsync_ev        = md_hsync;
	wire [15:0] md_hbp_ev          = md_hbp;
	wire [15:0] md_vfp_ev          = md_vfp;
	wire [15:0] md_vsync_ev        = md_vsync;
	wire [15:0] md_vbp_ev          = md_vbp;
`endif

	/* 256-byte I2C payload buffer (0x57 I2C_XFER): 64 words of 4 byte lanes,
	 * written a cycle after the FSM asks (no reset, so it is a distributed
	 * RAM; nothing reads a byte the cycle after it is written).  Without
	 * I2C it does not exist. */
	reg        i2c_bw4, i2c_bw1;
	reg [5:0]  i2c_bw4_a;
	reg [31:0] i2c_bw4_d;
	reg [7:0]  i2c_bw1_a, i2c_bw1_d;
	wire [7:0]  i2c_rd1;
	wire [31:0] i2c_rd4;
	reg [15:0] i2c_status_r;
	reg [2:0]  i2c_sub_st;
	reg [2:0]  i2c_step_id;
	reg        i2c_last_byte_r;
	reg [4:0]  i2c_cmd_bits;
	reg [7:0]  i2c_tx_byte;
	reg        i2c_is_rd_byte, i2c_is_wr_data, i2c_need_stop;

	/* AMB Modes */
	localparam [2:0]
		AMB_WR_DW1  = 3'd0,
		AMB_WR_DW2  = 3'd1,
		AMB_WR_32L  = 3'd2,
		AMB_WR_VAR4 = 3'd3,
		AMB_RD_32L  = 3'd4,
		AMB_RD_DW1  = 3'd5;

	/* Unified FSM States */
	localparam [4:0]
		ST_IDLE            = 5'd0,
		ST_AMB_REQ         = 5'd1,
		ST_AMB_RSP         = 5'd2,
		ST_REC_STEP        = 5'd3,
		ST_COMP_STEP       = 5'd4,
		ST_DISP_SET_0      = 5'd5,
		ST_DISP_SET_RST    = 5'd6,
		ST_DISP_SET_EN0    = 5'd7,
		ST_DISP_SET_CUR_LD = 5'd8,
		ST_MODE_RD         = 5'd9,
		ST_MODE_EVAL       = 5'd10,
		ST_MODE_PROG       = 5'd11,
		ST_MODE_WR         = 5'd12,
		ST_QSTATE_RD       = 5'd13,
		ST_QSTATE_WR       = 5'd14,
		ST_QMODES_WR       = 5'd15,
		ST_EV_RD_STAT      = 5'd16,
		ST_EV_WR           = 5'd17,
		ST_I2C_DMA_RD      = 5'd18,
		ST_I2C_RUN         = 5'd19,
		ST_I2C_DMA_WR      = 5'd20,
		ST_I2C_HDR_WR      = 5'd21,
		ST_RST_SCAN        = 5'd22,
		ST_RST_FLIP_WR     = 5'd23,
		ST_RST_MODE_WR     = 5'd24,
		ST_RST_I2C_WR      = 5'd25,
		ST_PRI_STAGE       = 5'd26,
		ST_CUR_STAGE       = 5'd27,
		ST_CTRL_DISPATCH   = 5'd28,
		ST_PROT_CHK        = 5'd29;

	(* MAX_FANOUT = 16 *) reg [4:0] st;
	reg [4:0] ret_st;
	reg [3:0] sub_step;
	reg [2:0] amb_mode;
	reg       amb_err_acc, amb_half_beat;
	reg [ADDR_W-1:0] amb_cur_addr;
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg [31:0] amb_r_dw0;
`else
	reg [31:0] amb_w_dw0, amb_w_dw1, amb_r_dw0;
`endif
	reg [3:0]  amb_byte_be;
	reg [1:0] comp_src_kind; /* 0=ctrl, 1=reset_ctrl, 2=reset_pri/cur (none) */
	reg [63:0] comp_lat_pa, comp_lat_val;
	reg        comp_lat_en, comp_lat_irq;
	reg        rec_tgt_plane;
	reg        rec_irq_en_lat;
	reg [31:0] rec_val_lat, rec_fc_lat, rec_ts_lo_lat, rec_ts_hi_lat;
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg [ADDR_W-1:0] rec_pa_lat;
	reg        reset_cancel_done;
	reg [1:0]  qmodes_idx;
	reg [7:0]  dc_wait_cnt;
	reg [1:0]  mode_wr_status;
	reg [31:0] mode_wr_pclk;
	reg [1:0]  mode_wr_id;
	wire [31:0] mode_wr_id_w = {{31{mode_wr_id[1]}}, mode_wr_id[0]};
	wire [31:0] mode_wr_status_w = {30'd0, mode_wr_status};
`else
	reg [63:0] rec_pa_lat;
	reg        reset_cancel_done;
	reg [2:0]  ev_cur_kind;	/* 1=VSYNC, 2=HOTPLUG, 3=UNDERFLOW, 4=DISP_ERROR */
	reg [31:0] ev_cur_fc, ev_cur_ts_lo, ev_cur_ts_hi, ev_cur_payload;
	reg [1:0]  qmodes_idx;
	reg [7:0]  dc_wait_cnt;
	reg [31:0] qstate_snap_ts_lo, qstate_snap_ts_hi, qstate_snap_fc;
	reg [31:0] mode_wr_status, mode_wr_pclk, mode_wr_id;
	reg [63:0] rst_aux_pa;
`endif
	reg [7:0]  set_next_flags;
	reg [31:0] set_cur_pos_lat;
	reg        set_cur_vis_lat;
	reg        rst_from_active_ctrl;

	assign disp_reset_busy = disp_reset_wait && !reset_cancel_done;
	wire [LINE_SHIFT-3:0] amb_dw_lane = amb_cur_addr[LINE_SHIFT-1:2];

	/* Combinational AMB address offset adder */
	always @(*) begin
		amb_add_a = amb_cur_addr;
		amb_add_b = {ADDR_W{1'b0}};
		case (st)
		ST_REC_STEP:    amb_add_b = (sub_step == 4'd1) ? {{(ADDR_W-4){1'b0}}, 4'd8} : {{(ADDR_W-3){1'b0}}, 3'd4};
		ST_RST_FLIP_WR: amb_add_b = (sub_step == 4'd1) ? {{(ADDR_W-4){1'b0}}, 4'd8} : {{(ADDR_W-3){1'b0}}, 3'd4};
		ST_MODE_RD:     amb_add_b = {{(ADDR_W-6){1'b0}}, 6'd32};
		ST_MODE_WR:     amb_add_b = (sub_step == 4'd0) ? {{(ADDR_W-6){1'b0}}, 6'd32} : {{(ADDR_W-5){1'b0}}, 5'h1C};
		ST_RST_MODE_WR: amb_add_b = {{(ADDR_W-5){1'b0}}, 5'h1C};
		ST_QSTATE_WR:   amb_add_b = (sub_step == 4'd3) ? {{(ADDR_W-7){1'b0}}, 7'd64} : {{(ADDR_W-6){1'b0}}, 6'd32};
		ST_QMODES_WR:   amb_add_b = {{(ADDR_W-6){1'b0}}, 6'd32};
		ST_I2C_DMA_RD:  amb_add_b = {{(ADDR_W-3){1'b0}}, 3'd4};
		ST_I2C_DMA_WR:  amb_add_b = {{(ADDR_W-3){1'b0}}, 3'd4};
		default:        amb_add_b = {ADDR_W{1'b0}};
		endcase
	end

	/* Address add for Event Ring slot = cur_ev_ring_pa + {cur_ev_wptr[14:0], 5'd0}. */
	wire [ADDR_W-1:0] ev_slot_addr;
	wire              ev_slot_co_unused;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [ADDR_W-6:0] ev_slot_off_hi;
	wire [ADDR_W-6:0] ev_slot_sum_hi;
	generate
	if (ADDR_W > 20) begin : g_ev_off_hi
		assign ev_slot_off_hi = {{(ADDR_W-20){1'b0}}, cur_ev_wptr[14:0]};
	end else begin : g_ev_off_lo
		assign ev_slot_off_hi = cur_ev_wptr[ADDR_W-6:0];
	end
	endgenerate
	am_add #(.W(ADDR_W-5)) u_ev_slot_add (
		.a(cur_ev_ring_pa[ADDR_W-1:5]), .b(ev_slot_off_hi), .ci(1'b0), .s(ev_slot_sum_hi), .co(ev_slot_co_unused)
	);
	assign ev_slot_addr = {ev_slot_sum_hi, cur_ev_ring_pa[4:0]};

	/* 64B offset helpers for QUERY_MODES (0x55): dst_pa + 64, dst_pa + 128 */
	wire [ADDR_W-7:0] qm_off_hi = (qmodes_idx == 2'd0) ? {(ADDR_W-6){1'b0}} :
	                              (qmodes_idx == 2'd1) ? {{(ADDR_W-7){1'b0}}, 1'b1} :
	                                                     {{(ADDR_W-8){1'b0}}, 2'd2};
	wire [ADDR_W-7:0] qm_blk_hi;
	wire              qm_blk_co_unused;
	am_add #(.W(ADDR_W-6)) u_qm_blk_add (
		.a(ctrl_act_pa0[ADDR_W-1:6]), .b(qm_off_hi), .ci(1'b0), .s(qm_blk_hi), .co(qm_blk_co_unused)
	);
	wire [ADDR_W-1:0] qm_blk_addr = {qm_blk_hi, ctrl_act_pa0[5:0]};
`else
	wire [ADDR_W-1:0] ev_slot_off;
	generate
	if (ADDR_W > 20) begin : g_ev_off_hi
		assign ev_slot_off = {{(ADDR_W-20){1'b0}}, cur_ev_wptr[14:0], 5'd0};
	end else begin : g_ev_off_lo
		assign ev_slot_off = {cur_ev_wptr[ADDR_W-6:0], 5'd0};
	end
	endgenerate
	am_add #(.W(ADDR_W)) u_ev_slot_add (
		.a(cur_ev_ring_pa), .b(ev_slot_off), .ci(1'b0), .s(ev_slot_addr), .co(ev_slot_co_unused)
	);

	/* 64B offset helpers for QUERY_MODES (0x55): dst_pa + 64, dst_pa + 128 */
	wire [ADDR_W-1:0] qm_off = (qmodes_idx == 2'd0) ? {ADDR_W{1'b0}} :
	                           (qmodes_idx == 2'd1) ? {{(ADDR_W-7){1'b0}}, 7'd64} :
	                                                  {{(ADDR_W-8){1'b0}}, 8'd128};
	wire [ADDR_W-1:0] qm_blk_addr;
	wire              qm_blk_co_unused;
	am_add #(.W(ADDR_W)) u_qm_blk_add (
		.a(ctrl_act_pa0[ADDR_W-1:0]), .b(qm_off), .ci(1'b0), .s(qm_blk_addr), .co(qm_blk_co_unused)
	);
`endif

	/* 24B Query_modes helper: returned_modes = min(max_modes, TOTAL_MODES) */
	wire qm_arg0_nz  = (ctrl_act_arg0 != 32'd0);
	wire qm_arg0_ge2 = (ctrl_act_arg0[31:1] != 31'd0);
	wire [31:0] qm_ret_modes = (DC_TEST_MODE != 0 || FIXED_VGA != 0) ?
		(qm_arg0_nz ? 32'd1 : 32'd0) :
		(qm_arg0_ge2 ? 32'd2 : {31'd0, ctrl_act_arg0[0]});

	/* Helper: mode descriptor pack into 512 bits */
	wire [223:0] m_e0 = fn_mode_entry(1'b0);
	wire [223:0] m_e1 = fn_mode_entry(1'b1);

	/* Helper signals & pure combinational wires (avoid BLKSEQ inside sequential always) */
	integer ii, di;
	reg [15:0]  md_prog_hfp, md_prog_hs, md_prog_hbp, md_prog_vfp, md_prog_vs, md_prog_vbp;
	reg [1:0]   md_prog_flags;
	reg         md_prog_psel;

	wire [6:0]  enq_seq_inc = fn_inc7(enq_seq);
	wire [7:0]  dc_wait_dec = fn_dec8(dc_wait_cnt);
	wire [15:0] cq_cap_mask_w = fn_pow2_mask16(cq_arg0_h[15:0]);
	wire [15:0] ctrl_cap_mask_w = fn_pow2_mask16(ctrl_act_arg0[15:0]);
	wire [223:0] qm_sel_w = (qmodes_idx == 2'd1 || FIXED_VGA != 0) ? m_e0 : m_e1;

	wire st_idle_ready = (st == ST_IDLE) && !(disp_reset_wait && !reset_cancel_done) &&
		!cp_halted && !cp_faulted && !disp_reset_wait;
	wire st_idle_i2c_fin = ctrl_busy && (ctrl_act_op == OP_DISP_I2C_XFER) &&
		ctrl_i2c_started && (i2c_step_id == 3'd7);
	wire st_idle_rec = pri_rec_due || cur_rec_due;
	wire st_idle_evchk = any_evchk;
	wire st_idle_evwr = any_evwr;
	wire st_idle_cmd_base = st_idle_ready && !st_idle_i2c_fin && !st_idle_rec && !st_idle_evchk && !st_idle_evwr && !any_blank_clr;

	wire pop_cq = (st_idle_cmd_base && ctrl_head_go) ||
		((st == ST_RST_SCAN) && !(ctrl_busy && !ctrl_i2c_started) && (cq_count != 4'd0));
	wire pop_pq = (st_idle_cmd_base && !ctrl_head_go && pri_head_go) ||
		((st == ST_RST_SCAN) && !(ctrl_busy && !ctrl_i2c_started) && (cq_count == 4'd0) && (pq_count != 4'd0));
	wire pop_rq = (st_idle_cmd_base && !ctrl_head_go && !pri_head_go && cur_head_go) ||
		((st == ST_RST_SCAN) && !(ctrl_busy && !ctrl_i2c_started) && (cq_count == 4'd0) && (pq_count == 4'd0) && (rq_count != 4'd0));

	wire [3:0] cq_count_n = ((do_enq && enq_is_ctl) && !pop_cq) ? fn_inc4(cq_count) :
		(!(do_enq && enq_is_ctl) && pop_cq) ? fn_dec4(cq_count) : cq_count;
	wire [3:0] pq_count_n = ((do_enq && enq_is_pri) && !pop_pq) ? fn_inc4(pq_count) :
		(!(do_enq && enq_is_pri) && pop_pq) ? fn_dec4(pq_count) : pq_count;
	wire [3:0] rq_count_n = ((do_enq && enq_is_cur) && !pop_rq) ? fn_inc4(rq_count) :
		(!(do_enq && enq_is_cur) && pop_rq) ? fn_dec4(rq_count) : rq_count;

`ifdef SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ctrl_head_ready_r <= 1'b0;
			pri_head_ready_r  <= 1'b0;
			cur_head_ready_r  <= 1'b0;
		end else if (!st_idle_cmd_base || ctrl_head_ready_r || pri_head_ready_r || cur_head_ready_r) begin
			ctrl_head_ready_r <= 1'b0;
			pri_head_ready_r  <= 1'b0;
			cur_head_ready_r  <= 1'b0;
		end else begin
			ctrl_head_ready_r <= ctrl_head_ready;
			pri_head_ready_r  <= pri_head_ready;
			cur_head_ready_r  <= cur_head_ready;
		end
	end
`endif

	/* Parameter-width-safe 32B/64B AMB line adapter */
	wire [511:0]            rsp_rdata_512;
`ifdef SYNTH_KINTEX_ULTRASCALE
	localparam integer LB_HALVES = LINE_BYTES / 32;
	wire [LINE_BYTES-1:0] amb_32l_wbe_ku;
	wire [255:0] ku_qstate_lo256 = {
		cur_last_flip_cookie_cur,
		cur_last_flip_cookie_pri,
		{16'd0, 4'd0, cur_d_rdata[27:16]},
		rec_fc_lat,
		{14'd0, cur_ev_ring_dma_err, cur_ev_ring_en, 5'd0, cur_did_eff, cur_active_scanout_fmt},
		{29'd0, cur_did_eff},
		{
			4'd0,
			cur_has_cursor_image,
			cur_has_image,
			cur_flip_rec_wr_err,
			((pri_rec_due && (pri_did_eff == cur_did_eff)) || (cur_rec_due && (curp_did_eff == cur_did_eff))),
			((cur_dc_busy && (curp_did_eff == cur_did_eff)) || ((rq_count != 4'd0) && (rq_did_eff == cur_did_eff))),
			((pri_dc_busy && (pri_did_eff == cur_did_eff)) || ((pq_count != 4'd0) && (pq_did_eff == cur_did_eff))),
			(cur_d_rdata[1] || cur_underflow_sticky),
			cur_d_rdata[28],
			cur_cursor_visible,
			(cur_r_enable || !cur_dc_idle),
			cur_r_test,
			cur_r_enable,
			16'd0
		},
		32'd128
	};
	wire [255:0] ku_qstate_hi256 = {
		rec_ts_hi_lat,
		rec_ts_lo_lat,
		cur_last_event_seq[63:32],
		cur_last_event_seq[31:0],
		cur_active_cursor_pos,
		cur_has_image ? cur_active_fb_stride      : 32'd0,
		cur_has_image ? cur_active_fb_base[63:32] : 32'd0,
		cur_has_image ? cur_active_fb_base[31:0]  : 32'd0
	};
	wire [255:0] ku_qstate_m_lo256 = {
		32'd0,
		cur_mode_valid ? act_mode_flags                    : 32'd0,
		cur_mode_valid ? {act_vtotal, act_vsync_end}       : 32'd0,
		cur_mode_valid ? {act_vsync_start, act_vactive}    : 32'd0,
		cur_mode_valid ? {act_htotal, act_hsync_end}       : 32'd0,
		cur_mode_valid ? {act_hsync_start, act_hactive}    : 32'd0,
		cur_mode_valid ? act_pclk_khz                      : 32'd0,
		32'd64
	};
	wire [255:0] ku_qstate_m_hi256 = {
		192'd0,
		cur_mode_valid ? act_mode_id  : 32'hFFFF_FFFF,
		cur_mode_valid ? act_pclk_khz : 32'd0
	};
	wire [255:0] ku_qm_lo256 = (qmodes_idx == 2'd0) ?
		{192'd0, qm_ret_modes, TOTAL_MODES} :
		{32'd0, qm_sel_w[191:0], 32'd64};
	wire [255:0] ku_qm_hi256 = (qmodes_idx == 2'd0) ?
		256'd0 :
		{192'd0, qm_sel_w[223:192], qm_sel_w[31:0]};
	wire [LINE_BYTES*8-1:0] ku_qstate_d0, ku_qstate_d1, ku_qstate_m0, ku_qstate_m1, ku_qm_d0, ku_qm_d1;
	generate
	if (LINE_BYTES == 64) begin : g_amb64
		reg [255:0] ku_qstate_lo256_r, ku_qstate_hi256_r;
		reg [255:0] ku_qstate_m_lo256_r, ku_qstate_m_hi256_r;
		reg [255:0] ku_qm_lo256_r, ku_qm_hi256_r;
		always @(posedge clk) begin
			ku_qstate_lo256_r   <= ku_qstate_lo256;
			ku_qstate_hi256_r   <= ku_qstate_hi256;
			ku_qstate_m_lo256_r <= ku_qstate_m_lo256;
			ku_qstate_m_hi256_r <= ku_qstate_m_hi256;
			ku_qm_lo256_r       <= ku_qm_lo256;
			ku_qm_hi256_r       <= ku_qm_hi256;
		end
		assign amb_32l_wbe_ku = lb_wbe_ev_r ?
			(amb_cur_addr[5] ? {32'hFFFF_FF00, 32'd0} : {32'd0, 32'hFFFF_FF00}) :
			64'hFFFF_FFFF_FFFF_FFFF;
		assign ku_qstate_d0 = {ku_qstate_hi256_r, ku_qstate_lo256_r};
		assign ku_qstate_d1 = {ku_qstate_hi256_r, ku_qstate_lo256_r};
		assign ku_qstate_m0 = {ku_qstate_m_hi256_r, ku_qstate_m_lo256_r};
		assign ku_qstate_m1 = {ku_qstate_m_hi256_r, ku_qstate_m_lo256_r};
		assign ku_qm_d0     = {ku_qm_hi256_r, ku_qm_lo256_r};
		assign ku_qm_d1     = {ku_qm_hi256_r, ku_qm_lo256_r};
		assign rsp_rdata_512 = rsp_rdata;
	end else begin : g_amb32
		/* Capture the upper 256 bits alongside beat 0 for 32-byte AMB lines. */
		reg [255:0] ku_hi256_r;
		always @(posedge clk) begin
			if ((st == ST_QSTATE_RD) && (dc_wait_cnt == 8'd0))
				ku_hi256_r <= ku_qstate_hi256;
			else if ((st == ST_QSTATE_WR) && (sub_step == 4'd2))
				ku_hi256_r <= ku_qstate_m_hi256;
			else if ((st == ST_QMODES_WR) && (sub_step == 4'd0))
				ku_hi256_r <= ku_qm_hi256;
		end
		assign amb_32l_wbe_ku = lb_wbe_ev_r ? 32'hFFFF_FF00 : 32'hFFFF_FFFF;
		assign ku_qstate_d0 = ku_qstate_lo256;
		assign ku_qstate_d1 = ku_hi256_r;
		assign ku_qstate_m0 = ku_qstate_m_lo256;
		assign ku_qstate_m1 = ku_hi256_r;
		assign ku_qm_d0     = ku_qm_lo256;
		assign ku_qm_d1     = ku_hi256_r;
		assign rsp_rdata_512 = {256'd0, rsp_rdata};
	end
	endgenerate
`else
	wire [LINE_BYTES*8-1:0] amb_32l_wdata;
	wire [LINE_BYTES-1:0]   amb_32l_wbe;
	generate
	if (LINE_BYTES == 64) begin : g_amb64
		assign amb_32l_wdata = amb_half_beat ?
			(amb_cur_addr[5] ? {lb_wdata[255:0], 256'd0} : {256'd0, lb_wdata[255:0]}) :
			lb_wdata;
		assign amb_32l_wbe = amb_half_beat ?
			(amb_cur_addr[5] ? {lb_wbe[31:0], 32'd0} : {32'd0, lb_wbe[31:0]}) :
			lb_wbe;
		assign rsp_rdata_512 = rsp_rdata;
	end else begin : g_amb32
		assign amb_32l_wdata = amb_half_beat ? lb_wdata[511:256] : lb_wdata[255:0];
		assign amb_32l_wbe   = amb_half_beat ? lb_wbe[63:32]    : lb_wbe[31:0];
		assign rsp_rdata_512 = {256'd0, rsp_rdata};
	end
	endgenerate
`endif

	/* FIXED_VGA's SET_MODE: the descriptor's line is checked as the response
	 * arrives (no lb_rdata): INVALID_DESC for what needs no subtraction, else
	 * OK only for the one mode's 224 bits (a non-monotonic timing is then
	 * UNSUPPORTED, not INVALID_DESC). */
	wire [223:0] fx_desc = {m_tbl0[191:0], 32'd64};
	wire fx_rsp_inv =
		(rsp_rdata_512[31:0] != 32'd64) ||
		(|rsp_rdata_512[223:194]) ||
		(|rsp_rdata_512[511:320]) ||
		(rsp_rdata_512[63:32] == 32'd0) ||
		(rsp_rdata_512[79:64] == 16'd0) || (rsp_rdata_512[143:128] == 16'd0);
	wire fx_rsp_ok = (rsp_rdata_512[223:0] == fx_desc);
	reg fx_inv_r, fx_ok_r;
	wire md_invalid_desc_x = (FIXED_VGA != 0) ? fx_inv_r : md_invalid_desc_ev;
	wire md_supported_x    = (FIXED_VGA != 0) ? fx_ok_r  : md_supported_ev;

	/* Main control, DSQ, DC, and AMB state machine */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st <= ST_IDLE;
			ret_st <= ST_IDLE;
			sub_step <= 4'd0;
			amb_mode <= AMB_WR_DW1;
			amb_err_acc <= 1'b0;
			amb_half_beat <= 1'b0;
			amb_cur_addr <= {ADDR_W{1'b0}};
`ifdef SYNTH_KINTEX_ULTRASCALE
			amb_r_dw0 <= 32'd0;
`else
			amb_w_dw0 <= 32'd0;
			amb_w_dw1 <= 32'd0;
			amb_r_dw0 <= 32'd0;
`endif
			amb_byte_be <= 4'hF;

			d_we <= {NUM_DC{1'b0}};
			d_idx <= 6'd0;
			d_wdata <= 32'd0;
			d_wmask <= 32'hFFFF_FFFF;
			d_ridx <= 6'd0;
			flip_valid <= {NUM_DC{1'b0}};
			flip_plane <= 1'b0;
			flip_base <= 32'd0;
			dc_err <= {(NUM_DC*2){1'b0}};
			prot_chk_valid <= 1'b0;
			prot_chk_pa <= {ADDR_W{1'b0}};
			prot_chk_is_cur <= 1'b0;
			cur_disp_id <= 3'd0;
			ctrl_act_did <= 3'd0;
			pri_dc_did <= 3'd0;
			cur_dc_did <= 3'd0;
			req_valid <= 1'b0;
			req_write <= 1'b0;
			req_line <= {(ADDR_W-LINE_SHIFT){1'b0}};
			req_be <= {LINE_BYTES{1'b0}};
`ifndef SYNTH_KINTEX_ULTRASCALE
			req_wdata <= {(LINE_BYTES*8){1'b0}};
`endif
			req_tag <= 8'd0;
			ev_flip <= 1'b0;
			disp_irq <= 1'b0;
			disp_takeover <= 1'b0;

			cq_head <= 3'd0; cq_tail <= 3'd0; cq_count <= 4'd0; cq_has_space_r <= 1'b1;
			pq_head <= 3'd0; pq_tail <= 3'd0; pq_count <= 4'd0; pq_has_space_r <= 1'b1;
			rq_head <= 3'd0; rq_tail <= 3'd0; rq_count <= 4'd0; rq_has_space_r <= 1'b1;
			enq_seq <= 7'd0;

			for (di = 0; di < NUM_DC; di = di + 1) begin
				boot_disp_active_q[di] <= (di == 0 && HAS_BOOT_DISP != 0) ? 1'b1 : 1'b0;
				r_enable[di] <= (di == 0 && HAS_BOOT_DISP != 0) ? 1'b1 : 1'b0;
				r_test[di] <= 1'b0;
				mode_valid[di] <= (di == 0 && HAS_BOOT_DISP != 0) ? 1'b1 : 1'b0;
				has_image[di] <= (di == 0 && HAS_BOOT_DISP != 0) ? 1'b1 : 1'b0;
				has_cursor_image[di] <= 1'b0;
				cursor_visible[di] <= 1'b0;
				underflow_sticky[di] <= 1'b0;
				blank_clr_pend[di] <= 1'b0;
				flip_rec_wr_err[di] <= 1'b0;
				active_scanout_fmt[di] <= (di == 0 && HAS_BOOT_DISP != 0) ? 8'h28 : 8'd0;
				active_dc_fmt[di] <= 2'd0;
`ifdef SYNTH_KINTEX_ULTRASCALE
				active_fb_base[di] <= {(ADDR_W-6){1'b0}};
				active_fb_stride[di] <= 26'd0;
`else
				active_fb_base[di] <= 64'd0;
				active_fb_stride[di] <= 32'd0;
`endif
				active_cursor_base[di] <= 64'd0;
				active_cursor_pos[di] <= 32'd0;
				last_flip_cookie_pri[di] <= 32'd0;
				last_flip_cookie_cur[di] <= 32'd0;

				act_pclk_khz_q[di]    <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[31:0]    : 32'd0;
				act_hactive_q[di]     <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[47:32]   : 16'd0;
				act_hsync_start_q[di] <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[63:48]   : 16'd0;
				act_hsync_end_q[di]   <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[79:64]   : 16'd0;
				act_htotal_q[di]      <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[95:80]   : 16'd0;
				act_vactive_q[di]     <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[111:96]  : 16'd0;
				act_vsync_start_q[di] <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[127:112] : 16'd0;
				act_vsync_end_q[di]   <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[143:128] : 16'd0;
				act_vtotal_q[di]      <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[159:144] : 16'd0;
				act_mode_flags_q[di]  <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[191:160] : 32'd0;
				act_mode_id_q[di]     <= (di == 0 && HAS_BOOT_DISP != 0) ? m_e0[223:192] : 32'hFFFF_FFFF;

				ev_ring_en[di] <= 1'b0; ev_irq_en[di] <= 1'b0; ev_ring_dma_err[di] <= 1'b0;
				ev_enable_mask[di] <= 4'd0; ev_ring_pa[di] <= {ADDR_W{1'b0}};
				ev_cap_mask[di] <= 16'd0; ev_wptr[di] <= 16'd0;
`ifndef SYNTH_KINTEX_ULTRASCALE
				ev_seq_next[di] <= 64'd1;
`endif
				last_event_seq[di] <= 64'd0;
				ev_seq_lo_all1_r[di] <= 1'b0;
				ev_pend_vsync[di] <= 1'b0; ev_pend_hotplug[di] <= 1'b0;
				ev_pend_underflow[di] <= 1'b0; ev_pend_err[di] <= 1'b0;
				ev_latch_hotplug[di] <= 1'b0; ev_pend_dc_err_chk[di] <= 1'b0;
`ifndef SYNTH_KINTEX_ULTRASCALE
				ev_vs_fc[di] <= 32'd0; ev_vs_ts_lo[di] <= 32'd0; ev_vs_ts_hi[di] <= 32'd0;
				ev_hp_fc[di] <= 32'd0; ev_hp_ts_lo[di] <= 32'd0; ev_hp_ts_hi[di] <= 32'd0;
				ev_uf_fc[di] <= 32'd0; ev_uf_ts_lo[di] <= 32'd0; ev_uf_ts_hi[di] <= 32'd0;
				ev_er_fc[di] <= 32'd0; ev_er_ts_lo[di] <= 32'd0; ev_er_ts_hi[di] <= 32'd0;
`endif
				ev_er_payload[di] <= DISP_ERR_NONE;
				qstate_snap_conn[di] <= 1'b1;
				pending_err_ev[di] <= 1'b0;
				pending_err_code[di] <= DISP_ERR_NONE;
			end

			ctrl_busy <= 1'b0; ctrl_i2c_started <= 1'b0;
			ctrl_act_op <= 8'd0; ctrl_act_gseq <= 7'd0; ctrl_act_hflags <= 16'd0;
			ctrl_act_pa0 <= 64'd0; ctrl_act_comp_pa <= 64'd0; ctrl_act_comp_v <= 64'd0;
			ctrl_act_arg0 <= 32'd0; ctrl_act_arg1 <= 32'd0;

			pri_dc_busy <= 1'b0; pri_dc_imm <= 1'b0; pri_rec_due <= 1'b0; pri_rec_en_q <= 1'b0;
			pri_rec_irq_q <= 1'b0; pri_rec_cancel_q <= 1'b0;
			pri_dc_gseq <= 7'd0; pri_dc_base <= 64'd0; pri_dc_rec_pa <= 64'd0;
			pri_dc_stride <= 32'd0; pri_rec_fc_q <= 32'd0;
			pri_rec_ts_lo_q <= 32'd0; pri_rec_ts_hi_q <= 32'd0;
			pri_dc_fmt8 <= 8'd0; pri_dc_dcfmt <= 2'd0; pri_dc_val <= 31'd0;

			cur_dc_busy <= 1'b0; cur_dc_imm <= 1'b0; cur_dc_internal <= 1'b0; cur_rec_due <= 1'b0;
			cur_rec_en_q <= 1'b0; cur_rec_irq_q <= 1'b0; cur_rec_cancel_q <= 1'b0;
			cur_dc_gseq <= 7'd0; cur_dc_base <= 64'd0; cur_dc_rec_pa <= 64'd0;
			cur_rec_fc_q <= 32'd0; cur_rec_ts_lo_q <= 32'd0; cur_rec_ts_hi_q <= 32'd0;
			cur_dc_val <= 31'd0;

			comp_src_kind <= 2'd0; comp_lat_pa <= 64'd0; comp_lat_val <= 64'd0;
			comp_lat_en <= 1'b0; comp_lat_irq <= 1'b0;
			rec_tgt_plane <= 1'b0; rec_irq_en_lat <= 1'b0;
			rec_val_lat <= 32'd0; rec_fc_lat <= 32'd0;
`ifdef SYNTH_KINTEX_ULTRASCALE
			rec_ts_lo_lat <= 32'd0; rec_ts_hi_lat <= 32'd0; rec_pa_lat <= {ADDR_W{1'b0}};
			reset_cancel_done <= 1'b0;
			qmodes_idx <= 2'd0; dc_wait_cnt <= 8'd0;
			mode_wr_status <= 2'd0; mode_wr_pclk <= 32'd0; mode_wr_id <= 2'd0;
`else
			rec_ts_lo_lat <= 32'd0; rec_ts_hi_lat <= 32'd0; rec_pa_lat <= 64'd0;
			reset_cancel_done <= 1'b0;
			ev_cur_kind <= 3'd0;
			ev_cur_fc <= 32'd0; ev_cur_ts_lo <= 32'd0; ev_cur_ts_hi <= 32'd0;
			ev_cur_payload <= 32'd0;
			qmodes_idx <= 2'd0; dc_wait_cnt <= 8'd0;
			qstate_snap_ts_lo <= 32'd0; qstate_snap_ts_hi <= 32'd0;
			qstate_snap_fc <= 32'd0;
			mode_wr_status <= 32'd0; mode_wr_pclk <= 32'd0; mode_wr_id <= 32'd0;
			rst_aux_pa <= 64'd0;
`endif
			set_next_flags <= 8'd0;
			set_cur_pos_lat <= 32'd0; set_cur_vis_lat <= 1'b0;
			rst_from_active_ctrl <= 1'b0;
			i2c_bytes_done <= 16'd0; i2c_buf_idx <= 16'd0;
`ifdef SYNTH_KINTEX_ULTRASCALE
			i2c_dma_last_r <= 1'b0;
			i2c_dma_rd_last_r <= 1'b0;
			md_invalid_desc_r <= 1'b0; md_supported_r <= 1'b0;
			md_match0_r <= 1'b0; md_match1_r <= 1'b0;
			md_hfp_r <= 16'd0; md_hsync_r <= 16'd0; md_hbp_r <= 16'd0;
			md_vfp_r <= 16'd0; md_vsync_r <= 16'd0; md_vbp_r <= 16'd0;
`endif
			md_prog_psel <= 1'b0; md_prog_flags <= 2'd0;
			md_prog_hfp <= 16'd0; md_prog_hs <= 16'd0; md_prog_hbp <= 16'd0;
			md_prog_vfp <= 16'd0; md_prog_vs <= 16'd0; md_prog_vbp <= 16'd0;
			i2c_status_r <= 16'd0; i2c_sub_st <= 3'd0; i2c_step_id <= 3'd0; i2c_last_byte_r <= 1'b0;
			i2c_cmd_bits <= 5'd0; i2c_tx_byte <= 8'd0;
			i2c_is_rd_byte <= 1'b0; i2c_is_wr_data <= 1'b0; i2c_need_stop <= 1'b0;
`ifdef SYNTH_KINTEX_ULTRASCALE
			lb_wbe_ev_r <= 1'b0;
`else
			lb_wdata <= 512'd0; lb_rdata <= 512'd0; lb_wbe <= 64'd0;
`endif
			fx_inv_r <= 1'b0; fx_ok_r <= 1'b0;
			i2c_bw4 <= 1'b0; i2c_bw1 <= 1'b0;
			i2c_bw4_a <= 6'd0; i2c_bw4_d <= 32'd0; i2c_bw1_a <= 8'd0; i2c_bw1_d <= 8'd0;
		end else begin
			d_we <= {NUM_DC{1'b0}};
			flip_valid <= {NUM_DC{1'b0}};
			i2c_bw4 <= 1'b0;
			i2c_bw1 <= 1'b0;
			ev_flip <= 1'b0;
			disp_irq <= 1'b0;
			disp_takeover <= 1'b0;

			/* ------------------------------------ Continuous DC taken[1:0] capture */
			if (pri_taken && pri_dc_busy) begin
				pri_dc_busy <= 1'b0;
				for (di = 0; di < NUM_DC; di = di + 1) begin
					if ({29'd0, pri_did_eff} == di) begin
						if (!pri_taken_cancel) begin
							if (r_enable[di] && !has_image[di])
								blank_clr_pend[di] <= 1'b1;
							has_image[di] <= 1'b1;
`ifdef SYNTH_KINTEX_ULTRASCALE
							active_fb_base[di] <= pri_dc_base[ADDR_W-1:6];
							active_fb_stride[di] <= pri_dc_stride[31:6];
`else
							active_fb_base[di] <= pri_dc_base;
							active_fb_stride[di] <= pri_dc_stride;
`endif
							active_scanout_fmt[di] <= pri_dc_fmt8;
							active_dc_fmt[di] <= pri_dc_dcfmt;
							if (boot_disp_active_q[di]) begin
								boot_disp_active_q[di] <= 1'b0;
								disp_takeover <= 1'b1;
							end
						end
						last_flip_cookie_pri[di] <= {pri_taken_cancel, pri_dc_val};
					end
				end
				if (pri_rec_en_q) begin
					pri_rec_due <= 1'b1;
					pri_rec_cancel_q <= pri_taken_cancel;
					pri_rec_fc_q <= pri_frame_count;
					pri_rec_ts_lo_q <= timestamp_lo;
					pri_rec_ts_hi_q <= timestamp_hi;
				end
			end

			if (curp_taken && cur_dc_busy) begin
				cur_dc_busy <= 1'b0;
				if (!cur_dc_internal) begin
					for (di = 0; di < NUM_DC; di = di + 1) begin
						if ({29'd0, curp_did_eff} == di) begin
							if (!curp_taken_cancel) begin
								has_cursor_image[di] <= 1'b1;
								active_cursor_base[di] <= cur_dc_base;
							end
							last_flip_cookie_cur[di] <= {curp_taken_cancel, cur_dc_val};
						end
					end
					if (cur_rec_en_q) begin
						cur_rec_due <= 1'b1;
						cur_rec_cancel_q <= curp_taken_cancel;
						cur_rec_fc_q <= curp_frame_count;
						cur_rec_ts_lo_q <= timestamp_lo;
						cur_rec_ts_hi_q <= timestamp_hi;
					end
				end
				cur_dc_internal <= 1'b0;
			end

			/* ------------------------------------ DC Event Capture */
			if (disp_reset_pulse) begin
				for (di = 0; di < NUM_DC; di = di + 1) begin
					ev_ring_en[di] <= 1'b0;
					ev_irq_en[di] <= 1'b0;
					ev_enable_mask[di] <= 4'd0;
					ev_wptr[di] <= 16'd0;
`ifndef SYNTH_KINTEX_ULTRASCALE
					ev_seq_next[di] <= 64'd1;
`endif
					last_event_seq[di] <= 64'd0;
					ev_seq_lo_all1_r[di] <= 1'b0;
					ev_ring_dma_err[di] <= 1'b0;
					ev_pend_vsync[di] <= 1'b0;
					ev_pend_hotplug[di] <= 1'b0;
					ev_pend_underflow[di] <= 1'b0;
					ev_pend_err[di] <= 1'b0;
					ev_latch_hotplug[di] <= 1'b0;
					ev_pend_dc_err_chk[di] <= 1'b0;
					pending_err_ev[di] <= 1'b0;
				end
			end else if (cp_faulted) begin
				for (di = 0; di < NUM_DC; di = di + 1) begin
					ev_pend_vsync[di] <= 1'b0;
					ev_pend_hotplug[di] <= 1'b0;
					ev_pend_underflow[di] <= 1'b0;
					ev_pend_err[di] <= 1'b0;
					ev_latch_hotplug[di] <= 1'b0;
					ev_pend_dc_err_chk[di] <= 1'b0;
					pending_err_ev[di] <= 1'b0;
				end
			end else begin
				for (di = 0; di < NUM_DC; di = di + 1) begin
					if (dc_ev[di*3 + 0] && ev_ring_en[di] && ev_enable_mask[di][0] && !cp_halted && !disp_reset_wait) begin
						ev_pend_vsync[di] <= 1'b1;
`ifndef SYNTH_KINTEX_ULTRASCALE
						ev_vs_fc[di] <= frame_count[di*32 +: 32];
						ev_vs_ts_lo[di] <= timestamp_lo;
						ev_vs_ts_hi[di] <= timestamp_hi;
`endif
					end
					if (dc_ev[di*3 + 2] && (cp_halted || (ev_ring_en[di] && ev_enable_mask[di][1] && !disp_reset_wait)))
						ev_latch_hotplug[di] <= 1'b1;
					if (dc_ev[di*3 + 1])
						ev_pend_dc_err_chk[di] <= 1'b1;
					if (pending_err_ev[di]) begin
						pending_err_ev[di] <= 1'b0;
						if (ev_ring_en[di] && ev_enable_mask[di][3] && !disp_reset_wait) begin
							ev_pend_err[di] <= 1'b1;
`ifndef SYNTH_KINTEX_ULTRASCALE
							ev_er_fc[di] <= frame_count[di*32 +: 32];
							ev_er_ts_lo[di] <= timestamp_lo;
							ev_er_ts_hi[di] <= timestamp_hi;
`endif
							ev_er_payload[di] <= pending_err_code[di];
						end
					end
				end
			end

			if (!disp_reset_wait)
				reset_cancel_done <= 1'b0;

			/* ------------------------------------ Unified FSM */
			case (st)
			ST_IDLE: begin
				amb_cur_addr <= ctrl_act_pa0[ADDR_W-1:0];
				if (disp_reset_wait && !reset_cancel_done) begin
					st <= ST_RST_SCAN;
				end else if (!cp_halted && !cp_faulted && !disp_reset_wait) begin
					if (ctrl_busy && (ctrl_act_op == OP_DISP_I2C_XFER) && ctrl_i2c_started && (i2c_step_id == 3'd7)) begin
						cur_disp_id <= ctrl_did_eff;
						i2c_buf_idx <= 16'd0;
						if (!ctrl_act_hflags[0] && (i2c_bytes_done != 16'd0)) begin
							amb_err_acc <= 1'b0;
							sub_step <= 4'd0;
							st <= ST_I2C_DMA_WR;
						end else begin
							amb_err_acc <= 1'b0;
							sub_step <= 4'd0;
							st <= ST_I2C_HDR_WR;
						end
					end else if (pri_rec_due) begin
						cur_disp_id <= pri_did_eff;
						rec_tgt_plane <= 1'b0;
						rec_irq_en_lat <= pri_rec_irq_q;
						rec_val_lat <= {pri_rec_cancel_q, pri_dc_val};
						rec_fc_lat <= pri_rec_fc_q;
						rec_ts_lo_lat <= pri_rec_ts_lo_q;
						rec_ts_hi_lat <= pri_rec_ts_hi_q;
`ifdef SYNTH_KINTEX_ULTRASCALE
						rec_pa_lat <= pri_dc_rec_pa[ADDR_W-1:0];
`else
						rec_pa_lat <= pri_dc_rec_pa;
`endif
						sub_step <= 4'd0;
						amb_err_acc <= 1'b0;
						st <= ST_REC_STEP;
					end else if (cur_rec_due) begin
						cur_disp_id <= curp_did_eff;
						rec_tgt_plane <= 1'b1;
						rec_irq_en_lat <= cur_rec_irq_q;
						rec_val_lat <= {cur_rec_cancel_q, cur_dc_val};
						rec_fc_lat <= cur_rec_fc_q;
						rec_ts_lo_lat <= cur_rec_ts_lo_q;
						rec_ts_hi_lat <= cur_rec_ts_hi_q;
`ifdef SYNTH_KINTEX_ULTRASCALE
						rec_pa_lat <= cur_dc_rec_pa[ADDR_W-1:0];
`else
						rec_pa_lat <= cur_dc_rec_pa;
`endif
						sub_step <= 4'd0;
						amb_err_acc <= 1'b0;
						st <= ST_REC_STEP;
					end else if (any_evchk) begin
						cur_disp_id <= evchk_did;
						d_ridx <= DC_I_STATUS;
						dc_wait_cnt <= 8'd2;
						st <= ST_EV_RD_STAT;
					end else if (any_evwr) begin
						cur_disp_id <= evwr_did;
`ifdef SYNTH_KINTEX_ULTRASCALE
						lb_wbe_ev_r <= 1'b1;
`else
						ev_cur_kind <= evwr_kind;
						ev_cur_fc <= evwr_fc;
						ev_cur_ts_lo <= evwr_ts_lo;
						ev_cur_ts_hi <= evwr_ts_hi;
						ev_cur_payload <= evwr_payload;
`endif
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, evwr_did} == di) begin
								if (evwr_kind == 3'd4)
									ev_pend_err[di] <= 1'b0;
								else if (evwr_kind == 3'd2)
									ev_pend_hotplug[di] <= 1'b0;
								else if (evwr_kind == 3'd3)
									ev_pend_underflow[di] <= 1'b0;
								else
									ev_pend_vsync[di] <= 1'b0;
							end
						end
						sub_step <= 4'd0;
						st <= ST_EV_WR;
					end else if (ctrl_head_go) begin
						cur_disp_id <= cq_did_eff;
						ctrl_act_did <= cq_did_eff;
						ctrl_busy <= 1'b1;
						ctrl_i2c_started <= 1'b0;
						ctrl_act_op <= cq_op_h;
						ctrl_act_gseq <= cq_gseq_h;
						ctrl_act_hflags <= cq_hflags_h;
						ctrl_act_pa0 <= cq_pa0_h;
						ctrl_act_comp_pa <= cq_comp_pa_h;
						ctrl_act_comp_v <= cq_comp_v_h;
						ctrl_act_arg0 <= cq_arg0_h;
						ctrl_act_arg1 <= cq_arg1_h;
						comp_src_kind <= 2'd0;
						comp_lat_pa <= cq_comp_pa_h;
						comp_lat_en <= cq_hflags_h[8];
						comp_lat_irq <= cq_hflags_h[9];
						st <= ST_CTRL_DISPATCH;
					end else if (any_blank_clr) begin
						d_we <= fn_dc_oh(blank_clr_did); d_idx <= DC_I_CTRL;
						d_wdata <= 32'd0; d_wmask <= 32'h0000_0400;
						for (di = 0; di < NUM_DC; di = di + 1)
							if ({29'd0, blank_clr_did} == di)
								blank_clr_pend[di] <= 1'b0;
					end else if (pri_head_go) begin
						cur_disp_id <= pq_did_eff;
						pri_dc_did <= pq_did_eff;
						pri_dc_busy <= 1'b1;
						pri_dc_imm <= pq_fflags_h[1];
						pri_dc_gseq <= pq_gseq_h;
						pri_dc_base <= pq_base_h;
						pri_dc_stride <= pq_stride_h;
						pri_dc_fmt8 <= pq_fmt8_h;
						pri_dc_dcfmt <= pq_dcfmt_h;
						pri_dc_val <= pq_val_h;
						pri_dc_rec_pa <= pq_rec_pa_h;
						pri_rec_en_q <= pq_fflags_h[3];
						pri_rec_irq_q <= pq_fflags_h[5];
						if (DO_PROT_CHK != 0) begin
							prot_chk_valid <= 1'b1;
							prot_chk_pa <= pq_base_h[ADDR_W-1:0];
							prot_chk_is_cur <= 1'b0;
							st <= ST_PROT_CHK;
						end else begin
							sub_step <= 4'd0;
							st <= ST_PRI_STAGE;
						end
					end else if (cur_head_go) begin
						cur_disp_id <= rq_did_eff;
						if (rq_is_set_h) begin
							set_cur_pos_lat <= rq_base_h[31:0];
							set_cur_vis_lat <= rq_fflags_h[0];
							sub_step <= 4'd0;
							st <= ST_CUR_STAGE;
						end else if (DO_PROT_CHK != 0) begin
							cur_dc_did <= rq_did_eff;
							cur_dc_busy <= 1'b1;
							cur_dc_imm <= rq_fflags_h[1];
							cur_dc_internal <= 1'b0;
							cur_dc_gseq <= rq_gseq_h;
							cur_dc_base <= rq_base_h;
							cur_dc_val <= rq_val_h;
							cur_dc_rec_pa <= rq_rec_pa_h;
							cur_rec_en_q <= rq_fflags_h[3];
							cur_rec_irq_q <= rq_fflags_h[5];
							prot_chk_valid <= 1'b1;
							prot_chk_pa <= rq_base_h[ADDR_W-1:0];
							prot_chk_is_cur <= 1'b1;
							st <= ST_PROT_CHK;
						end else if (!rq_r_enable) begin
							cur_dc_did <= rq_did_eff;
							for (di = 0; di < NUM_DC; di = di + 1) begin
								if ({29'd0, rq_did_eff} == di) begin
									has_cursor_image[di] <= 1'b1;
									active_cursor_base[di] <= rq_base_h;
									last_flip_cookie_cur[di] <= {1'b0, rq_val_h};
								end
							end
							cur_dc_gseq <= rq_gseq_h;
							cur_dc_val <= rq_val_h;
							cur_dc_rec_pa <= rq_rec_pa_h;
							if (rq_fflags_h[3]) begin
								cur_rec_due <= 1'b1;
								cur_rec_en_q <= 1'b1;
								cur_rec_irq_q <= rq_fflags_h[5];
								cur_rec_cancel_q <= 1'b0;
								cur_rec_fc_q <= rq_frame_count;
								cur_rec_ts_lo_q <= timestamp_lo;
								cur_rec_ts_hi_q <= timestamp_hi;
							end
						end else begin
							cur_dc_did <= rq_did_eff;
							cur_dc_busy <= 1'b1;
							cur_dc_imm <= rq_fflags_h[1];
							cur_dc_internal <= 1'b0;
							cur_dc_gseq <= rq_gseq_h;
							cur_dc_base <= rq_base_h;
							cur_dc_val <= rq_val_h;
							cur_dc_rec_pa <= rq_rec_pa_h;
							cur_rec_en_q <= rq_fflags_h[3];
							cur_rec_irq_q <= rq_fflags_h[5];
							sub_step <= 4'd2;
							st <= ST_CUR_STAGE;
						end
					end
				end
			end

			/* ------------------------------------ Protected Scanout Check */
			ST_PROT_CHK: begin
				if (DO_PROT_CHK == 0) begin
					prot_chk_valid <= 1'b0;
					st <= ST_IDLE;
				end else if (prot_chk_valid && prot_chk_ready) begin
					prot_chk_valid <= 1'b0;
					if (prot_chk_hit) begin
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								if (!prot_chk_is_cur)
									last_flip_cookie_pri[di] <= {1'b1, pri_dc_val};
								else
									last_flip_cookie_cur[di] <= {1'b1, cur_dc_val};
								pending_err_ev[di] <= 1'b1;
								pending_err_code[di] <= DISP_ERR_PROT_SCAN;	/* GHCI_DISP_ERR_PROTECTED_SCANOUT */
							end
						end
						if (!prot_chk_is_cur) begin
							pri_dc_busy <= 1'b0;
							if (pri_rec_en_q) begin
								pri_rec_due <= 1'b1;
								pri_rec_cancel_q <= 1'b1;
								pri_rec_fc_q <= cur_frame_count;
								pri_rec_ts_lo_q <= timestamp_lo;
								pri_rec_ts_hi_q <= timestamp_hi;
							end
						end else begin
							cur_dc_busy <= 1'b0;
							if (cur_rec_en_q) begin
								cur_rec_due <= 1'b1;
								cur_rec_cancel_q <= 1'b1;
								cur_rec_fc_q <= cur_frame_count;
								cur_rec_ts_lo_q <= timestamp_lo;
								cur_rec_ts_hi_q <= timestamp_hi;
							end
						end
						st <= ST_IDLE;
					end else if (!prot_chk_is_cur) begin
						sub_step <= 4'd0;
						st <= ST_PRI_STAGE;
					end else if (!cur_r_enable) begin
						cur_dc_busy <= 1'b0;
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								has_cursor_image[di] <= 1'b1;
								active_cursor_base[di] <= cur_dc_base;
								last_flip_cookie_cur[di] <= {1'b0, cur_dc_val};
							end
						end
						if (cur_rec_en_q) begin
							cur_rec_due <= 1'b1;
							cur_rec_cancel_q <= 1'b0;
							cur_rec_fc_q <= cur_frame_count;
							cur_rec_ts_lo_q <= timestamp_lo;
							cur_rec_ts_hi_q <= timestamp_hi;
						end
						st <= ST_IDLE;
					end else begin
						sub_step <= 4'd2;
						st <= ST_CUR_STAGE;
					end
				end
			end

			/* ------------------------------------ Common AMB Request / Response */
			ST_AMB_REQ: begin
				if ((cp_halted || cp_faulted) && !disp_reset_wait && !req_valid &&
				    (amb_mode != AMB_RD_32L) && (amb_mode != AMB_RD_DW1)) begin
					/* Hold writeback while HALTED/FAULTED until HALT clears or CTRL.RESET. */
				end else begin
				req_valid <= 1'b1;
				req_write <= (amb_mode != AMB_RD_32L) && (amb_mode != AMB_RD_DW1);
				req_line <= amb_cur_addr[ADDR_W-1:LINE_SHIFT];
				req_tag <= 8'd0;
				req_be <= {LINE_BYTES{1'b0}};
`ifdef SYNTH_KINTEX_ULTRASCALE
				if (amb_mode == AMB_WR_DW1 || amb_mode == AMB_WR_VAR4) begin
					for (ii = 0; ii < NW4; ii = ii + 1) begin
						if ({{(32-(LINE_SHIFT-2)){1'b0}}, amb_dw_lane} == ii)
							req_be[ii*4 +: 4] <= (amb_mode == AMB_WR_VAR4) ? amb_byte_be : 4'hF;
					end
				end else if (amb_mode == AMB_WR_DW2) begin
					for (ii = 0; ii < NW4; ii = ii + 1) begin
						if ({{(32-(LINE_SHIFT-2)){1'b0}}, amb_dw_lane} == ii)
							req_be[ii*4 +: 4] <= 4'hF;
						if ({{(32-(LINE_SHIFT-2)){1'b0}}, amb_dw_lane[LINE_SHIFT-3:1], 1'b1} == ii)
							req_be[ii*4 +: 4] <= 4'hF;
					end
				end else if (amb_mode == AMB_WR_32L) begin
					req_be <= amb_32l_wbe_ku;
				end
`else
				req_wdata <= {(LINE_BYTES*8){1'b0}};
				if (amb_mode == AMB_WR_DW1 || amb_mode == AMB_WR_VAR4) begin
					for (ii = 0; ii < NW4; ii = ii + 1) begin
						if ({{(32-(LINE_SHIFT-2)){1'b0}}, amb_dw_lane} == ii) begin
							req_wdata[ii*32 +: 32] <= amb_w_dw0;
							req_be[ii*4 +: 4] <= (amb_mode == AMB_WR_VAR4) ? amb_byte_be : 4'hF;
						end
					end
				end else if (amb_mode == AMB_WR_DW2) begin
					for (ii = 0; ii < NW4; ii = ii + 1) begin
						if ({{(32-(LINE_SHIFT-2)){1'b0}}, amb_dw_lane} == ii) begin
							req_wdata[ii*32 +: 32] <= amb_w_dw0;
							req_be[ii*4 +: 4] <= 4'hF;
						end
						if ({{(32-(LINE_SHIFT-2)){1'b0}}, amb_dw_lane[LINE_SHIFT-3:1], 1'b1} == ii) begin
							req_wdata[ii*32 +: 32] <= amb_w_dw1;
							req_be[ii*4 +: 4] <= 4'hF;
						end
					end
				end else if (amb_mode == AMB_WR_32L) begin
					req_wdata <= amb_32l_wdata;
					req_be    <= amb_32l_wbe;
				end
`endif
				if (req_valid && req_ready) begin
					req_valid <= 1'b0;
					st <= ST_AMB_RSP;
				end
				end
			end

			ST_AMB_RSP: begin
				if (rsp_valid) begin
					if (rsp_error)
						amb_err_acc <= 1'b1;
					if (amb_mode == AMB_RD_32L) begin
						if (FIXED_VGA != 0) begin
							fx_inv_r <= fx_rsp_inv;
							fx_ok_r <= fx_rsp_ok;
`ifndef SYNTH_KINTEX_ULTRASCALE
						end else if (LINE_BYTES == 64) begin
							lb_rdata <= rsp_rdata_512;
						end else if (amb_half_beat) begin
							lb_rdata[511:256] <= rsp_rdata_512[255:0];
						end else begin
							lb_rdata[255:0] <= rsp_rdata_512[255:0];
`endif
						end
					end else if (amb_mode == AMB_RD_DW1) begin
						for (ii = 0; ii < NW4; ii = ii + 1) begin
							if ({{(32-(LINE_SHIFT-2)){1'b0}}, amb_dw_lane} == ii)
								amb_r_dw0 <= rsp_rdata[ii*32 +: 32];
						end
					end
					st <= ret_st;
				end
			end

			/* ------------------------------------ Stage Plane 0 / Cursor to DC */
			ST_PRI_STAGE: begin
				if (sub_step == 4'd0) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_STG_BASE_HI;
					d_wdata <= pri_dc_base[63:32]; d_wmask <= 32'hFFFF_FFFF;
					sub_step <= 4'd1;
				end else if (sub_step == 4'd1) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_STG_STRIDE;
					d_wdata <= pri_dc_stride; d_wmask <= 32'hFFFF_FFFF;
					sub_step <= 4'd2;
				end else if (sub_step == 4'd2) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_STG_META;
					d_wdata <= {27'd0, 1'b0, pri_dc_imm, 1'b1, pri_dc_dcfmt};
					d_wmask <= 32'hFFFF_FFFF;
					sub_step <= 4'd3;
				end else begin
					flip_valid <= fn_dc_oh(cur_did_eff);
					flip_plane <= 1'b0;
					flip_base <= pri_dc_base[31:0];
					st <= ST_IDLE;
				end
			end

			ST_CUR_STAGE: begin
				if (sub_step == 4'd0) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_CURSOR_POS;
					d_wdata <= set_cur_pos_lat; d_wmask <= 32'hFFFF_FFFF;
					for (di = 0; di < NUM_DC; di = di + 1)
						if ({29'd0, cur_did_eff} == di)
							active_cursor_pos[di] <= set_cur_pos_lat;
					sub_step <= 4'd1;
				end else if (sub_step == 4'd1) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_CURSOR_CTRL;
					d_wdata <= {31'd0, set_cur_vis_lat}; d_wmask <= 32'hFFFF_FFFF;
					for (di = 0; di < NUM_DC; di = di + 1)
						if ({29'd0, cur_did_eff} == di)
							cursor_visible[di] <= set_cur_vis_lat;
					st <= ST_IDLE;
				end else if (sub_step == 4'd2) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_STG_BASE_HI;
					d_wdata <= cur_dc_base[63:32]; d_wmask <= 32'hFFFF_FFFF;
					sub_step <= 4'd3;
				end else if (sub_step == 4'd3) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_STG_META;
					d_wdata <= {27'd0, 1'b1, cur_dc_imm, 1'b0, 2'd0};
					d_wmask <= 32'hFFFF_FFFF;
					sub_step <= 4'd4;
				end else begin
					flip_valid <= fn_dc_oh(cur_did_eff);
					flip_plane <= 1'b1;
					flip_base <= cur_dc_base[31:0];
					st <= ST_IDLE;
				end
			end

			/* ------------------------------------ 16B GhciFlipRecord Writer (+8, +4, +0 LAST) */
			ST_REC_STEP: begin
				if (sub_step == 4'd0) begin
					amb_cur_addr <= rec_pa_lat[ADDR_W-1:0];
					sub_step <= 4'd1;
				end else if (sub_step == 4'd1) begin
					amb_cur_addr <= amb_add_s;	/* rec_pa + 8 */
					amb_mode <= AMB_WR_DW2;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= rec_ts_lo_lat;
					amb_w_dw1 <= rec_ts_hi_lat;
`endif
					sub_step <= 4'd2;
					ret_st <= ST_REC_STEP;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd2) begin
					amb_cur_addr <= rec_pa_lat[ADDR_W-1:0];
					sub_step <= 4'd3;
				end else if (sub_step == 4'd3) begin
					amb_cur_addr <= amb_add_s;	/* rec_pa + 4 */
					amb_mode <= AMB_WR_DW1;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= rec_fc_lat;
`endif
					sub_step <= 4'd4;
					ret_st <= ST_REC_STEP;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd4) begin
					amb_cur_addr <= rec_pa_lat[ADDR_W-1:0];	/* rec_pa + 0 LAST */
					amb_mode <= AMB_WR_DW1;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= rec_val_lat;
`endif
					sub_step <= 4'd5;
					ret_st <= ST_REC_STEP;
					st <= ST_AMB_REQ;
				end else begin
					if (!rec_tgt_plane)
						pri_rec_due <= 1'b0;
					else
						cur_rec_due <= 1'b0;
					if (amb_err_acc) begin
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								flip_rec_wr_err[di] <= 1'b1;
								pending_err_ev[di] <= 1'b1;
								pending_err_code[di] <= DISP_ERR_FLIP_REC;	/* FLIP_RECORD_WRITE */
							end
						end
					end
					if (rec_irq_en_lat) begin
						ev_flip <= 1'b1;
						disp_irq <= 1'b1;
					end
					st <= ST_IDLE;
				end
			end

			/* ------------------------------------ 64B Completion Pointer Write */
			ST_COMP_STEP: begin
				amb_cur_addr <= comp_lat_pa[ADDR_W-1:0];
				if (sub_step == 4'd0) begin
					if (comp_lat_en) begin
						amb_mode <= AMB_WR_DW2;
`ifndef SYNTH_KINTEX_ULTRASCALE
						amb_w_dw0 <= comp_lat_val[31:0];
						amb_w_dw1 <= comp_lat_val[63:32];
`endif
						amb_err_acc <= 1'b0;
						sub_step <= 4'd1;
						ret_st <= ST_COMP_STEP;
						st <= ST_AMB_REQ;
					end else begin
						if (comp_lat_irq) begin
							ev_flip <= 1'b1;
							disp_irq <= 1'b1;
						end
						if (comp_src_kind == 2'd0)
							ctrl_busy <= 1'b0;
						st <= (comp_src_kind == 2'd1) ? ST_RST_SCAN : ST_IDLE;
					end
				end else begin
					if (amb_err_acc) begin
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								pending_err_ev[di] <= 1'b1;
								pending_err_code[di] <= DISP_ERR_COMP_WR;	/* COMP_WRITE */
							end
						end
					end
					if (comp_lat_irq) begin
						ev_flip <= 1'b1;
						disp_irq <= 1'b1;
					end
					if (comp_src_kind == 2'd0)
						ctrl_busy <= 1'b0;
					sub_step <= 4'd0;
					st <= (comp_src_kind == 2'd1) ? ST_RST_SCAN : ST_IDLE;
				end
			end

			/* ------------------------------------ 0x50 CMD_DISP_SET */
			ST_CTRL_DISPATCH: begin
				amb_cur_addr <= ctrl_act_pa0[ADDR_W-1:0];
				case (ctrl_act_op)
				OP_DISP_SET: begin
					set_next_flags <= ctrl_act_hflags[7:0];
					sub_step <= 4'd0;
					st <= ST_DISP_SET_0;
				end
				OP_DISP_SET_MODE: begin
					amb_half_beat <= 1'b0;
					amb_err_acc <= 1'b0;
					sub_step <= 4'd0;
					st <= ST_MODE_RD;
				end
				OP_DISP_QUERY_STATE: begin
`ifdef SYNTH_KINTEX_ULTRASCALE
					rec_ts_lo_lat <= timestamp_lo;
					rec_ts_hi_lat <= timestamp_hi;
					rec_fc_lat <= cur_frame_count;
`else
					qstate_snap_ts_lo <= timestamp_lo;
					qstate_snap_ts_hi <= timestamp_hi;
					qstate_snap_fc <= cur_frame_count;
`endif
					d_ridx <= DC_I_STATUS;
					dc_wait_cnt <= 8'd2;
					st <= ST_QSTATE_RD;
				end
				OP_DISP_QUERY_MODES: begin
					qmodes_idx <= 2'd0;
					sub_step <= 4'd0;
					amb_err_acc <= 1'b0;
					st <= ST_QMODES_WR;
				end
				OP_DISP_EVENT_SETUP: begin
					for (di = 0; di < NUM_DC; di = di + 1) begin
						if ({29'd0, cur_did_eff} == di) begin
							if (ctrl_act_hflags[0]) begin
								ev_ring_en[di] <= 1'b1;
								ev_ring_pa[di] <= ctrl_act_pa0[ADDR_W-1:0];
								ev_cap_mask[di] <= ctrl_cap_mask_w;
							end else begin
								ev_ring_en[di] <= 1'b0;
								ev_cap_mask[di] <= 16'd0;
							end
							ev_enable_mask[di] <= ctrl_act_arg0[19:16];
							ev_irq_en[di] <= ctrl_act_arg0[20];
							ev_wptr[di] <= 16'd0;
							ev_ring_dma_err[di] <= 1'b0;
						end
					end
					comp_lat_val <= cur_ev_seq_next;
					sub_step <= 4'd0;
					st <= ST_COMP_STEP;
				end
				OP_DISP_I2C_XFER: begin
					if (HAS_I2C != 0) begin
						i2c_bytes_done <= 16'd0;
						i2c_buf_idx <= 16'd0;
						i2c_status_r <= 16'd0;
						i2c_step_id <= 3'd0;
						amb_err_acc <= 1'b0;
						sub_step <= 4'd0;
						if (ctrl_act_hflags[0]) begin
							st <= ST_I2C_DMA_RD;
						end else begin
							ctrl_i2c_started <= 1'b1;
							i2c_sub_st <= 3'd0;
							st <= ST_I2C_RUN;
						end
					end else begin
						ctrl_busy <= 1'b0;
						st <= ST_IDLE;
					end
				end
				default: begin
					ctrl_busy <= 1'b0;
					st <= ST_IDLE;
				end
				endcase
			end

			ST_DISP_SET_0: begin
				if (set_next_flags[1]) begin
					/* RESET == 1: applied before ENABLE */
					for (di = 0; di < NUM_DC; di = di + 1) begin
						if ({29'd0, cur_did_eff} == di) begin
							r_enable[di] <= 1'b0;
							r_test[di] <= 1'b0;
							has_image[di] <= 1'b0;
							has_cursor_image[di] <= 1'b0;
							cursor_visible[di] <= 1'b0;
							mode_valid[di] <= 1'b0;
`ifdef SYNTH_KINTEX_ULTRASCALE
							active_fb_base[di] <= {(ADDR_W-6){1'b0}};
							active_fb_stride[di] <= 26'd0;
`else
							active_fb_base[di] <= 64'd0;
							active_fb_stride[di] <= 32'd0;
`endif
							active_scanout_fmt[di] <= 8'd0;
							active_cursor_base[di] <= 64'd0;
							act_pclk_khz_q[di] <= 32'd0; act_hactive_q[di] <= 16'd0; act_hsync_start_q[di] <= 16'd0;
							act_hsync_end_q[di] <= 16'd0; act_htotal_q[di] <= 16'd0; act_vactive_q[di] <= 16'd0;
							act_vsync_start_q[di] <= 16'd0; act_vsync_end_q[di] <= 16'd0; act_vtotal_q[di] <= 16'd0;
							act_mode_flags_q[di] <= 32'd0; act_mode_id_q[di] <= 32'hFFFF_FFFF;
							if (boot_disp_active_q[di]) begin
								boot_disp_active_q[di] <= 1'b0;
								disp_takeover <= 1'b1;
							end
						end
					end
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_CURSOR_CTRL;
					d_wdata <= 32'd0; d_wmask <= 32'hFFFF_FFFF;
					sub_step <= 4'd0;
					st <= ST_DISP_SET_RST;
				end else if (set_next_flags[0]) begin
					/* ENABLE == 1 */
					if (!cur_mode_valid) begin
						comp_lat_val <= {1'b0, 7'd1, ctrl_act_comp_v[55:0]};	/* INVALID_STATE */
						sub_step <= 4'd0;
						st <= ST_COMP_STEP;
					end else begin
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								if (!r_enable[di])
									underflow_sticky[di] <= 1'b0;
								blank_clr_pend[di] <= 1'b0;
								r_test[di] <= set_next_flags[2];
								r_enable[di] <= 1'b1;
							end
						end
						d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_CTRL;
						d_wdata <= {21'd0, !cur_has_image && !set_next_flags[2], 4'd0, cur_active_dc_fmt, 1'b0, set_next_flags[2], 1'b0, 1'b1};
						d_wmask <= 32'hFFFF_FFFF;
						if (!cur_r_enable && cur_has_cursor_image && (HAS_CURSOR != 0)) begin
							dc_wait_cnt <= 8'd4;
							sub_step <= 4'd0;
							st <= ST_DISP_SET_CUR_LD;
						end else begin
							comp_lat_val <= {1'b0, 7'd0, ctrl_act_comp_v[55:0]};
							sub_step <= 4'd0;
							st <= ST_COMP_STEP;
						end
					end
				end else begin
					/* ENABLE == 0 */
					for (di = 0; di < NUM_DC; di = di + 1) begin
						if ({29'd0, cur_did_eff} == di) begin
							r_enable[di] <= 1'b0;
							r_test[di] <= set_next_flags[2];
							if (boot_disp_active_q[di]) begin
								boot_disp_active_q[di] <= 1'b0;
								disp_takeover <= 1'b1;
							end
						end
					end
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_CTRL;
					d_wdata <= {26'd0, cur_active_dc_fmt, 1'b0, set_next_flags[2], 1'b0, 1'b0};
					d_wmask <= 32'hFFFF_FFFF;
					dc_wait_cnt <= 8'd5;
					st <= ST_DISP_SET_EN0;
				end
			end

			ST_DISP_SET_RST: begin
				if (sub_step == 4'd0) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_CTRL;
					d_wdata <= 32'h0000_0002;	/* DC CTRL.RESET */
					d_wmask <= 32'hFFFF_FFFF;
					dc_wait_cnt <= 8'd40;
					sub_step <= 4'd1;
				end else if (dc_wait_cnt != 8'd0) begin
					dc_wait_cnt <= dc_wait_dec;
				end else if (cur_dc_idle) begin
					/* If ENABLE==1 was also set with RESET==1, fail ENABLE with INVALID_STATE */
					comp_lat_val <= {1'b0, set_next_flags[0] ? 7'd1 : 7'd0, ctrl_act_comp_v[55:0]};
					sub_step <= 4'd0;
					st <= ST_COMP_STEP;
				end
			end

			ST_DISP_SET_EN0: begin
				if (dc_wait_cnt != 8'd0) begin
					dc_wait_cnt <= dc_wait_dec;
				end else if (cur_dc_idle) begin
					comp_lat_val <= {1'b0, 7'd0, ctrl_act_comp_v[55:0]};
					sub_step <= 4'd0;
					st <= ST_COMP_STEP;
				end
			end

			ST_DISP_SET_CUR_LD: begin
				if (sub_step == 4'd0) begin
					if (dc_wait_cnt != 8'd0) begin
						dc_wait_cnt <= dc_wait_dec;
					end else begin
						d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_STG_BASE_HI;
						d_wdata <= cur_active_cursor_base[63:32]; d_wmask <= 32'hFFFF_FFFF;
						sub_step <= 4'd1;
					end
				end else if (sub_step == 4'd1) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_STG_META;
					d_wdata <= {27'd0, 1'b1, 1'b1, 1'b0, 2'd0};
					d_wmask <= 32'hFFFF_FFFF;
					sub_step <= 4'd2;
				end else if (sub_step == 4'd2) begin
					cur_dc_did <= cur_did_eff;
					cur_dc_busy <= 1'b1;
					cur_dc_internal <= 1'b1;
					flip_valid <= fn_dc_oh(cur_did_eff);
					flip_plane <= 1'b1;
					flip_base <= cur_active_cursor_base[31:0];
					sub_step <= 4'd3;
				end else if (!cur_dc_busy) begin
					comp_lat_val <= {1'b0, 7'd0, ctrl_act_comp_v[55:0]};
					sub_step <= 4'd0;
					st <= ST_COMP_STEP;
				end
			end

			/* ------------------------------------ 0x52 CMD_DISP_SET_MODE */
			ST_MODE_RD: begin
				if (disp_reset_wait) begin
					if (!ctrl_act_hflags[0]) begin
						for (di = 0; di < NUM_DC; di = di + 1)
							if ({29'd0, cur_did_eff} == di)
								mode_valid[di] <= 1'b0;
					end
`ifdef SYNTH_KINTEX_ULTRASCALE
					rec_pa_lat <= ctrl_act_pa0[ADDR_W-1:0];
`else
					rst_aux_pa <= ctrl_act_pa0;
`endif
					rst_from_active_ctrl <= 1'b1;
					sub_step <= 4'd0;
					st <= ST_RST_MODE_WR;
				end else if (sub_step == 4'd0) begin
					amb_mode <= AMB_RD_32L;
					amb_half_beat <= 1'b0;
					sub_step <= (LINE_BYTES == 64) ? 4'd2 : 4'd1;
					ret_st <= ST_MODE_RD;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd1) begin
					amb_cur_addr <= amb_add_s;
					amb_mode <= AMB_RD_32L;
					amb_half_beat <= 1'b1;
					sub_step <= 4'd2;
					ret_st <= ST_MODE_RD;
					st <= ST_AMB_REQ;
				end else begin
`ifdef SYNTH_KINTEX_ULTRASCALE
					md_invalid_desc_r <= md_invalid_desc;
					md_supported_r    <= md_supported;
					md_match0_r       <= md_match0;
					md_match1_r       <= md_match1;
					md_hfp_r          <= md_hfp;
					md_hsync_r        <= md_hsync;
					md_hbp_r          <= md_hbp;
					md_vfp_r          <= md_vfp;
					md_vsync_r        <= md_vsync;
					md_vbp_r          <= md_vbp;
`endif
					sub_step <= 4'd0;
					st <= ST_MODE_EVAL;
				end
			end

			ST_MODE_EVAL: begin
				amb_cur_addr <= ctrl_act_pa0[ADDR_W-1:0];
				if (disp_reset_wait) begin
					if (!ctrl_act_hflags[0]) begin
						for (di = 0; di < NUM_DC; di = di + 1)
							if ({29'd0, cur_did_eff} == di)
								mode_valid[di] <= 1'b0;
					end
`ifdef SYNTH_KINTEX_ULTRASCALE
					rec_pa_lat <= ctrl_act_pa0[ADDR_W-1:0];
`else
					rst_aux_pa <= ctrl_act_pa0;
`endif
					rst_from_active_ctrl <= 1'b1;
					sub_step <= 4'd0;
					st <= ST_RST_MODE_WR;
				end else if (amb_err_acc) begin
					for (di = 0; di < NUM_DC; di = di + 1) begin
						if ({29'd0, cur_did_eff} == di) begin
							pending_err_ev[di] <= 1'b1;
							pending_err_code[di] <= DISP_ERR_OUT_WR;	/* OUTPUT_WRITE */
						end
					end
					comp_lat_val <= {1'b0, 7'd1, ctrl_act_comp_v[55:0]};
					sub_step <= 4'd0;
					st <= ST_COMP_STEP;
				end else if (!ctrl_act_hflags[0] && cur_r_enable) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
					mode_wr_status <= 2'd2;	/* ENABLED */
					mode_wr_pclk <= 32'd0;
					mode_wr_id <= 2'd3;	/* 0xFFFF_FFFF */
`else
					mode_wr_status <= 32'd2;	/* ENABLED */
					mode_wr_pclk <= 32'd0;
					mode_wr_id <= 32'hFFFF_FFFF;
`endif
					comp_lat_val <= {1'b0, 7'd1, ctrl_act_comp_v[55:0]};	/* INVALID_STATE */
					amb_err_acc <= 1'b0;
					sub_step <= 4'd0;
					st <= ST_MODE_WR;
				end else if (md_invalid_desc_x) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
					mode_wr_status <= 2'd3;	/* INVALID_DESC */
					mode_wr_pclk <= 32'd0;
					mode_wr_id <= 2'd3;
`else
					mode_wr_status <= 32'd3;	/* INVALID_DESC */
					mode_wr_pclk <= 32'd0;
					mode_wr_id <= 32'hFFFF_FFFF;
`endif
					comp_lat_val <= {1'b0, 7'd0, ctrl_act_comp_v[55:0]};
					amb_err_acc <= 1'b0;
					sub_step <= 4'd0;
					st <= ST_MODE_WR;
				end else if (!md_supported_x) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
					mode_wr_status <= 2'd1;	/* UNSUPPORTED */
					mode_wr_pclk <= 32'd0;
					mode_wr_id <= 2'd3;
`else
					mode_wr_status <= 32'd1;	/* UNSUPPORTED */
					mode_wr_pclk <= 32'd0;
					mode_wr_id <= 32'hFFFF_FFFF;
`endif
					comp_lat_val <= {1'b0, 7'd0, ctrl_act_comp_v[55:0]};
					amb_err_acc <= 1'b0;
					sub_step <= 4'd0;
					st <= ST_MODE_WR;
				end else begin
					/* With FIXED_VGA lb_rdata is never written (0), so these are
					 * constants and trimmed. */
					md_prog_psel <= md_match1_ev;
					md_prog_hfp <= md_hfp_ev;
					md_prog_hs <= md_hsync_ev;
					md_prog_hbp <= md_hbp_ev;
					md_prog_vfp <= md_vfp_ev;
					md_prog_vs <= md_vsync_ev;
					md_prog_vbp <= md_vbp_ev;
					md_prog_flags <= md_flags[1:0];
`ifdef SYNTH_KINTEX_ULTRASCALE
					mode_wr_status <= 2'd0;	/* OK */
					mode_wr_pclk <= (FIXED_VGA != 0) ? VGA_PCLK_KHZ : md_pclk_khz;
					mode_wr_id <= (FIXED_VGA != 0 || md_match0_ev) ? 2'd0 : 2'd1;
`else
					mode_wr_status <= 32'd0;	/* OK */
					mode_wr_pclk <= (FIXED_VGA != 0) ? VGA_PCLK_KHZ : md_pclk_khz;
					mode_wr_id <= (FIXED_VGA != 0 || md_match0_ev) ? 32'd0 : 32'd1;
`endif
					comp_lat_val <= {1'b0, 7'd0, ctrl_act_comp_v[55:0]};
					if (!ctrl_act_hflags[0]) begin
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								mode_valid[di] <= 1'b1;
								act_pclk_khz_q[di] <= md_pclk_khz;
								act_hactive_q[di] <= md_hactive;
								act_hsync_start_q[di] <= md_hsync_start;
								act_hsync_end_q[di] <= md_hsync_end;
								act_htotal_q[di] <= md_htotal;
								act_vactive_q[di] <= md_vactive;
								act_vsync_start_q[di] <= md_vsync_start;
								act_vsync_end_q[di] <= md_vsync_end;
								act_vtotal_q[di] <= md_vtotal;
								act_mode_flags_q[di] <= md_flags;
								act_mode_id_q[di] <= md_match0_ev ? 32'd0 : 32'd1;
								if (boot_disp_active_q[di]) begin
									boot_disp_active_q[di] <= 1'b0;
									disp_takeover <= 1'b1;
								end
							end
						end
						sub_step <= 4'd0;
						if (FIXED_VGA != 0) begin
							/* The DC has the mode as constants: nothing to program. */
							amb_err_acc <= 1'b0;
							st <= ST_MODE_WR;
						end else begin
							st <= ST_MODE_PROG;
						end
					end else begin
						amb_err_acc <= 1'b0;
						sub_step <= 4'd0;
						st <= ST_MODE_WR;
					end
				end
			end

			ST_MODE_PROG: begin
				amb_cur_addr <= ctrl_act_pa0[ADDR_W-1:0];
				d_we <= fn_dc_oh(cur_did_eff);
				d_wmask <= 32'hFFFF_FFFF;
				case (sub_step)
				4'd0:  begin d_idx <= DC_I_FB_SIZE;  d_wdata <= {act_vactive, act_hactive}; sub_step <= 4'd1; end
				4'd1:  begin d_idx <= DC_I_TIMING_0; d_wdata <= {16'd0, act_hactive};       sub_step <= 4'd2; end
				4'd2:  begin d_idx <= DC_I_TIMING_1; d_wdata <= {16'd0, md_prog_hfp};       sub_step <= 4'd3; end
				4'd3:  begin d_idx <= DC_I_TIMING_2; d_wdata <= {16'd0, md_prog_hs};        sub_step <= 4'd4; end
				4'd4:  begin d_idx <= DC_I_TIMING_3; d_wdata <= {16'd0, md_prog_hbp};       sub_step <= 4'd5; end
				4'd5:  begin d_idx <= DC_I_TIMING_4; d_wdata <= {16'd0, act_vactive};       sub_step <= 4'd6; end
				4'd6:  begin d_idx <= DC_I_TIMING_5; d_wdata <= {16'd0, md_prog_vfp};       sub_step <= 4'd7; end
				4'd7:  begin d_idx <= DC_I_TIMING_6; d_wdata <= {16'd0, md_prog_vs};        sub_step <= 4'd8; end
				4'd8:  begin d_idx <= DC_I_TIMING_7; d_wdata <= {16'd0, md_prog_vbp};       sub_step <= 4'd9; end
				4'd9:  begin d_idx <= DC_I_SYNC_POL; d_wdata <= {30'd0, md_prog_flags[1:0]};sub_step <= 4'd10; end
				default: begin
					d_idx <= DC_I_PCLK_SEL;
					d_wdata <= {31'd0, md_prog_psel};
					amb_err_acc <= 1'b0;
					sub_step <= 4'd0;
					st <= ST_MODE_WR;
				end
				endcase
			end

			ST_MODE_WR: begin
				if (sub_step == 4'd0) begin
					/* Write actual_pclk_khz (+0x20) and mode_id (+0x24) first */
					amb_cur_addr <= amb_add_s;	/* mode_pa + 0x20 */
					amb_mode <= AMB_WR_DW2;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= mode_wr_pclk;
					amb_w_dw1 <= mode_wr_id;
`endif
					sub_step <= 4'd1;
					ret_st <= ST_MODE_WR;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd1) begin
					amb_cur_addr <= ctrl_act_pa0[ADDR_W-1:0];
					sub_step <= 4'd2;
				end else if (sub_step == 4'd2) begin
					/* Write status (+0x1C) LAST */
					amb_cur_addr <= amb_add_s;	/* mode_pa + 0x1C */
					amb_mode <= AMB_WR_DW1;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= mode_wr_status;
`endif
					sub_step <= 4'd3;
					ret_st <= ST_MODE_WR;
					st <= ST_AMB_REQ;
				end else begin
					if (amb_err_acc) begin
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								pending_err_ev[di] <= 1'b1;
								pending_err_code[di] <= DISP_ERR_OUT_WR;	/* OUTPUT_WRITE */
							end
						end
					end
					sub_step <= 4'd0;
					st <= ST_COMP_STEP;
				end
			end

			/* ------------------------------------ 0x53 CMD_DISP_QUERY_STATE */
			ST_QSTATE_RD: begin
				amb_cur_addr <= ctrl_act_pa0[ADDR_W-1:0];
				if (dc_wait_cnt != 8'd0) begin
					dc_wait_cnt <= dc_wait_dec;
				end else begin
					for (di = 0; di < NUM_DC; di = di + 1)
						if ({29'd0, cur_did_eff} == di)
							qstate_snap_conn[di] <= cur_d_rdata[28];
					amb_err_acc <= 1'b0;
					sub_step <= 4'd0;
					/* Pack lower 64 bytes of GhciDisplayState */
`ifdef SYNTH_KINTEX_ULTRASCALE
					lb_wbe_ev_r <= 1'b0;
`else
					lb_wdata[31:0]   <= 32'd128;	/* struct_bytes */
					lb_wdata[63:32]  <= {
						4'd0,
						cur_has_cursor_image,
						cur_has_image,
						cur_flip_rec_wr_err,
						((pri_rec_due && (pri_did_eff == cur_did_eff)) || (cur_rec_due && (curp_did_eff == cur_did_eff))),
						((cur_dc_busy && (curp_did_eff == cur_did_eff)) || ((rq_count != 4'd0) && (rq_did_eff == cur_did_eff))),
						((pri_dc_busy && (pri_did_eff == cur_did_eff)) || ((pq_count != 4'd0) && (pq_did_eff == cur_did_eff))),
						(cur_d_rdata[1] || cur_underflow_sticky),
						cur_d_rdata[28],
						cur_cursor_visible,
						(cur_r_enable || !cur_dc_idle),
						cur_r_test,
						cur_r_enable,
						16'd0
					};
					lb_wdata[95:64]  <= {29'd0, cur_did_eff};	/* display_id */
					lb_wdata[127:96] <= {14'd0, cur_ev_ring_dma_err, cur_ev_ring_en, 5'd0, cur_did_eff, cur_active_scanout_fmt};
					lb_wdata[159:128]<= qstate_snap_fc;
					lb_wdata[191:160]<= {16'd0, 4'd0, cur_d_rdata[27:16]};
					lb_wdata[223:192]<= cur_last_flip_cookie_pri;
					lb_wdata[255:224]<= cur_last_flip_cookie_cur;
					lb_wdata[287:256]<= cur_has_image ? cur_active_fb_base[31:0]  : 32'd0;
					lb_wdata[319:288]<= cur_has_image ? cur_active_fb_base[63:32] : 32'd0;
					lb_wdata[351:320]<= cur_has_image ? cur_active_fb_stride      : 32'd0;
					lb_wdata[383:352]<= cur_active_cursor_pos;
					lb_wdata[415:384]<= cur_last_event_seq[31:0];
					lb_wdata[447:416]<= cur_last_event_seq[63:32];
					lb_wdata[479:448]<= qstate_snap_ts_lo;
					lb_wdata[511:480]<= qstate_snap_ts_hi;
					lb_wbe <= 64'hFFFF_FFFF_FFFF_FFFF;
`endif
					st <= ST_QSTATE_WR;
				end
			end

			ST_QSTATE_WR: begin
				if (sub_step == 4'd0) begin
					amb_mode <= AMB_WR_32L;
					amb_half_beat <= 1'b0;
					sub_step <= (LINE_BYTES == 64) ? 4'd2 : 4'd1;
					ret_st <= ST_QSTATE_WR;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd1) begin
					amb_cur_addr <= amb_add_s;	/* +32 */
					amb_mode <= AMB_WR_32L;
					amb_half_beat <= 1'b1;
					sub_step <= 4'd2;
					ret_st <= ST_QSTATE_WR;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd2) begin
					/* Pack upper 64 bytes: embedded GhciDisplayModeDesc */
					amb_cur_addr <= ctrl_act_pa0[ADDR_W-1:0];
`ifdef SYNTH_KINTEX_ULTRASCALE
					lb_wbe_ev_r <= 1'b0;
`else
					lb_wdata[31:0]   <= 32'd64;
					lb_wdata[63:32]  <= cur_mode_valid ? act_pclk_khz : 32'd0;
					lb_wdata[95:64]  <= cur_mode_valid ? {act_hsync_start, act_hactive} : 32'd0;
					lb_wdata[127:96] <= cur_mode_valid ? {act_htotal, act_hsync_end} : 32'd0;
					lb_wdata[159:128]<= cur_mode_valid ? {act_vsync_start, act_vactive} : 32'd0;
					lb_wdata[191:160]<= cur_mode_valid ? {act_vtotal, act_vsync_end} : 32'd0;
					lb_wdata[223:192]<= cur_mode_valid ? act_mode_flags : 32'd0;
					lb_wdata[255:224]<= 32'd0;	/* status */
					lb_wdata[287:256]<= cur_mode_valid ? act_pclk_khz : 32'd0;
					lb_wdata[319:288]<= cur_mode_valid ? act_mode_id : 32'hFFFF_FFFF;
					lb_wdata[511:320]<= 192'd0;
					lb_wbe <= 64'hFFFF_FFFF_FFFF_FFFF;
`endif
					sub_step <= 4'd3;
				end else if (sub_step == 4'd3) begin
					/* amb_add_b for sub_step==3 -> +64, wait let's check amb_add_b! */
					amb_cur_addr <= amb_add_s;	/* dst_pa + 64 */
					amb_mode <= AMB_WR_32L;
					amb_half_beat <= 1'b0;
					sub_step <= (LINE_BYTES == 64) ? 4'd5 : 4'd4;
					ret_st <= ST_QSTATE_WR;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd4) begin
					amb_cur_addr <= amb_add_s;	/* +32 => +96 */
					amb_mode <= AMB_WR_32L;
					amb_half_beat <= 1'b1;
					sub_step <= 4'd5;
					ret_st <= ST_QSTATE_WR;
					st <= ST_AMB_REQ;
				end else begin
					if (amb_err_acc) begin
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								pending_err_ev[di] <= 1'b1;
								pending_err_code[di] <= DISP_ERR_OUT_WR;	/* OUTPUT_WRITE */
							end
						end
					end
					comp_lat_val <= {1'b0, 7'd0, ctrl_act_comp_v[55:0]};
					sub_step <= 4'd0;
					st <= ST_COMP_STEP;
				end
			end

			/* ------------------------------------ 0x55 CMD_DISP_QUERY_MODES */
			ST_QMODES_WR: begin
				if (sub_step == 4'd0) begin
					amb_cur_addr <= qm_blk_addr;
`ifdef SYNTH_KINTEX_ULTRASCALE
					lb_wbe_ev_r <= 1'b0;
`else
					lb_wbe <= 64'hFFFF_FFFF_FFFF_FFFF;
					if (qmodes_idx == 2'd0) begin
						lb_wdata <= {448'd0, qm_ret_modes, TOTAL_MODES};
					end else begin
						lb_wdata <= {
							192'd0,
							qm_sel_w[223:192],	/* mode_id */
							qm_sel_w[31:0],		/* actual_pclk_khz */
							32'd0,			/* status = 0 */
							qm_sel_w[191:160],	/* flags */
							qm_sel_w[159:144], qm_sel_w[143:128],
							qm_sel_w[127:112], qm_sel_w[111:96],
							qm_sel_w[95:80],   qm_sel_w[79:64],
							qm_sel_w[63:48],   qm_sel_w[47:32],
							qm_sel_w[31:0],
							32'd64
						};
					end
`endif
					amb_mode <= AMB_WR_32L;
					amb_half_beat <= 1'b0;
					sub_step <= (LINE_BYTES == 64) ? 4'd2 : 4'd1;
					ret_st <= ST_QMODES_WR;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd1) begin
					amb_cur_addr <= amb_add_s;	/* +32 */
					amb_mode <= AMB_WR_32L;
					amb_half_beat <= 1'b1;
					sub_step <= 4'd2;
					ret_st <= ST_QMODES_WR;
					st <= ST_AMB_REQ;
				end else begin
					if ((qmodes_idx == 2'd0 && qm_arg0_nz) ||
					    (qmodes_idx == 2'd1 && (DC_TEST_MODE == 0) && (FIXED_VGA == 0) && qm_arg0_ge2)) begin
						qmodes_idx <= (qmodes_idx == 2'd0) ? 2'd1 : 2'd2;
						sub_step <= 4'd0;
					end else begin
						if (amb_err_acc) begin
							for (di = 0; di < NUM_DC; di = di + 1) begin
								if ({29'd0, cur_did_eff} == di) begin
									pending_err_ev[di] <= 1'b1;
									pending_err_code[di] <= DISP_ERR_OUT_WR;	/* OUTPUT_WRITE */
								end
							end
						end
						comp_lat_val <= {1'b0, 7'd0, ctrl_act_comp_v[55:0]};
						sub_step <= 4'd0;
						st <= ST_COMP_STEP;
					end
				end
			end

			/* ------------------------------------ Event Status Read & Ring Writer */
			ST_EV_RD_STAT: begin
				if (dc_wait_cnt != 8'd0) begin
					dc_wait_cnt <= dc_wait_dec;
				end else begin
					for (di = 0; di < NUM_DC; di = di + 1) begin
						if ({29'd0, cur_did_eff} == di) begin
							qstate_snap_conn[di] <= cur_d_rdata[28];
							if (ev_latch_hotplug[di]) begin
								ev_latch_hotplug[di] <= 1'b0;
								if (ev_ring_en[di] && ev_enable_mask[di][1]) begin
									ev_pend_hotplug[di] <= 1'b1;
`ifndef SYNTH_KINTEX_ULTRASCALE
									ev_hp_fc[di] <= cur_frame_count;
									ev_hp_ts_lo[di] <= timestamp_lo;
									ev_hp_ts_hi[di] <= timestamp_hi;
`endif
								end
							end
							if (ev_pend_dc_err_chk[di]) begin
								ev_pend_dc_err_chk[di] <= 1'b0;
								if (cur_d_rdata[3]) begin
									if (ev_ring_en[di] && ev_enable_mask[di][3]) begin
										ev_pend_err[di] <= 1'b1;
`ifndef SYNTH_KINTEX_ULTRASCALE
										ev_er_fc[di] <= cur_frame_count;
										ev_er_ts_lo[di] <= timestamp_lo;
										ev_er_ts_hi[di] <= timestamp_hi;
`endif
										ev_er_payload[di] <= DISP_ERR_SCANOUT;	/* SCANOUT_READ */
									end
								end
								if (cur_d_rdata[1]) begin
									underflow_sticky[di] <= 1'b1;
									if (ev_ring_en[di] && ev_enable_mask[di][2] && !cp_faulted) begin
										ev_pend_underflow[di] <= 1'b1;
`ifndef SYNTH_KINTEX_ULTRASCALE
										ev_uf_fc[di] <= cur_frame_count;
										ev_uf_ts_lo[di] <= timestamp_lo;
										ev_uf_ts_hi[di] <= timestamp_hi;
`endif
									end
								end
							end
						end
					end
					if (cur_ev_pend_dc_err_chk && (cur_d_rdata[3] || cur_d_rdata[1])) begin
						d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_STATUS;
						d_wdata <= {28'd0, cur_d_rdata[3], 1'b0, cur_d_rdata[1], 1'b0};
						d_wmask <= 32'h0000_000A;
					end
					st <= ST_IDLE;
				end
			end

			ST_EV_WR: begin
				if (sub_step == 4'd0) begin
					/* Beat 1: +0x08..+0x1F (24B) BEFORE seq */
					amb_cur_addr <= ev_slot_addr;
					amb_err_acc <= 1'b0;
`ifndef SYNTH_KINTEX_ULTRASCALE
					lb_wdata[255:0] <= {
						ev_cur_payload,
						ev_cur_fc,
						{29'd0, cur_did_eff},	/* display_id */
						{29'd0, ev_cur_kind},
						ev_cur_ts_hi,
						ev_cur_ts_lo,
						64'd0
					};
					lb_wbe[31:0] <= 32'hFFFF_FF00;
`endif
					amb_mode <= AMB_WR_32L;
					amb_half_beat <= (LINE_BYTES == 64) ? 1'b1 : 1'b0;
					sub_step <= 4'd1;
					ret_st <= ST_EV_WR;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd1) begin
					/* Beat 2: +0x00..+0x07 (seq) LAST */
					amb_mode <= AMB_WR_DW2;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= cur_ev_seq_next[31:0];
					amb_w_dw1 <= cur_ev_seq_next[63:32];
`endif
					sub_step <= 4'd2;
					ret_st <= ST_EV_WR;
					st <= ST_AMB_REQ;
				end else begin
					if (amb_err_acc) begin
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								ev_ring_dma_err[di] <= 1'b1;
								ev_ring_en[di] <= 1'b0;
							end
						end
					end else begin
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								last_event_seq[di] <= cur_ev_seq_next;
								ev_seq_lo_all1_r[di] <= &cur_ev_seq_next[31:0];
`ifndef SYNTH_KINTEX_ULTRASCALE
								ev_seq_next[di] <= {ev_seq_inc_hi, ev_seq_inc_lo};
`endif
								ev_wptr[di] <= ev_wptr_inc & cur_ev_cap_mask;
							end
						end
						if (cur_ev_irq_en)
							disp_irq <= 1'b1;
					end
					sub_step <= 4'd0;
					st <= ST_IDLE;
				end
			end

			/* ------------------------------------ 0x57 CMD_DISP_I2C_XFER */
			ST_I2C_DMA_RD: begin
				if (HAS_I2C == 0) begin
					st <= ST_IDLE;
				end else if (disp_reset_wait) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
					rec_pa_lat <= ctrl_act_pa0[ADDR_W-1:0];
`else
					rst_aux_pa <= ctrl_act_pa0;
`endif
					rst_from_active_ctrl <= 1'b1;
					sub_step <= 4'd0;
					st <= ST_RST_I2C_WR;
				end else if (sub_step == 4'd0) begin
					/* Advance amb_cur_addr by +4 to reach buf_pa + 4 */
					amb_cur_addr <= amb_add_s;
					sub_step <= 4'd1;
				end else if (sub_step == 4'd1) begin
					amb_mode <= AMB_RD_DW1;
					sub_step <= 4'd2;
`ifdef SYNTH_KINTEX_ULTRASCALE
					i2c_dma_rd_last_r <= (i2c_buf_idx_p4 >= ctrl_act_arg1[15:0]);
`endif
					ret_st <= ST_I2C_DMA_RD;
					st <= ST_AMB_REQ;
				end else begin
					i2c_bw4 <= 1'b1;
					i2c_bw4_a <= i2c_buf_idx[7:2];
					i2c_bw4_d <= amb_r_dw0;
`ifdef SYNTH_KINTEX_ULTRASCALE
					if (i2c_dma_rd_last_r) begin
`else
					if (i2c_buf_idx_p4 >= ctrl_act_arg1[15:0]) begin
`endif
						ctrl_i2c_started <= 1'b1;
						i2c_step_id <= 3'd0;
						i2c_sub_st <= 3'd0;
						st <= ST_I2C_RUN;
					end else begin
						i2c_buf_idx <= i2c_buf_idx_p4;
						amb_cur_addr <= amb_add_s;
						sub_step <= 4'd1;
					end
				end
			end

			ST_I2C_RUN: begin
				i2c_last_byte_r <= (i2c_bytes_done_inc == ctrl_act_arg1[15:0]);
				/* Command generator + atg_dc_i2c handshake (runs through STOP even if FAULTED/RESET) */
				if (i2c_sub_st == 3'd0) begin
					/* Pick next I2C bus phase */
					case (i2c_step_id)
					3'd0: begin
						if (ctrl_act_hflags[2]) begin
							i2c_tx_byte <= 8'h60;	/* E-DDC segment pointer addr (0x30 << 1) */
							i2c_cmd_bits <= 5'b00101;	/* START + WRITE */
							i2c_is_rd_byte <= 1'b0; i2c_is_wr_data <= 1'b0; i2c_need_stop <= 1'b0;
							i2c_sub_st <= 3'd1;
						end else begin
							i2c_step_id <= 3'd2;
						end
					end
					3'd1: begin
						i2c_tx_byte <= ctrl_act_arg0[23:16];	/* segment */
						i2c_cmd_bits <= 5'b00100;		/* WRITE */
						i2c_is_rd_byte <= 1'b0; i2c_is_wr_data <= 1'b0; i2c_need_stop <= 1'b0;
						i2c_sub_st <= 3'd1;
					end
					3'd2: begin
						if (ctrl_act_hflags[1]) begin
							i2c_tx_byte <= {ctrl_act_arg0[6:0], 1'b0};	/* slave + W */
							i2c_cmd_bits <= 5'b00101;			/* START + WRITE */
							i2c_is_rd_byte <= 1'b0; i2c_is_wr_data <= 1'b0; i2c_need_stop <= 1'b0;
							i2c_sub_st <= 3'd1;
						end else begin
							i2c_step_id <= 3'd4;
						end
					end
					3'd3: begin
						i2c_tx_byte <= ctrl_act_arg0[15:8];	/* reg_offset */
						i2c_cmd_bits <= 5'b00100;		/* WRITE */
						i2c_is_rd_byte <= 1'b0; i2c_is_wr_data <= 1'b0; i2c_need_stop <= 1'b0;
						i2c_sub_st <= 3'd1;
					end
					3'd4: begin
						if (ctrl_act_hflags[0] && ctrl_act_hflags[1]) begin
							i2c_step_id <= 3'd5;
						end else begin
							i2c_tx_byte <= {ctrl_act_arg0[6:0], !ctrl_act_hflags[0]};
							i2c_cmd_bits <= 5'b00101;	/* START + WRITE */
							i2c_is_rd_byte <= 1'b0; i2c_is_wr_data <= 1'b0; i2c_need_stop <= 1'b0;
							i2c_sub_st <= 3'd1;
						end
					end
					3'd5: begin
						if (ctrl_act_hflags[0]) begin
							i2c_tx_byte <= i2c_rd1;
							i2c_cmd_bits <= {3'b001, (i2c_bytes_done_inc == ctrl_act_arg1[15:0]), 1'b0};
							i2c_is_rd_byte <= 1'b0; i2c_is_wr_data <= 1'b1; i2c_need_stop <= 1'b0;
							i2c_sub_st <= 3'd1;
						end else begin
							i2c_cmd_bits <= {
								!(i2c_bytes_done_inc == ctrl_act_arg1[15:0]),	/* ACK */
								1'b1,						/* READ */
								1'b0,
								(i2c_bytes_done_inc == ctrl_act_arg1[15:0]),	/* STOP */
								1'b0
							};
							i2c_is_rd_byte <= 1'b1; i2c_is_wr_data <= 1'b0; i2c_need_stop <= 1'b0;
							i2c_sub_st <= 3'd2;
						end
					end
					3'd6: begin
						/* STOP-only release after NACK */
						i2c_cmd_bits <= 5'b00010;
						i2c_is_rd_byte <= 1'b0; i2c_is_wr_data <= 1'b0; i2c_need_stop <= 1'b1;
						i2c_sub_st <= 3'd2;
					end
					default: begin
						/* i2c_step_id == 3'd7: wait in ST_IDLE until !cp_halted && !cp_faulted && !disp_reset_wait */
						st <= ST_IDLE;
					end
					endcase
				end else if (i2c_sub_st == 3'd1) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_I2C_DATA;
					d_wdata <= {24'd0, i2c_tx_byte}; d_wmask <= 32'hFFFF_FFFF;
					i2c_sub_st <= 3'd2;
				end else if (i2c_sub_st == 3'd2) begin
					d_we <= fn_dc_oh(cur_did_eff); d_idx <= DC_I_I2C_CTRL;
					d_wdata <= {27'd0, i2c_cmd_bits}; d_wmask <= 32'hFFFF_FFFF;
					dc_wait_cnt <= 8'd4;
					i2c_sub_st <= 3'd3;
				end else if (i2c_sub_st == 3'd3) begin
					if (dc_wait_cnt != 8'd0) begin
						dc_wait_cnt <= dc_wait_dec;
					end else begin
						d_ridx <= DC_I_I2C_STATUS;
						dc_wait_cnt <= 8'd2;
						i2c_sub_st <= 3'd4;
					end
				end else if (i2c_sub_st == 3'd4) begin
					if (dc_wait_cnt != 8'd0) begin
						dc_wait_cnt <= dc_wait_dec;
					end else if (cur_d_rdata[0]) begin
						dc_wait_cnt <= 8'd2;
					end else if (cur_d_rdata[2]) begin
						i2c_status_r <= 16'd3;	/* TIMEOUT */
						i2c_step_id <= 3'd7;
						i2c_sub_st <= 3'd0;
					end else if (cur_d_rdata[3]) begin
						i2c_status_r <= 16'd2;	/* BUS_ERROR */
						i2c_step_id <= 3'd7;
						i2c_sub_st <= 3'd0;
					end else if (i2c_need_stop) begin
						i2c_step_id <= 3'd7;
						i2c_sub_st <= 3'd0;
					end else if (cur_d_rdata[1]) begin
						i2c_status_r <= 16'd1;	/* NACK */
						if (i2c_cmd_bits[1]) begin
							i2c_step_id <= 3'd7;
						end else begin
							i2c_step_id <= 3'd6;	/* issue STOP */
						end
						i2c_sub_st <= 3'd0;
					end else if (i2c_is_rd_byte) begin
						d_ridx <= DC_I_I2C_DATA;
						dc_wait_cnt <= 8'd2;
						i2c_sub_st <= 3'd5;
					end else begin
						if (i2c_is_wr_data)
							i2c_bytes_done <= i2c_bytes_done_inc;
						if (i2c_step_id == 3'd5) begin
							if (i2c_last_byte_r)
								i2c_step_id <= 3'd7;
						end else begin
							i2c_step_id <= fn_inc3(i2c_step_id);
						end
						i2c_sub_st <= 3'd0;
					end
				end else if (i2c_sub_st == 3'd5) begin
					if (dc_wait_cnt != 8'd0) begin
						dc_wait_cnt <= dc_wait_dec;
					end else begin
						i2c_bw1 <= 1'b1;
						i2c_bw1_a <= i2c_bytes_done[7:0];
						i2c_bw1_d <= cur_d_rdata[7:0];
						i2c_bytes_done <= i2c_bytes_done_inc;
						if (i2c_last_byte_r)
							i2c_step_id <= 3'd7;
						i2c_sub_st <= 3'd0;
					end
				end
			end

			ST_I2C_DMA_WR: begin
				if (HAS_I2C == 0) begin
					st <= ST_IDLE;
				end else if (sub_step == 4'd0) begin
					amb_cur_addr <= amb_add_s;	/* buf_pa + 4 */
					sub_step <= 4'd1;
				end else if (sub_step == 4'd1) begin
					amb_mode <= AMB_WR_VAR4;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= i2c_rd4;
`endif
					if (i2c_rem_bytes >= 16'd4)
						amb_byte_be <= 4'b1111;
					else if (i2c_rem_bytes == 16'd3)
						amb_byte_be <= 4'b0111;
					else if (i2c_rem_bytes == 16'd2)
						amb_byte_be <= 4'b0011;
					else
						amb_byte_be <= 4'b0001;
					sub_step <= 4'd2;
`ifdef SYNTH_KINTEX_ULTRASCALE
					i2c_dma_last_r <= (i2c_buf_idx_p4 >= i2c_bytes_done);
`endif
					ret_st <= ST_I2C_DMA_WR;
					st <= ST_AMB_REQ;
				end else begin
`ifdef SYNTH_KINTEX_ULTRASCALE
					if (i2c_dma_last_r) begin
`else
					if (i2c_buf_idx_p4 >= i2c_bytes_done) begin
`endif
						sub_step <= 4'd0;
						st <= ST_I2C_HDR_WR;
					end else begin
						i2c_buf_idx <= i2c_buf_idx_p4;
						amb_cur_addr <= amb_add_s;
						sub_step <= 4'd1;
					end
				end
			end

			ST_I2C_HDR_WR: begin
				if (sub_step == 4'd0) begin
					amb_cur_addr <= ctrl_act_pa0[ADDR_W-1:0];
					amb_mode <= AMB_WR_DW1;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= {i2c_bytes_done, i2c_status_r};
`endif
					sub_step <= 4'd1;
					ret_st <= ST_I2C_HDR_WR;
					st <= ST_AMB_REQ;
				end else begin
					if (amb_err_acc) begin
						for (di = 0; di < NUM_DC; di = di + 1) begin
							if ({29'd0, cur_did_eff} == di) begin
								pending_err_ev[di] <= 1'b1;
								pending_err_code[di] <= DISP_ERR_OUT_WR;	/* OUTPUT_WRITE */
							end
						end
					end
					comp_lat_val <= {1'b0, 7'd0, ctrl_act_comp_v[55:0]};
					sub_step <= 4'd0;
					st <= ST_COMP_STEP;
				end
			end

			/* ------------------------------------ CTRL.RESET Queue Cancellation */
			ST_RST_SCAN: begin
				if (ctrl_busy && !ctrl_i2c_started) begin
					cur_disp_id <= ctrl_did_eff;
					ctrl_busy <= 1'b0;
					comp_src_kind <= 2'd1;
					comp_lat_pa <= ctrl_act_comp_pa;
					comp_lat_en <= ctrl_act_hflags[8];
					comp_lat_irq <= ctrl_act_hflags[9];
					comp_lat_val <= (ctrl_act_op == OP_DISP_EVENT_SETUP) ?
						64'h8000_0000_0000_0000 : (ctrl_act_comp_v | 64'h8000_0000_0000_0000);
					if (ctrl_act_op == OP_DISP_SET_MODE) begin
						if (!ctrl_act_hflags[0]) begin
							for (di = 0; di < NUM_DC; di = di + 1)
								if ({29'd0, ctrl_did_eff} == di)
									mode_valid[di] <= 1'b0;
						end
`ifdef SYNTH_KINTEX_ULTRASCALE
						rec_pa_lat <= ctrl_act_pa0[ADDR_W-1:0];
`else
						rst_aux_pa <= ctrl_act_pa0;
`endif
						rst_from_active_ctrl <= 1'b1;
						sub_step <= 4'd0;
						st <= ST_RST_MODE_WR;
					end else if ((HAS_I2C != 0) && (ctrl_act_op == OP_DISP_I2C_XFER)) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
						rec_pa_lat <= ctrl_act_pa0[ADDR_W-1:0];
`else
						rst_aux_pa <= ctrl_act_pa0;
`endif
						rst_from_active_ctrl <= 1'b1;
						sub_step <= 4'd0;
						st <= ST_RST_I2C_WR;
					end else begin
						sub_step <= 4'd0;
						st <= ST_COMP_STEP;
					end
				end else if (cq_count != 4'd0) begin
					cur_disp_id <= cq_did_eff;
					comp_src_kind <= 2'd1;
					comp_lat_pa <= cq_comp_pa_h;
					comp_lat_en <= cq_hflags_h[8];
					comp_lat_irq <= cq_hflags_h[9];
					comp_lat_val <= (cq_op_h == OP_DISP_EVENT_SETUP) ?
						64'h8000_0000_0000_0000 : (cq_comp_v_h | 64'h8000_0000_0000_0000);
					if (cq_op_h == OP_DISP_SET_MODE) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
						rec_pa_lat <= cq_pa0_h[ADDR_W-1:0];
`else
						rst_aux_pa <= cq_pa0_h;
`endif
						rst_from_active_ctrl <= 1'b0;
						sub_step <= 4'd0;
						st <= ST_RST_MODE_WR;
					end else if ((HAS_I2C != 0) && (cq_op_h == OP_DISP_I2C_XFER)) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
						rec_pa_lat <= cq_pa0_h[ADDR_W-1:0];
`else
						rst_aux_pa <= cq_pa0_h;
`endif
						rst_from_active_ctrl <= 1'b0;
						sub_step <= 4'd0;
						st <= ST_RST_I2C_WR;
					end else begin
						sub_step <= 4'd0;
						st <= ST_COMP_STEP;
					end
				end else if (pq_count != 4'd0) begin
					cur_disp_id <= pq_did_eff;
					for (di = 0; di < NUM_DC; di = di + 1)
						if ({29'd0, pq_did_eff} == di)
							last_flip_cookie_pri[di] <= {1'b1, pq_val_h};
					if (pq_fflags_h[3]) begin
						rec_irq_en_lat <= pq_fflags_h[5];
						rec_val_lat <= {1'b1, pq_val_h};
						rec_fc_lat <= pq_frame_count;
						rec_ts_lo_lat <= timestamp_lo;
						rec_ts_hi_lat <= timestamp_hi;
`ifdef SYNTH_KINTEX_ULTRASCALE
						rec_pa_lat <= pq_rec_pa_h[ADDR_W-1:0];
`else
						rec_pa_lat <= pq_rec_pa_h;
`endif
						amb_err_acc <= 1'b0;
						sub_step <= 4'd0;
						st <= ST_RST_FLIP_WR;
					end
				end else if (rq_count != 4'd0) begin
					cur_disp_id <= rq_did_eff;
					if (!rq_is_set_h) begin
						for (di = 0; di < NUM_DC; di = di + 1)
							if ({29'd0, rq_did_eff} == di)
								last_flip_cookie_cur[di] <= {1'b1, rq_val_h};
						if (rq_fflags_h[3]) begin
							rec_irq_en_lat <= rq_fflags_h[5];
							rec_val_lat <= {1'b1, rq_val_h};
							rec_fc_lat <= rq_frame_count;
							rec_ts_lo_lat <= timestamp_lo;
							rec_ts_hi_lat <= timestamp_hi;
`ifdef SYNTH_KINTEX_ULTRASCALE
							rec_pa_lat <= rq_rec_pa_h[ADDR_W-1:0];
`else
							rec_pa_lat <= rq_rec_pa_h;
`endif
							amb_err_acc <= 1'b0;
							sub_step <= 4'd0;
							st <= ST_RST_FLIP_WR;
						end
					end
				end else begin
					reset_cancel_done <= 1'b1;
					st <= ST_IDLE;
				end
			end

			ST_RST_FLIP_WR: begin
				if (sub_step == 4'd0) begin
					amb_cur_addr <= rec_pa_lat[ADDR_W-1:0];
					sub_step <= 4'd1;
				end else if (sub_step == 4'd1) begin
					amb_cur_addr <= amb_add_s;	/* +8 */
					amb_mode <= AMB_WR_DW2;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= rec_ts_lo_lat;
					amb_w_dw1 <= rec_ts_hi_lat;
`endif
					sub_step <= 4'd2;
					ret_st <= ST_RST_FLIP_WR;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd2) begin
					amb_cur_addr <= rec_pa_lat[ADDR_W-1:0];
					sub_step <= 4'd3;
				end else if (sub_step == 4'd3) begin
					amb_cur_addr <= amb_add_s;	/* +4 */
					amb_mode <= AMB_WR_DW1;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= rec_fc_lat;
`endif
					sub_step <= 4'd4;
					ret_st <= ST_RST_FLIP_WR;
					st <= ST_AMB_REQ;
				end else if (sub_step == 4'd4) begin
					amb_cur_addr <= rec_pa_lat[ADDR_W-1:0];	/* +0 LAST */
					amb_mode <= AMB_WR_DW1;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= rec_val_lat;
`endif
					sub_step <= 4'd5;
					ret_st <= ST_RST_FLIP_WR;
					st <= ST_AMB_REQ;
				end else begin
					if (amb_err_acc) begin
						for (di = 0; di < NUM_DC; di = di + 1)
							if ({29'd0, cur_did_eff} == di)
								flip_rec_wr_err[di] <= 1'b1;
					end else if (rec_irq_en_lat) begin
						ev_flip <= 1'b1;
						disp_irq <= 1'b1;
					end
					sub_step <= 4'd0;
					st <= ST_RST_SCAN;
				end
			end

			ST_RST_MODE_WR: begin
				if (sub_step == 4'd0) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
					amb_cur_addr <= rec_pa_lat[ADDR_W-1:0];
`else
					amb_cur_addr <= rst_aux_pa[ADDR_W-1:0];
`endif
					sub_step <= 4'd1;
				end else if (sub_step == 4'd1) begin
					amb_cur_addr <= amb_add_s;	/* +0x1C */
					amb_mode <= AMB_WR_DW1;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= 32'd4;		/* CANCELLED */
`endif
					sub_step <= 4'd2;
					ret_st <= ST_RST_MODE_WR;
					st <= ST_AMB_REQ;
				end else begin
					if (rst_from_active_ctrl) begin
						ctrl_busy <= 1'b0;
						comp_lat_val <= ctrl_act_comp_v | 64'h8000_0000_0000_0000;
					end
					comp_src_kind <= 2'd1;
					sub_step <= 4'd0;
					st <= ST_COMP_STEP;
				end
			end

			ST_RST_I2C_WR: begin
				if (HAS_I2C == 0) begin
					st <= ST_IDLE;
				end else if (sub_step == 4'd0) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
					amb_cur_addr <= rec_pa_lat[ADDR_W-1:0];
`else
					amb_cur_addr <= rst_aux_pa[ADDR_W-1:0];
`endif
					amb_mode <= AMB_WR_DW1;
`ifndef SYNTH_KINTEX_ULTRASCALE
					amb_w_dw0 <= 32'd4;		/* status=4 CANCELLED, bytes_done=0 */
`endif
					sub_step <= 4'd1;
					ret_st <= ST_RST_I2C_WR;
					st <= ST_AMB_REQ;
				end else begin
					if (rst_from_active_ctrl) begin
						ctrl_busy <= 1'b0;
						comp_lat_val <= ctrl_act_comp_v | 64'h8000_0000_0000_0000;
					end
					comp_src_kind <= 2'd1;
					sub_step <= 4'd0;
					st <= ST_COMP_STEP;
				end
			end

			default: st <= ST_IDLE;
			endcase

			/* ------------------------------------ DSQ Enqueue & Pop Updates */
			if (do_enq)
				enq_seq <= enq_seq_inc;

			/* Control queue */
			if (do_enq && enq_is_ctl)
				cq_tail <= fn_inc_dsq(cq_tail);
			if (pop_cq)
				cq_head <= fn_inc_dsq(cq_head);
			cq_count <= cq_count_n;
			cq_has_space_r <= (cq_count_n < DSQ_DEPTH);

			/* Primary queue */
			if (do_enq && enq_is_pri)
				pq_tail <= fn_inc_dsq(pq_tail);
			if (pop_pq)
				pq_head <= fn_inc_dsq(pq_head);
			pq_count <= pq_count_n;
			pq_has_space_r <= (pq_count_n < DSQ_DEPTH);

			/* Cursor queue: without the cursor plane its pointers stay 0, so it and
			 * the states that serve it are constant and trimmed. */
			if (HAS_CURSOR != 0) begin
				if (do_enq && enq_is_cur)
					rq_tail <= fn_inc3(rq_tail);
				if (pop_rq)
					rq_head <= fn_inc3(rq_head);
				rq_count <= rq_count_n;
				rq_has_space_r <= (rq_count_n < 4'd8);
			end
		end
	end

`ifdef SYNTH_KINTEX_ULTRASCALE
	/* Write-before-read datapath registers without async reset. */
	integer dp_i;
	always @(posedge clk) begin
		for (dp_i = 0; dp_i < NUM_DC; dp_i = dp_i + 1) begin
			if (!disp_reset_pulse && !cp_faulted && dc_ev[dp_i*3 + 0] &&
			    ev_ring_en[dp_i] && ev_enable_mask[dp_i][0] && !cp_halted && !disp_reset_wait) begin
				ev_vs_fc[dp_i]    <= frame_count[dp_i*32 +: 32];
				ev_vs_ts_lo[dp_i] <= timestamp_lo;
				ev_vs_ts_hi[dp_i] <= timestamp_hi;
			end
			if ((st == ST_EV_RD_STAT) && (dc_wait_cnt == 8'd0) && ({29'd0, cur_did_eff} == dp_i) &&
			    ev_latch_hotplug[dp_i] && ev_ring_en[dp_i] && ev_enable_mask[dp_i][1]) begin
				ev_hp_fc[dp_i]    <= cur_frame_count;
				ev_hp_ts_lo[dp_i] <= timestamp_lo;
				ev_hp_ts_hi[dp_i] <= timestamp_hi;
			end
			if ((st == ST_EV_RD_STAT) && (dc_wait_cnt == 8'd0) && ({29'd0, cur_did_eff} == dp_i) &&
			    ev_pend_dc_err_chk[dp_i] && cur_d_rdata[1] && ev_ring_en[dp_i] && ev_enable_mask[dp_i][2] && !cp_faulted) begin
				ev_uf_fc[dp_i]    <= cur_frame_count;
				ev_uf_ts_lo[dp_i] <= timestamp_lo;
				ev_uf_ts_hi[dp_i] <= timestamp_hi;
			end
			if ((st == ST_EV_RD_STAT) && (dc_wait_cnt == 8'd0) && ({29'd0, cur_did_eff} == dp_i) &&
			    ev_pend_dc_err_chk[dp_i] && cur_d_rdata[3] && ev_ring_en[dp_i] && ev_enable_mask[dp_i][3]) begin
				ev_er_fc[dp_i]    <= cur_frame_count;
				ev_er_ts_lo[dp_i] <= timestamp_lo;
				ev_er_ts_hi[dp_i] <= timestamp_hi;
			end else if (!disp_reset_pulse && !cp_faulted && pending_err_ev[dp_i] &&
			    ev_ring_en[dp_i] && ev_enable_mask[dp_i][3] && !disp_reset_wait) begin
				ev_er_fc[dp_i]    <= frame_count[dp_i*32 +: 32];
				ev_er_ts_lo[dp_i] <= timestamp_lo;
				ev_er_ts_hi[dp_i] <= timestamp_hi;
			end
		end
		if ((st == ST_AMB_RSP) && rsp_valid && (amb_mode == AMB_RD_32L) && (FIXED_VGA == 0)) begin
			if (LINE_BYTES == 64)
				lb_rdata <= rsp_rdata_512;
			else if (amb_half_beat)
				lb_rdata[511:256] <= rsp_rdata_512[255:0];
			else
				lb_rdata[255:0] <= rsp_rdata_512[255:0];
		end
		case (st)
		ST_IDLE: begin
			if (st_idle_ready && !st_idle_i2c_fin && !st_idle_rec && !st_idle_evchk && st_idle_evwr) begin
				req_wdata <= {LB_HALVES{
					evwr_payload,
					evwr_fc,
					{29'd0, (NUM_DC == 1) ? 3'd0 : evwr_did},
					{29'd0, evwr_kind},
					evwr_ts_hi,
					evwr_ts_lo,
					64'd0
				}};
			end
		end
		ST_REC_STEP, ST_RST_FLIP_WR: begin
			if (sub_step == 4'd1)
				req_wdata <= {(NW4/2){rec_ts_hi_lat, rec_ts_lo_lat}};
			else if (sub_step == 4'd3)
				req_wdata <= {NW4{rec_fc_lat}};
			else if (sub_step == 4'd4)
				req_wdata <= {NW4{rec_val_lat}};
		end
		ST_COMP_STEP: begin
			if ((sub_step == 4'd0) && comp_lat_en)
				req_wdata <= {(NW4/2){comp_lat_val[63:32], comp_lat_val[31:0]}};
		end
		ST_MODE_WR: begin
			if (sub_step == 4'd0)
				req_wdata <= {(NW4/2){mode_wr_id_w, mode_wr_pclk}};
			else if (sub_step == 4'd2)
				req_wdata <= {NW4{mode_wr_status_w}};
		end
		ST_QSTATE_RD: begin
			if (dc_wait_cnt == 8'd0)
				req_wdata <= ku_qstate_d0;
		end
		ST_QSTATE_WR: begin
			if (sub_step == 4'd1)
				req_wdata <= ku_qstate_d1;
			else if (sub_step == 4'd2)
				req_wdata <= ku_qstate_m0;
			else if (sub_step == 4'd4)
				req_wdata <= ku_qstate_m1;
		end
		ST_QMODES_WR: begin
			if (sub_step == 4'd0)
				req_wdata <= ku_qm_d0;
			else if (sub_step == 4'd1)
				req_wdata <= ku_qm_d1;
		end
		ST_EV_WR: begin
			if (sub_step == 4'd1)
				req_wdata <= {(NW4/2){cur_ev_seq_next[63:32], cur_ev_seq_next[31:0]}};
		end
		ST_I2C_DMA_WR: begin
			if ((HAS_I2C != 0) && (sub_step == 4'd1))
				req_wdata <= {NW4{i2c_rd4}};
		end
		ST_I2C_HDR_WR: begin
			if ((HAS_I2C != 0) && (sub_step == 4'd0))
				req_wdata <= {NW4{i2c_bytes_done, i2c_status_r}};
		end
		ST_RST_MODE_WR: begin
			if (sub_step == 4'd1)
				req_wdata <= {NW4{32'd4}};
		end
		ST_RST_I2C_WR: begin
			if ((HAS_I2C != 0) && (sub_step == 4'd0))
				req_wdata <= {NW4{32'd4}};
		end
		default: ;
		endcase
	end
`endif

	/* Resetless LUTRAM writes for DSQ arrays */
	wire [63:0] cq_pa0_w =
		(dec_op == OP_DISP_SET) ? 64'd0 :
		(dec_op == OP_DISP_I2C_XFER) ? {pkt_dw[5], pkt_dw[4]} :
		{pkt_dw[3], pkt_dw[2]};
	wire [63:0] cq_comp_pa_w =
		(dec_op == OP_DISP_SET) ? {pkt_dw[3], pkt_dw[2]} :
		(dec_op == OP_DISP_SET_MODE) ? {pkt_dw[5], pkt_dw[4]} :
		(dec_op == OP_DISP_I2C_XFER) ? {pkt_dw[7], pkt_dw[6]} :
		{pkt_dw[6], pkt_dw[5]};
	wire [63:0] cq_comp_v_w =
		(dec_op == OP_DISP_SET) ? {pkt_dw[5], pkt_dw[4]} :
		(dec_op == OP_DISP_SET_MODE) ? {pkt_dw[7], pkt_dw[6]} :
		(dec_op == OP_DISP_EVENT_SETUP) ? 64'd0 :
		(dec_op == OP_DISP_I2C_XFER) ? {pkt_dw[9], pkt_dw[8]} :
		{pkt_dw[8], pkt_dw[7]};

`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] cq_arg0_enq_w = (dec_op == OP_DISP_I2C_XFER) ? pkt_dw[2] : pkt_dw[4];
	wire [CQ_ARG0_W-1:0] cq_arg0_ku_w;
	wire [63:0] pq_base_enq_w   = {pkt_dw[3], pkt_dw[2]};
	wire [63:0] pq_rec_pa_enq_w = {pkt_dw[9], pkt_dw[8]};

	generate
	if (HAS_I2C != 0) begin : g_cq_arg1_ram
		assign cq_arg0_ku_w = {|cq_arg0_enq_w[31:24], cq_arg0_enq_w[23:0]};
		(* ram_style = "distributed" *) reg [15:0] cq_arg1_ram [0:DSQ_HI];
		integer qi1;
		initial begin
			for (qi1 = 0; qi1 <= DSQ_HI; qi1 = qi1 + 1)
				cq_arg1_ram[qi1] = 16'd0;
		end
		always @(posedge clk) begin
			if (do_enq && enq_is_ctl)
				cq_arg1_ram[cq_tail] <= pkt_dw[3][15:0];
		end
		assign cq_arg1_h = {16'd0, cq_arg1_ram[cq_head]};
	end else begin : g_no_cq_arg1_ram
		assign cq_arg0_ku_w = {|cq_arg0_enq_w[31:21], cq_arg0_enq_w[20:0]};
		assign cq_arg1_h = 32'd0;
	end
	endgenerate

	always @(posedge clk) begin
		if (do_enq && enq_is_ctl) begin
			cq_ram[cq_tail] <= {
				pkt_dw[1][2:0],
				cq_arg0_ku_w,
				cq_comp_v_w[55:0],
				cq_comp_pa_w[ADDR_W-1:0],
				cq_pa0_w[ADDR_W-1:0],
				{dec_hflags[9:8], dec_hflags[2:0]},
				enq_seq,
				dec_op[2:0]
			};
		end
		if (do_enq && enq_is_pri) begin
			pq_ram[pq_tail] <= {
				pkt_dw[1][2:0],
				submit_epoch,
				pq_rec_pa_enq_w[ADDR_W-1:3],
				pkt_dw[7][30:0],
				pkt_dw[6][5:0],
				dec_f_fmt_map[1:0],
				pkt_dw[5][7:0],
				pkt_dw[4][31:6],
				pq_base_enq_w[ADDR_W-1:6],
				enq_seq
			};
		end
		if ((HAS_CURSOR != 0) && do_enq && enq_is_cur) begin
			rq_ram[rq_tail] <= {
				pkt_dw[1][2:0],
				submit_epoch,
				{pkt_dw[9], pkt_dw[8]},
				pkt_dw[7][30:0],
				((dec_op == OP_DISP_SET_CURSOR) ? {5'd0, pkt_dw[3][0]} : pkt_dw[6][5:0]),
				((dec_op == OP_DISP_SET_CURSOR) ? {32'd0, pkt_dw[2]} : {pkt_dw[3], pkt_dw[2]}),
				enq_seq,
				(dec_op == OP_DISP_SET_CURSOR)
			};
		end
	end
`else
	always @(posedge clk) begin
		if (do_enq && enq_is_ctl) begin
			cq_ram[cq_tail] <= {
				pkt_dw[1][2:0],
				pkt_dw[3],
				((dec_op == OP_DISP_I2C_XFER) ? pkt_dw[2] : pkt_dw[4]),
				cq_comp_v_w,
				cq_comp_pa_w,
				cq_pa0_w,
				dec_hflags,
				enq_seq,
				dec_op
			};
		end
		if (do_enq && enq_is_pri) begin
			pq_ram[pq_tail] <= {
				pkt_dw[1][2:0],
				submit_epoch,
				{pkt_dw[9], pkt_dw[8]},
				pkt_dw[7][30:0],
				pkt_dw[6][5:0],
				dec_f_fmt_map[1:0],
				pkt_dw[5][7:0],
				pkt_dw[4],
				{pkt_dw[3], pkt_dw[2]},
				enq_seq
			};
		end
		if ((HAS_CURSOR != 0) && do_enq && enq_is_cur) begin
			rq_ram[rq_tail] <= {
				pkt_dw[1][2:0],
				submit_epoch,
				{pkt_dw[9], pkt_dw[8]},
				pkt_dw[7][30:0],
				((dec_op == OP_DISP_SET_CURSOR) ? {5'd0, pkt_dw[3][0]} : pkt_dw[6][5:0]),
				((dec_op == OP_DISP_SET_CURSOR) ? {32'd0, pkt_dw[2]} : {pkt_dw[3], pkt_dw[2]}),
				enq_seq,
				(dec_op == OP_DISP_SET_CURSOR)
			};
		end
	end
`endif

	generate
	if (HAS_I2C != 0) begin : g_i2c_buf
		wire [31:0] rd1_w;
		genvar gbl;
		for (gbl = 0; gbl < 4; gbl = gbl + 1) begin : g_lane
			(* ram_style = "distributed" *) reg [7:0] lane [0:63];
			integer k;
			initial begin
				for (k = 0; k < 64; k = k + 1)
					lane[k] = 8'd0;
			end
			wire we1 = i2c_bw1 && (i2c_bw1_a[1:0] == gbl);
			always @(posedge clk) begin
				if (i2c_bw4 || we1)
					lane[i2c_bw4 ? i2c_bw4_a : i2c_bw1_a[7:2]] <= i2c_bw4 ? i2c_bw4_d[8*gbl +: 8] : i2c_bw1_d;
			end
			assign i2c_rd4[8*gbl +: 8] = lane[i2c_buf_idx[7:2]];
			assign rd1_w[8*gbl +: 8] = lane[i2c_bytes_done[7:2]];
		end
		assign i2c_rd1 = i2c_bytes_done[1] ? (i2c_bytes_done[0] ? rd1_w[31:24] : rd1_w[23:16]) :
			(i2c_bytes_done[0] ? rd1_w[15:8] : rd1_w[7:0]);
	end else begin : g_no_i2c_buf
		assign i2c_rd1 = 8'd0;
		assign i2c_rd4 = 32'd0;
		wire unused_i2c_buf = &{1'b0, i2c_bw4, i2c_bw1, i2c_bw4_a, i2c_bw4_d, i2c_bw1_a, i2c_bw1_d};
	end
	endgenerate

`ifdef SYNTH_KINTEX_ULTRASCALE
	wire unused_ku_disp = &{1'b0, cq_pa0_w, cq_comp_pa_w, cq_comp_v_w, pq_base_enq_w, pq_rec_pa_enq_w,
		pri_dc_base, pri_dc_stride, pri_dc_rec_pa, cur_dc_rec_pa, pq_rec_pa_h, rq_rec_pa_h,
		ctrl_act_pa0, cq_pa0_h, comp_lat_pa[63:32], ctrl_act_hflags, ctrl_act_arg1[31:16]};
	wire unused_ok = &{1'b0, lc_state, seq_tag, aperture_base, aperture_limit, LOCAL_BASE, LOCAL_BYTES,
		dc_pending, rsp_write, rsp_tag, amb_add_co_unused, pq_epoch_bo_unused, ev_seq_co_hi_unused,
		ev_wptr_co_unused, i2c_inc_co0_unused, i2c_inc_co1_unused, i2c_rem_bo_unused,
		ev_slot_co_unused, qm_blk_co_unused, disp_hdr[15:8], cur_d_rdata[31:29], cur_d_rdata[15:8],
		pq_epoch_diff[30:0], lb_rdata[319:224], m_tbl0[223:192], m_tbl1[223:192],
		set_next_flags[7:3], prot_chk_ready, prot_chk_hit,
		cur_ev_latch_hotplug, cur_ev_ring_en, rq_has_space_r, rq_count_n, unused_ku_disp};
`else
	wire unused_ok = &{1'b0, lc_state, seq_tag, aperture_base, aperture_limit, LOCAL_BASE, LOCAL_BYTES,
		dc_pending, rsp_write, rsp_tag, amb_add_co_unused, pq_epoch_bo_unused, ev_seq_co_hi_unused,
		ev_wptr_co_unused, i2c_inc_co0_unused, i2c_inc_co1_unused, i2c_rem_bo_unused,
		ev_slot_co_unused, qm_blk_co_unused, disp_hdr[15:8], cur_d_rdata[31:29], cur_d_rdata[15:8],
		pq_epoch_diff[30:0], lb_rdata[319:224], m_tbl0[223:192], m_tbl1[223:192],
		comp_lat_pa[63:32], rec_pa_lat[63:32], rst_aux_pa[63:32], ctrl_act_hflags,
		ctrl_act_arg1[31:16], set_next_flags[7:3], prot_chk_ready, prot_chk_hit,
		cur_ev_latch_hotplug, cur_ev_ring_en, rq_has_space_r, rq_count_n};
`endif

	/* FIXED_VGA needs the shape it was cut for: 64-byte lines, one plane, no
	 * I2C, no boot display, no RGB565, the board's modes.  Another shape does
	 * not elaborate (the module below does not exist). */
	generate
	if (FIXED_VGA != 0 && (LINE_BYTES != 64 || HAS_CURSOR != 0 || NPLANES != 1 || HAS_I2C != 0 ||
		HAS_BOOT_DISP != 0 || HAS_FMT_RGB565 != 0 || DC_TEST_MODE != 0)) begin : g_fixed_vga_bad
		atg_cp_disp_fixed_vga_needs_line64_one_plane_no_i2c_boot_rgb565 u_bad ();
	end
	endgenerate
endmodule

