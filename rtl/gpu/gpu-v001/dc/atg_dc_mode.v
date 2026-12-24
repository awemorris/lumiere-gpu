/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_mode: the DC's registers of the DISP2 window that are not the
 * scan-out's (docs/ghci.md section 13.2): MODE_INDEX and the mode table,
 * CONNECTED (and HOTPLUG), CURSOR_POS, CURSOR_CTRL and CURSOR_BASE.  See
 * spec/gpu/dc/atg_dc_mode.md.
 *
 * The bus is the DC's internal one, as atg_dc_regs': a write takes effect
 * in its cycle, the read data is combinational from d_ridx (0 for the
 * other words).  The mode table is Amaterrace's two modes (CTA-861
 * formats 1 and 4): 640 x 480 at 60 Hz (25.2 MHz, PCLK_SEL 0, negative
 * syncs) and 1280 x 720 at 60 Hz (74.25 MHz, PCLK_SEL 1, positive syncs).
 * TEST_MODE 1 (a simulation's, as the Verilator link's) replaces the table
 * with one small mode, 320 x 240 (vkdemo's frame) at 25 MHz, PCLK_SEL 0,
 * negative syncs, so that a frame takes about 85,000 pixel clocks instead
 * of 720p's 1.24 million; atg_dc_regs then names one mode.  CONNECTED is
 * 1 after the board reset and after the DC's reset (dc_reset); a write
 * that changes it pulses ev_hotplug.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_mode #(
	parameter TEST_MODE = 0,	/* 1: the one small mode of a simulation (above), not a board's */
	parameter HAS_SENSE = 0	/* 1: external HPD sink sense drives CONNECTED */
) (
	input wire clk,
	input wire rst_n,
	input wire dc_reset,
	/* The DC's register bus */
	input wire d_we,
	input wire [5:0] d_idx,
	input wire [31:0] d_wdata,
	input wire [31:0] d_wmask,
	input wire [5:0] d_ridx,
	output wire [31:0] d_rdata,
	/* External HPD sense, CONNECTED and its event */
	input wire hpd_i,
	output wire connected,
	(* keep = "true" *) output reg ev_hotplug,
	/* The cursor's registers (to and from atg_dc_cursor) */
	output wire [31:0] cur_pos,
	output wire cur_show,
	input wire [31:0] cursor_base
);
	`include "ghci_regs.vh"
	/*
	 * ATG1 display controller (DISP2 window) mode/cursor register offsets: no longer in the GHCI 1.0 include/ghci_regs.vh (875e54b3
	 * restore).  Module-local copies with the previous values keep the
	 * current behavior until the follow-up GHCI 1.0 alignment steps.
	 */
	/* verilator lint_off UNUSEDPARAM */
	localparam [16:0] GHCI_DC_CONNECTED = 17'h6C;
	localparam [16:0] GHCI_DC_MODE_INDEX = 17'h80;
	localparam [16:0] GHCI_DC_MODE_H0 = 17'h84;
	localparam [16:0] GHCI_DC_MODE_H1 = 17'h88;
	localparam [16:0] GHCI_DC_MODE_V0 = 17'h8C;
	localparam [16:0] GHCI_DC_MODE_V1 = 17'h90;
	localparam [16:0] GHCI_DC_MODE_CLOCK = 17'h94;
	localparam [16:0] GHCI_DC_MODE_FLAGS = 17'h98;
	localparam [16:0] GHCI_DC_CURSOR_BASE = 17'hA0;
	localparam [16:0] GHCI_DC_CURSOR_POS = 17'hA4;
	localparam [16:0] GHCI_DC_CURSOR_CTRL = 17'hA8;
	/* verilator lint_on UNUSEDPARAM */

	localparam [5:0] I_CONNECTED = GHCI_DC_CONNECTED[7:2];
	localparam [5:0] I_MODE_INDEX = GHCI_DC_MODE_INDEX[7:2];
	localparam [5:0] I_CURSOR_BASE = GHCI_DC_CURSOR_BASE[7:2];
	localparam [5:0] I_CURSOR_POS = GHCI_DC_CURSOR_POS[7:2];
	localparam [5:0] I_CURSOR_CTRL = GHCI_DC_CURSOR_CTRL[7:2];

`ifdef SYNTH_KINTEX7
	(* keep = "true", DONT_TOUCH = "TRUE" *) wire mode_rst_lo;
	(* keep = "true", DONT_TOUCH = "TRUE" *) wire mode_rst_hi;
	LUT1 #(.INIT(2'b01)) u_mode_rst_lo (.I0(rst_n), .O(mode_rst_lo));
	LUT1 #(.INIT(2'b01)) u_mode_rst_hi (.I0(rst_n), .O(mode_rst_hi));
	wire rst_high = mode_rst_lo;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire mode_rst_lo, mode_rst_hi;
	assign mode_rst_lo = |(((2'b01) >> (rst_n)) & 1'b1);
	assign mode_rst_hi = mode_rst_lo;
	wire rst_high = mode_rst_lo;
`else
	wire rst_high = !rst_n;
	wire mode_rst_lo = rst_high;
	wire mode_rst_hi = rst_high;
`endif
	(* max_fanout = 16 *) wire [5:0] idx = d_idx;
`ifdef SYNTH_KINTEX7
	wire [5:0] ridx_l, ridx_h;
	genvar grm;
	generate
		for (grm = 0; grm < 6; grm = grm + 1) begin : g_ridx_buf
			LUT1 #(.INIT(2'b10)) u_buf_rl (.I0(d_ridx[grm]), .O(ridx_l[grm]));
			LUT1 #(.INIT(2'b10)) u_buf_rh (.I0(d_ridx[grm]), .O(ridx_h[grm]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [5:0] ridx_l, ridx_h;
	genvar grm;
	generate
		for (grm = 0; grm < 6; grm = grm + 1) begin : g_ridx_buf
			assign ridx_l[grm] = d_ridx[grm];
			assign ridx_h[grm] = d_ridx[grm];
		end
	endgenerate
`elsif SYNTH_ASIC
	reg [5:0] ridx_b0_q, ridx_b1_q, ridx_b2_q, ridx_b3_q;
	always @(posedge clk or posedge rst_high) begin
		if (rst_high) begin
			ridx_b0_q <= 6'd0;
			ridx_b1_q <= 6'd0;
			ridx_b2_q <= 6'd0;
			ridx_b3_q <= 6'd0;
		end else begin
			ridx_b0_q <= d_ridx;
			ridx_b1_q <= d_ridx;
			ridx_b2_q <= d_ridx;
			ridx_b3_q <= d_ridx;
		end
	end
	wire [5:0] ridx_l = ridx_b0_q;
	wire [5:0] ridx_h = ridx_b2_q;
`else
	wire [5:0] ridx_l = d_ridx;
	wire [5:0] ridx_h = d_ridx;
`endif
	wire [5:0] ridx = ridx_l;

	reg r_connected;
	reg [2:0] r_mode;
	reg [15:0] r_pos_lo;
	reg [15:0] r_pos_hi;
	reg r_show;

	assign connected = r_connected;
	assign cur_pos = {r_pos_hi, r_pos_lo};
	assign cur_show = r_show;

	wire hpd_sync;
	generate
		if (HAS_SENSE != 0) begin : g_hpd_sync
			am_sync #(.W(1), .RESET_VALUE(1'b1)) u_hpd_sync (
				.clk(clk), .rst_n(rst_n), .d(hpd_i), .q(hpd_sync)
			);
		end else begin : g_no_hpd_sync
			wire unused_hpd = hpd_i;
			assign hpd_sync = 1'b1;
		end
	endgenerate
	reg hpd_prev;

	wire [31:0] wbits = d_wdata & d_wmask;
	wire w_conn = d_we && idx == I_CONNECTED && d_wmask[0];
	wire w_pos = d_we && (idx == I_CURSOR_POS);

`ifdef SYNTH_KINTEX7
	wire w_pos_lo, w_pos_hi;
	LUT1 #(.INIT(2'b10)) u_buf_wp0 (.I0(w_pos), .O(w_pos_lo));
	LUT1 #(.INIT(2'b10)) u_buf_wp1 (.I0(w_pos), .O(w_pos_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire w_pos_lo, w_pos_hi;
	assign w_pos_lo = w_pos;
	assign w_pos_hi = w_pos;
`elsif SYNTH_ASIC
	wire w_pos_b0 = w_pos && (|d_wmask[7:0]);
	wire w_pos_b1 = w_pos && (|d_wmask[15:8]);
	wire w_pos_b2 = w_pos && (|d_wmask[23:16]);
	wire w_pos_b3 = w_pos && (|d_wmask[31:24]);
`else
	wire w_pos_lo = w_pos;
	wire w_pos_hi = w_pos;
`endif

	always @(posedge clk or posedge mode_rst_lo) begin
		if (mode_rst_lo) begin
			ev_hotplug <= 1'b0;
			r_connected <= 1'b1;
			hpd_prev <= 1'b1;
			r_mode <= 3'd0;
			r_show <= 1'b0;
		end else begin
			ev_hotplug <= 1'b0;
			hpd_prev <= hpd_sync;
			if (HAS_SENSE != 0) begin
				r_connected <= hpd_sync;
				ev_hotplug <= (hpd_sync != hpd_prev) && !dc_reset;
			end else if (dc_reset) begin
				r_connected <= 1'b1;
			end else if (w_conn) begin
				r_connected <= d_wdata[0];
				ev_hotplug <= d_wdata[0] != r_connected;
			end
			if (d_we && idx == I_MODE_INDEX)
				r_mode <= (r_mode & ~d_wmask[2:0]) | wbits[2:0];
			if (d_we && idx == I_CURSOR_CTRL && d_wmask[0])
				r_show <= d_wdata[0];
		end
	end

`ifdef SYNTH_ASIC
	always @(posedge clk or posedge mode_rst_lo) begin
		if (mode_rst_lo) begin
			r_pos_lo <= 16'd0;
		end else begin
			if (w_pos_b0)
				r_pos_lo[7:0]  <= (r_pos_lo[7:0]  & ~d_wmask[7:0])  | wbits[7:0];
			if (w_pos_b1)
				r_pos_lo[15:8] <= (r_pos_lo[15:8] & ~d_wmask[15:8]) | wbits[15:8];
		end
	end

	always @(posedge clk or posedge mode_rst_hi) begin
		if (mode_rst_hi) begin
			r_pos_hi <= 16'd0;
		end else begin
			if (w_pos_b2)
				r_pos_hi[7:0]  <= (r_pos_hi[7:0]  & ~d_wmask[23:16]) | wbits[23:16];
			if (w_pos_b3)
				r_pos_hi[15:8] <= (r_pos_hi[15:8] & ~d_wmask[31:24]) | wbits[31:24];
		end
	end
`else
	always @(posedge clk or posedge mode_rst_lo) begin
		if (mode_rst_lo)
			r_pos_lo <= 16'd0;
		else if (w_pos_lo)
			r_pos_lo <= (r_pos_lo & ~d_wmask[15:0]) | wbits[15:0];
	end

	always @(posedge clk or posedge mode_rst_hi) begin
		if (mode_rst_hi)
			r_pos_hi <= 16'd0;
		else if (w_pos_hi)
			r_pos_hi <= (r_pos_hi & ~d_wmask[31:16]) | wbits[31:16];
	end
`endif

	/* The mode table: H0, H1, V0, V1, CLOCK (kHz), FLAGS. */
	reg [31:0] m_h0, m_h1, m_v0, m_v1, m_clock, m_flags;

	/* The table's row: TEST_MODE's one mode, or the board's two. */
	wire is_test = TEST_MODE != 0;

	always @(*) begin
		case ({is_test, r_mode})
		4'b1000: begin
			/* 320 x 240: H 320/8/8/8, V 240/2/2/2, 344 x 246 at 25,000 kHz. */
			m_h0 = {16'd8, 16'd320};
			m_h1 = {16'd8, 16'd8};
			m_v0 = {16'd2, 16'd240};
			m_v1 = {16'd2, 16'd2};
			m_clock = 32'd25000;
			m_flags = 32'h00000000;
		end
		4'b0000: begin
			m_h0 = {16'd96, 16'd640};
			m_h1 = {16'd48, 16'd16};
			m_v0 = {16'd2, 16'd480};
			m_v1 = {16'd33, 16'd10};
			m_clock = 32'd25200;
			m_flags = 32'h00000000;
		end
		4'b0001: begin
			m_h0 = {16'd40, 16'd1280};
			m_h1 = {16'd220, 16'd110};
			m_v0 = {16'd5, 16'd720};
			m_v1 = {16'd20, 16'd5};
			m_clock = 32'd74250;
			m_flags = 32'h00000013;
		end
		default: begin
			m_h0 = 32'd0;
			m_h1 = 32'd0;
			m_v0 = 32'd0;
			m_v1 = 32'd0;
			m_clock = 32'd0;
			m_flags = 32'd0;
		end
		endcase
	end

	reg [15:0] d_rdata_lo, d_rdata_hi;
	assign d_rdata = {d_rdata_hi, d_rdata_lo};

`ifdef SYNTH_ASIC
	wire [5:0] ridx_b0 = ridx_b0_q;
	wire [5:0] ridx_b1 = ridx_b1_q;
	wire [5:0] ridx_b2 = ridx_b2_q;
	wire [5:0] ridx_b3 = ridx_b3_q;

	always @(*) begin
		case (ridx_b0)
		I_CONNECTED: d_rdata_lo[7:0] = {7'd0, r_connected};
		I_MODE_INDEX: d_rdata_lo[7:0] = {5'd0, r_mode};
		GHCI_DC_MODE_H0[7:2]: d_rdata_lo[7:0] = m_h0[7:0];
		GHCI_DC_MODE_H1[7:2]: d_rdata_lo[7:0] = m_h1[7:0];
		GHCI_DC_MODE_V0[7:2]: d_rdata_lo[7:0] = m_v0[7:0];
		GHCI_DC_MODE_V1[7:2]: d_rdata_lo[7:0] = m_v1[7:0];
		GHCI_DC_MODE_CLOCK[7:2]: d_rdata_lo[7:0] = m_clock[7:0];
		GHCI_DC_MODE_FLAGS[7:2]: d_rdata_lo[7:0] = m_flags[7:0];
		I_CURSOR_BASE: d_rdata_lo[7:0] = cursor_base[7:0];
		I_CURSOR_POS: d_rdata_lo[7:0] = r_pos_lo[7:0];
		I_CURSOR_CTRL: d_rdata_lo[7:0] = {7'd0, r_show};
		default: d_rdata_lo[7:0] = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b1)
		GHCI_DC_MODE_H0[7:2]: d_rdata_lo[15:8] = m_h0[15:8];
		GHCI_DC_MODE_H1[7:2]: d_rdata_lo[15:8] = m_h1[15:8];
		GHCI_DC_MODE_V0[7:2]: d_rdata_lo[15:8] = m_v0[15:8];
		GHCI_DC_MODE_V1[7:2]: d_rdata_lo[15:8] = m_v1[15:8];
		GHCI_DC_MODE_CLOCK[7:2]: d_rdata_lo[15:8] = m_clock[15:8];
		GHCI_DC_MODE_FLAGS[7:2]: d_rdata_lo[15:8] = m_flags[15:8];
		I_CURSOR_BASE: d_rdata_lo[15:8] = cursor_base[15:8];
		I_CURSOR_POS: d_rdata_lo[15:8] = r_pos_lo[15:8];
		default: d_rdata_lo[15:8] = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b2)
		GHCI_DC_MODE_H0[7:2]: d_rdata_hi[7:0] = m_h0[23:16];
		GHCI_DC_MODE_H1[7:2]: d_rdata_hi[7:0] = m_h1[23:16];
		GHCI_DC_MODE_V0[7:2]: d_rdata_hi[7:0] = m_v0[23:16];
		GHCI_DC_MODE_V1[7:2]: d_rdata_hi[7:0] = m_v1[23:16];
		GHCI_DC_MODE_CLOCK[7:2]: d_rdata_hi[7:0] = m_clock[23:16];
		GHCI_DC_MODE_FLAGS[7:2]: d_rdata_hi[7:0] = m_flags[23:16];
		I_CURSOR_BASE: d_rdata_hi[7:0] = cursor_base[23:16];
		I_CURSOR_POS: d_rdata_hi[7:0] = r_pos_hi[7:0];
		default: d_rdata_hi[7:0] = 8'd0;
		endcase
	end

	always @(*) begin
		case (ridx_b3)
		GHCI_DC_MODE_H0[7:2]: d_rdata_hi[15:8] = m_h0[31:24];
		GHCI_DC_MODE_H1[7:2]: d_rdata_hi[15:8] = m_h1[31:24];
		GHCI_DC_MODE_V0[7:2]: d_rdata_hi[15:8] = m_v0[31:24];
		GHCI_DC_MODE_V1[7:2]: d_rdata_hi[15:8] = m_v1[31:24];
		GHCI_DC_MODE_CLOCK[7:2]: d_rdata_hi[15:8] = m_clock[31:24];
		GHCI_DC_MODE_FLAGS[7:2]: d_rdata_hi[15:8] = m_flags[31:24];
		I_CURSOR_BASE: d_rdata_hi[15:8] = cursor_base[31:24];
		I_CURSOR_POS: d_rdata_hi[15:8] = r_pos_hi[15:8];
		default: d_rdata_hi[15:8] = 8'd0;
		endcase
	end
`else
	always @(*) begin
		case (ridx_l)
		I_CONNECTED: d_rdata_lo = {15'd0, r_connected};
		I_MODE_INDEX: d_rdata_lo = {13'd0, r_mode};
		GHCI_DC_MODE_H0[7:2]: d_rdata_lo = m_h0[15:0];
		GHCI_DC_MODE_H1[7:2]: d_rdata_lo = m_h1[15:0];
		GHCI_DC_MODE_V0[7:2]: d_rdata_lo = m_v0[15:0];
		GHCI_DC_MODE_V1[7:2]: d_rdata_lo = m_v1[15:0];
		GHCI_DC_MODE_CLOCK[7:2]: d_rdata_lo = m_clock[15:0];
		GHCI_DC_MODE_FLAGS[7:2]: d_rdata_lo = m_flags[15:0];
		I_CURSOR_BASE: d_rdata_lo = cursor_base[15:0];
		I_CURSOR_POS: d_rdata_lo = r_pos_lo;
		I_CURSOR_CTRL: d_rdata_lo = {15'd0, r_show};
		default: d_rdata_lo = 16'd0;
		endcase
	end

	always @(*) begin
		case (ridx_h)
		I_CONNECTED: d_rdata_hi = 16'd0;
		I_MODE_INDEX: d_rdata_hi = 16'd0;
		GHCI_DC_MODE_H0[7:2]: d_rdata_hi = m_h0[31:16];
		GHCI_DC_MODE_H1[7:2]: d_rdata_hi = m_h1[31:16];
		GHCI_DC_MODE_V0[7:2]: d_rdata_hi = m_v0[31:16];
		GHCI_DC_MODE_V1[7:2]: d_rdata_hi = m_v1[31:16];
		GHCI_DC_MODE_CLOCK[7:2]: d_rdata_hi = m_clock[31:16];
		GHCI_DC_MODE_FLAGS[7:2]: d_rdata_hi = m_flags[31:16];
		I_CURSOR_BASE: d_rdata_hi = cursor_base[31:16];
		I_CURSOR_POS: d_rdata_hi = r_pos_hi;
		I_CURSOR_CTRL: d_rdata_hi = 16'd0;
		default: d_rdata_hi = 16'd0;
		endcase
	end
`endif
endmodule

`default_nettype wire
