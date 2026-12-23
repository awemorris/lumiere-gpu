/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_crtc_eval_core: Evaluate CRTC display-enable, HSYNC, VSYNC,
 * vsync_start, and frame_wrap signals for pixel coordinate (h, v).
 *
 * Interface contract:
 *   - Class F (fixed latency, LAT = 3 cycles from (h, v, cfg) to out).
 *   - All pipeline registers are pure datapath FFs (reset-free; rst_n unused).
 *   - Packed struct layouts (DSLX CrtcTiming / CrtcSignals, MSB-first):
 *       cfg[97:86] = h_active  [11:0]   cfg[49:38] = v_active  [11:0]
 *       cfg[85:74] = h_fp      [11:0]   cfg[37:26] = v_fp      [11:0]
 *       cfg[73:62] = h_sync    [11:0]   cfg[25:14] = v_sync    [11:0]
 *       cfg[61:50] = h_bp      [11:0]   cfg[13:2]  = v_bp      [11:0]
 *       cfg[1]     = hsync_pol          cfg[0]     = vsync_pol
 *       out[4:0]   = {de, hs, vs, vsync_start, frame_wrap}
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_crtc_eval_core (
	input wire        clk,
	input wire        rst_n,
	input wire [11:0] h,
	input wire [11:0] v,
	input wire [97:0] cfg,
	output wire [4:0] out
);
	/* ------------------------------------------------------------------
	 * Stage 0: Input Flops
	 * ------------------------------------------------------------------ */
	reg [11:0] s0_h_q;
	reg [11:0] s0_v_q;
	reg [97:0] s0_cfg_q;

	always @(posedge clk) begin
		s0_h_q   <= h;
		s0_v_q   <= v;
		s0_cfg_q <= cfg;
	end

	/* Unpack CrtcTiming fields from registered cfg */
	wire [11:0] cfg_h_active  = s0_cfg_q[97:86];
	wire [11:0] cfg_h_fp      = s0_cfg_q[85:74];
	wire [11:0] cfg_h_sync    = s0_cfg_q[73:62];
	wire [11:0] cfg_h_bp      = s0_cfg_q[61:50];
	wire [11:0] cfg_v_active  = s0_cfg_q[49:38];
	wire [11:0] cfg_v_fp      = s0_cfg_q[37:26];
	wire [11:0] cfg_v_sync    = s0_cfg_q[25:14];
	wire [11:0] cfg_v_bp      = s0_cfg_q[13:2];
	wire        cfg_hsync_pol = s0_cfg_q[1];
	wire        cfg_vsync_pol = s0_cfg_q[0];

	/* ------------------------------------------------------------------
	 * Stage 1: Timing Thresholds & Sync-Start Comparisons
	 * ------------------------------------------------------------------ */
	wire [11:0] h_sync_start;
	wire [11:0] h_sync_end;
	wire [11:0] h_total;
	wire [11:0] v_sync_start;
	wire [11:0] v_sync_end;
	wire [11:0] v_total;

	/* verilator lint_off PINCONNECTEMPTY */
	am_add #(.W(12)) u_add_h_sync_start (.a(cfg_h_active), .b(cfg_h_fp),   .ci(1'b0), .s(h_sync_start), .co());
	am_add #(.W(12)) u_add_h_sync_end   (.a(h_sync_start), .b(cfg_h_sync), .ci(1'b0), .s(h_sync_end),   .co());
	am_add #(.W(12)) u_add_h_total      (.a(h_sync_end),   .b(cfg_h_bp),   .ci(1'b0), .s(h_total),      .co());

	am_add #(.W(12)) u_add_v_sync_start (.a(cfg_v_active), .b(cfg_v_fp),   .ci(1'b0), .s(v_sync_start), .co());
	am_add #(.W(12)) u_add_v_sync_end   (.a(v_sync_start), .b(cfg_v_sync), .ci(1'b0), .s(v_sync_end),   .co());
	am_add #(.W(12)) u_add_v_total      (.a(v_sync_end),   .b(cfg_v_bp),   .ci(1'b0), .s(v_total),      .co());
	/* verilator lint_on PINCONNECTEMPTY */

	wire s1_de_d             = (s0_h_q < cfg_h_active) && (s0_v_q < cfg_v_active);
	wire s1_h_ge_sync_start_d = (s0_h_q >= h_sync_start);
	wire s1_v_ge_sync_start_d = (s0_v_q >= v_sync_start);
	wire s1_vsync_start_d    = (s0_h_q == 12'd0) && (s0_v_q == v_sync_start);

	reg [11:0] s1_h_q;
	reg [11:0] s1_v_q;
	reg [11:0] s1_h_sync_end_q;
	reg [11:0] s1_v_sync_end_q;
	reg [11:0] s1_h_total_q;
	reg [11:0] s1_v_total_q;
	reg        s1_de_q;
	reg        s1_h_ge_sync_start_q;
	reg        s1_v_ge_sync_start_q;
	reg        s1_hsync_pol_q;
	reg        s1_vsync_pol_q;
	reg        s1_vsync_start_q;

	always @(posedge clk) begin
		s1_h_q               <= s0_h_q;
		s1_v_q               <= s0_v_q;
		s1_h_sync_end_q      <= h_sync_end;
		s1_v_sync_end_q      <= v_sync_end;
		s1_h_total_q         <= h_total;
		s1_v_total_q         <= v_total;
		s1_de_q              <= s1_de_d;
		s1_h_ge_sync_start_q <= s1_h_ge_sync_start_d;
		s1_v_ge_sync_start_q <= s1_v_ge_sync_start_d;
		s1_hsync_pol_q       <= cfg_hsync_pol;
		s1_vsync_pol_q       <= cfg_vsync_pol;
		s1_vsync_start_q     <= s1_vsync_start_d;
	end

	/* ------------------------------------------------------------------
	 * Stage 2: Sync Window Evaluation & Frame-Wrap Detection
	 * ------------------------------------------------------------------ */
	wire [11:0] h_last_pix;
	wire [11:0] v_last_pix;

	/* Wrap thresholds: h_total - 1 and v_total - 1 (via two's complement + 12'hFFF) */
	/* verilator lint_off PINCONNECTEMPTY */
	am_add #(.W(12)) u_add_h_last (.a(s1_h_total_q), .b(12'hfff), .ci(1'b0), .s(h_last_pix), .co());
	am_add #(.W(12)) u_add_v_last (.a(s1_v_total_q), .b(12'hfff), .ci(1'b0), .s(v_last_pix), .co());
	/* verilator lint_on PINCONNECTEMPTY */

	wire h_in_sync    = s1_h_ge_sync_start_q && (s1_h_q < s1_h_sync_end_q);
	wire v_in_sync    = s1_v_ge_sync_start_q && (s1_v_q < s1_v_sync_end_q);
	wire hs_d         = s1_hsync_pol_q ? h_in_sync : ~h_in_sync;
	wire vs_d         = s1_vsync_pol_q ? v_in_sync : ~v_in_sync;
	wire frame_wrap_d = (s1_h_q == h_last_pix) && (s1_v_q == v_last_pix);

	wire [4:0] crtc_signals_d = {
		s1_de_q,
		hs_d,
		vs_d,
		s1_vsync_start_q,
		frame_wrap_d
	};

	/* ------------------------------------------------------------------
	 * Stage 3: Output Flop
	 * ------------------------------------------------------------------ */
	reg [4:0] s2_out_q;

	always @(posedge clk) begin
		s2_out_q <= crtc_signals_d;
	end

	assign out = s2_out_q;

	wire unused_ok = &{1'b0, rst_n};
endmodule

`default_nettype wire
