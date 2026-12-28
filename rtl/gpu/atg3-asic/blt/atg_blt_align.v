/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_align: byte-aligned window selector (combinational).
 * Extracts a LINE_BYTES window from a 2*LINE_BYTES double line
 * starting at byte offset off (0..LINE_BYTES-1).
 *
 * Implemented with 3 stages of 4-to-1 byte multiplexers:
 *   Stage 0: shifts by 0, 1, 2, or 3 bytes (off[1:0])
 *   Stage 1: shifts by 0, 4, 8, or 12 bytes (off[3:2])
 *   Stage 2: shifts by 0, 16, 32, or 48 bytes (off[5:4])
 * Strictly <= 3 LUT6 logic levels from input to output.
 * Fully buffered select trees guaranteeing fanout <= 16 on all nets.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_align #(
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter OFF_REPS = 128,
	parameter USE_DIRECT_OFF_REP = 0
) (
	input wire [2 * LINE_BYTES * 8 - 1:0] in_data,
	input wire [LINE_SHIFT - 1:0] off,
	input wire [OFF_REPS * LINE_SHIFT - 1:0] off_rep,
	output wire [LINE_BYTES * 8 - 1:0] out_data
);
	localparam US = LINE_SHIFT;

	/* Unpack in_data into byte array */
	wire [7:0] in_b [0:2*LINE_BYTES-1];
	genvar ui;
	generate
		for (ui = 0; ui < 2 * LINE_BYTES; ui = ui + 1) begin : g_in_unpack
			assign in_b[ui] = in_data[ui*8 +: 8];
		end
	endgenerate

	/* ASIC 2-stage 8:1 -> 8:1 (64B) / 8:1 -> 4:1 (32B) one-hot mux cuts barrel shift to <= 10 cmos3. */
	localparam S0_OUT_A     = (LINE_BYTES >= 64) ? (LINE_BYTES + 56) : (LINE_BYTES + 24);
	localparam S0A_LEAF_CNT = S0_OUT_A;
	localparam S1A_LEAF_CNT = LINE_BYTES;
	wire [7:0] st0_b [0:S0_OUT_A-1];
	wire [7:0] st2_b [0:LINE_BYTES-1];
	wire [7:0] s0_oh [0:S0A_LEAF_CNT-1];
	genvar i0, i1;
	generate
		for (i0 = 0; i0 < S0A_LEAF_CNT; i0 = i0 + 1) begin : g_s0_dec
			localparam integer R0 = (i0 * OFF_REPS) / S0A_LEAF_CNT;
			wire [2:0] sel0 = off_rep[R0*LINE_SHIFT +: 3];
			assign s0_oh[i0] = {
				 sel0[2] &  sel0[1] &  sel0[0],
				 sel0[2] &  sel0[1] & ~sel0[0],
				 sel0[2] & ~sel0[1] &  sel0[0],
				 sel0[2] & ~sel0[1] & ~sel0[0],
				~sel0[2] &  sel0[1] &  sel0[0],
				~sel0[2] &  sel0[1] & ~sel0[0],
				~sel0[2] & ~sel0[1] &  sel0[0],
				~sel0[2] & ~sel0[1] & ~sel0[0]
			};
		end
		for (i0 = 0; i0 < S0_OUT_A; i0 = i0 + 1) begin : g_stage0
			wire [7:0] oh0 = s0_oh[i0];
			assign st0_b[i0] =
				(({8{oh0[7]}} & in_b[i0 + 7]) | ({8{oh0[6]}} & in_b[i0 + 6])) |
				(({8{oh0[5]}} & in_b[i0 + 5]) | ({8{oh0[4]}} & in_b[i0 + 4])) |
				(({8{oh0[3]}} & in_b[i0 + 3]) | ({8{oh0[2]}} & in_b[i0 + 2])) |
				(({8{oh0[1]}} & in_b[i0 + 1]) | ({8{oh0[0]}} & in_b[i0]));
		end
		if (LINE_BYTES >= 64) begin : g_s1_64
			wire [7:0] s1_oh [0:S1A_LEAF_CNT-1];
			for (i1 = 0; i1 < S1A_LEAF_CNT; i1 = i1 + 1) begin : g_s1_dec
				localparam integer R1 = (i1 * OFF_REPS) / S1A_LEAF_CNT;
				wire [2:0] sel1 = off_rep[R1*LINE_SHIFT + 3 +: 3];
				assign s1_oh[i1] = {
					 sel1[2] &  sel1[1] &  sel1[0],
					 sel1[2] &  sel1[1] & ~sel1[0],
					 sel1[2] & ~sel1[1] &  sel1[0],
					 sel1[2] & ~sel1[1] & ~sel1[0],
					~sel1[2] &  sel1[1] &  sel1[0],
					~sel1[2] &  sel1[1] & ~sel1[0],
					~sel1[2] & ~sel1[1] &  sel1[0],
					~sel1[2] & ~sel1[1] & ~sel1[0]
				};
			end
			for (i1 = 0; i1 < LINE_BYTES; i1 = i1 + 1) begin : g_stage1
				wire [7:0] oh1 = s1_oh[i1];
				assign st2_b[i1] =
					(({8{oh1[7]}} & st0_b[i1 + 56]) | ({8{oh1[6]}} & st0_b[i1 + 48])) |
					(({8{oh1[5]}} & st0_b[i1 + 40]) | ({8{oh1[4]}} & st0_b[i1 + 32])) |
					(({8{oh1[3]}} & st0_b[i1 + 24]) | ({8{oh1[2]}} & st0_b[i1 + 16])) |
					(({8{oh1[1]}} & st0_b[i1 + 8])  | ({8{oh1[0]}} & st0_b[i1]));
			end
		end else begin : g_s1_32
			wire [3:0] s1_oh4 [0:S1A_LEAF_CNT-1];
			for (i1 = 0; i1 < S1A_LEAF_CNT; i1 = i1 + 1) begin : g_s1_dec
				localparam integer R1 = (i1 * OFF_REPS) / S1A_LEAF_CNT;
				wire [1:0] sel1 = off_rep[R1*LINE_SHIFT + 3 +: 2];
				assign s1_oh4[i1] = {
					 sel1[1] &  sel1[0],
					 sel1[1] & ~sel1[0],
					~sel1[1] &  sel1[0],
					~sel1[1] & ~sel1[0]
				};
			end
			for (i1 = 0; i1 < LINE_BYTES; i1 = i1 + 1) begin : g_stage1
				wire [3:0] oh1 = s1_oh4[i1];
				assign st2_b[i1] =
					(({8{oh1[3]}} & st0_b[i1 + 24]) | ({8{oh1[2]}} & st0_b[i1 + 16])) |
					(({8{oh1[1]}} & st0_b[i1 + 8])  | ({8{oh1[0]}} & st0_b[i1]));
			end
		end
	endgenerate

	/* Pack final stage outputs into out_data */
	genvar pk;
	generate
		for (pk = 0; pk < LINE_BYTES; pk = pk + 1) begin : g_out_pack
			assign out_data[pk*8 +: 8] = st2_b[pk];
		end
	endgenerate

	wire unused_ok = &{1'b0, off, off_rep};
endmodule
`default_nettype wire
