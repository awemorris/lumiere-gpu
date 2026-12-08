/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_acc: a row address of the blitter's engines (atg_blt_2d,
 * atg_blt_rsv): go loads r = b and starts r += y x s by shift and add, one
 * bit of y a cycle (idle when the bits are used up: at most 17 cycles);
 * add (when idle) adds d to r (the next row).  32-bit wrap.
 * See spec/gpu/blt/atg_blt_acc.md.
 */

`timescale 1ns / 1ps
`default_nettype none

`ifdef SYNTH_ASIC
`define ATG_BLT_ACC_ASIC 1
`elsif SYNTH_KINTEX7
`define ATG_BLT_ACC_ASIC 1
`endif


(* keep_hierarchy = "yes" *)
module atg_blt_acc #(
	parameter W = 32
) (
	input wire clk,
	input wire rst_n,
	input wire go,
	input wire [16:0] y,
	input wire [W-1:0] s,
	input wire [W-1:0] b,
	input wire add,
	input wire [W-1:0] d,
	output wire [W-1:0] r,
	output wire idle
);
	(* keep = "true", dont_touch = "true" *) wire rst_acc_high = !rst_n;
	wire go_my, go_idle, go_ms0, go_ms1, go_ms_ce, go_hi, go_hi_b, go_r0, go_r1, go_ce0, go_ce1;
	wire go_my_lo, go_my_hi, go_my_0;
	wire go_r00_w, go_r01_w, go_r10_w, go_r11_w;
`ifdef SYNTH_KINTEX_ULTRASCALE
	assign go_my = go;
	assign go_my_lo = go;
	assign go_my_hi = go;
	assign go_my_0  = go;
	assign go_idle = go;
	assign go_ms0 = go;
	assign go_ms1 = go;
	assign go_ms_ce = go;
	assign go_hi = go;
	assign go_hi_b = go;
	assign go_r0 = go;
	assign go_r1 = go;
	assign go_ce0 = go;
	assign go_ce1 = go;
	assign go_r00_w = go;
	assign go_r01_w = go;
	assign go_r10_w = go;
	assign go_r11_w = go;
`else
`ifdef ATG_BLT_ACC_ASIC
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gmy    (.I0(go), .O(go_my));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gmylo  (.I0(go), .O(go_my_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gmyhi  (.I0(go), .O(go_my_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gmy0   (.I0(go), .O(go_my_0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gidl   (.I0(go), .O(go_idle));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gms0   (.I0(go), .O(go_ms0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gms1   (.I0(go), .O(go_ms1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gmsce  (.I0(go), .O(go_ms_ce));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ghi    (.I0(go), .O(go_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ghib   (.I0(go), .O(go_hi_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gr0    (.I0(go), .O(go_r0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gr1    (.I0(go), .O(go_r1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gce0   (.I0(go), .O(go_ce0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gce1   (.I0(go), .O(go_ce1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gr00   (.I0(go), .O(go_r00_w));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gr01   (.I0(go), .O(go_r01_w));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gr10   (.I0(go), .O(go_r10_w));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_gr11   (.I0(go), .O(go_r11_w));
`else
	(* keep = "true", dont_touch = "true" *) wire [1:0] go_n_lvl0 = {~go, ~go};
	(* keep = "true", dont_touch = "true" *) wire [9:0] go_b_n = {10{1'b0}} | {
		~go_n_lvl0[1], ~go_n_lvl0[1], ~go_n_lvl0[1], ~go_n_lvl0[1], ~go_n_lvl0[1],
		~go_n_lvl0[0], ~go_n_lvl0[0], ~go_n_lvl0[0], ~go_n_lvl0[0], ~go_n_lvl0[0]
	};
	assign go_my    = go_b_n[0];
	assign go_my_lo = go_b_n[0];
	assign go_my_hi = go_b_n[0];
	assign go_my_0  = go_b_n[0];
	assign go_idle  = go_b_n[1];
	assign go_ms0   = go_b_n[2];
	assign go_ms1   = go_b_n[3];
	assign go_ms_ce = go_b_n[4];
	assign go_hi    = go_b_n[5];
	assign go_hi_b  = go_b_n[5];
	assign go_r0    = go_b_n[6];
	assign go_r1    = go_b_n[7];
	assign go_ce0   = go_b_n[8];
	assign go_ce1   = go_b_n[9];
	assign go_r00_w = ~go_n_lvl0[0];
	assign go_r01_w = ~go_n_lvl0[0];
	assign go_r10_w = ~go_n_lvl0[1];
	assign go_r11_w = ~go_n_lvl0[1];
`endif
`else
	assign go_my = go;
	assign go_my_lo = go;
	assign go_my_hi = go;
	assign go_my_0  = go;
	assign go_idle = go;
	assign go_ms0 = go;
	assign go_ms1 = go;
	assign go_ms_ce = go;
	assign go_hi = go;
	assign go_hi_b = go;
	assign go_r0 = go;
	assign go_r1 = go;
	assign go_ce0 = go;
	assign go_ce1 = go;
	assign go_r00_w = go;
	assign go_r01_w = go;
	assign go_r10_w = go;
	assign go_r11_w = go;
`endif
`endif

	reg [15:0] my_lo;
	reg my_hi;
	(* max_fanout = 16 *) reg idle_q;
	assign idle = idle_q;

	localparam WHI = W - 16;
	(* equivalent_register_removal = "no" *) reg [15:0] ms_lo;
	(* equivalent_register_removal = "no" *) reg [WHI-1:0] ms_hi;
	wire [W-1:0] ms = {ms_hi, ms_lo};

	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [15:0] r_lo;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [WHI-1:0] r_hi;
	assign r = {r_hi, r_lo};

`ifdef ATG_BLT_ACC_ASIC
	(* keep = "true", dont_touch = "true" *) reg idle_my_r, idle_my0_r, idle_ms_r, idle_r0_r, idle_r1_r;
	(* keep = "true", dont_touch = "true" *) reg [9:0] idle_mux_r;
	(* keep = "true", dont_touch = "true" *) reg my0_r0, my0_r1, my0_r2, my0_r3;
	wire step = !idle_q;
	(* keep = "true" *) wire ce_my  = go_my || !idle_my_r;
	(* keep = "true" *) wire ce_my0 = go_my || !idle_my0_r;
	(* keep = "true" *) wire ce_ms0 = go_ms0 || !idle_my_r;
	(* keep = "true" *) wire ce_ms1 = go_ms_ce || !idle_ms_r;
	(* keep = "true" *) wire ce_hi  = go_hi || !idle_ms_r;
	(* keep = "true" *) wire ce_r00 = go_ce0 || (!idle_r0_r && my0_r0) || add;
	(* keep = "true" *) wire ce_r01 = go_ce0 || (!idle_r0_r && my0_r1) || add;
	(* keep = "true" *) wire ce_r10 = go_ce1 || (!idle_r1_r && my0_r2) || add;
	(* keep = "true" *) wire ce_r11 = go_ce1 || (!idle_r1_r && my0_r3) || add;
`else
	wire step = !idle_q;
	(* keep = "true" *) wire ce_my = go_my || step;
	(* keep = "true" *) wire ce_ms0 = go_ms0 || step;
	(* keep = "true" *) wire ce_ms1 = go_ms_ce || step;
	(* keep = "true" *) wire ce_hi = go_hi || step;
	(* keep = "true" *) wire ce_r0 = go_ce0 || (step && my_lo[0]) || add;
	(* keep = "true" *) wire ce_r1 = go_ce1 || (step && my_lo[0]) || add;
`endif
	wire idle_lo, idle_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ilo (.I0(idle_q), .O(idle_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ihi (.I0(idle_q), .O(idle_hi));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign idle_lo = idle_q;
	assign idle_hi = idle_q;
`else
	assign idle_lo = idle_q;
	assign idle_hi = idle_q;
`endif

	/* One adder for both sums (a step of the multiply, or the final add: never in one cycle). */
	wire [W-1:0] sum;
	wire sum_co_unused;
`ifdef ATG_BLT_ACC_ASIC
	wire [W-1:0] b_mux = {
		idle_mux_r[9]  ? d[W-1:28]  : ms[W-1:28],
		idle_mux_r[8]  ? d[27:24]   : ms[27:24],
		idle_mux_r[7]  ? d[23:20]   : ms[23:20],
		idle_mux_r[6]  ? d[19:16]   : ms[19:16],
		idle_mux_r[5]  ? d[15:12]   : ms[15:12],
		idle_mux_r[4]  ? d[11:10]   : ms[11:10],
		idle_mux_r[3]  ? d[9:8]     : ms[9:8],
		idle_mux_r[2]  ? d[7:6]     : ms[7:6],
		idle_mux_r[1]  ? d[5:4]     : ms[5:4],
		idle_mux_r[0]  ? d[3:0]     : ms[3:0]
	};
	wire unused_idle_lh = &{1'b0, idle_lo, idle_hi, go_r0, go_r1};
`else
	wire [W-1:0] b_mux = {idle_hi ? d[W-1:16] : ms[W-1:16], idle_lo ? d[15:0] : ms[15:0]};
`endif

	am_add #(.W(W)) a_sum (.a(r), .b(b_mux), .ci(1'b0), .s(sum), .co(sum_co_unused));

	always @(posedge clk or posedge rst_acc_high) begin
		if (rst_acc_high) begin
			my_lo <= 16'd0;
			my_hi <= 1'b0;
			idle_q <= 1'b1;
`ifdef ATG_BLT_ACC_ASIC
			idle_my_r  <= 1'b1;
			idle_my0_r <= 1'b1;
			idle_ms_r  <= 1'b1;
			idle_r0_r  <= 1'b1;
			idle_r1_r  <= 1'b1;
			idle_mux_r <= 10'h3FF;
			my0_r0 <= 1'b0;
			my0_r1 <= 1'b0;
			my0_r2 <= 1'b0;
			my0_r3 <= 1'b0;
`endif
		end else begin
			if (ce_my) begin
				my_lo[7:0]  <= go_my_lo ? y[7:0]  : my_lo[8:1];
				my_lo[14:8] <= go_my_hi ? y[14:8] : my_lo[15:9];
				my_hi       <= go_my_hi ? y[16]   : 1'b0;
			end
`ifdef ATG_BLT_ACC_ASIC
			if (ce_my0) begin
				my0_r0 <= go_my_0 ? y[0] : my_lo[1];
				my0_r1 <= go_my_0 ? y[0] : my_lo[1];
				my0_r2 <= go_my_0 ? y[0] : my_lo[1];
				my0_r3 <= go_my_0 ? y[0] : my_lo[1];
			end
`endif
			if (ce_ms0) begin
				my_lo[15] <= go_ms0 ? y[15] : my_hi;
			end
			if (go_idle) begin
				idle_q <= 1'b0;
`ifdef ATG_BLT_ACC_ASIC
				idle_my_r  <= 1'b0;
				idle_my0_r <= 1'b0;
				idle_ms_r  <= 1'b0;
				idle_r0_r  <= 1'b0;
				idle_r1_r  <= 1'b0;
				idle_mux_r <= 10'd0;
`endif
			end else if (step) begin
				idle_q <= !my_hi && (my_lo[15:1] == 15'd0);
`ifdef ATG_BLT_ACC_ASIC
				idle_my_r  <= !my_hi && (my_lo[15:1] == 15'd0);
				idle_my0_r <= !my_hi && (my_lo[15:1] == 15'd0);
				idle_ms_r  <= !my_hi && (my_lo[15:1] == 15'd0);
				idle_r0_r  <= !my_hi && (my_lo[15:1] == 15'd0);
				idle_r1_r  <= !my_hi && (my_lo[15:1] == 15'd0);
				idle_mux_r <= {10{!my_hi && (my_lo[15:1] == 15'd0)}};
`endif
			end
		end
	end

	always @(posedge clk or posedge rst_acc_high) begin
		if (rst_acc_high) begin
			ms_lo <= 16'd0;
			ms_hi <= {WHI{1'b0}};
			r_lo  <= 16'd0;
			r_hi  <= {WHI{1'b0}};
		end else begin
			if (ce_ms1)
				ms_lo[15:1] <= go_ms1 ? s[15:1] : ms_lo[14:0];
`ifdef ATG_BLT_ACC_ASIC
			ms_lo[0] <= go_ms1 ? s[0] : (!idle_ms_r ? 1'b0 : ms_lo[0]);
`else
			ms_lo[0] <= go_ms1 ? s[0] : (!idle_q ? 1'b0 : ms_lo[0]);
`endif

			if (ce_hi) begin
				ms_hi[7:0]     <= go_hi   ? s[23:16]  : {ms_hi[6:0], ms_lo[15]};
				ms_hi[WHI-1:8] <= go_hi_b ? s[W-1:24] : ms_hi[WHI-2:7];
			end

`ifdef ATG_BLT_ACC_ASIC
			if (ce_r00)
				r_lo[7:0]    <= go_r00_w ? b[7:0]    : sum[7:0];
			if (ce_r01)
				r_lo[15:8]   <= go_r01_w ? b[15:8]   : sum[15:8];
			if (ce_r10)
				r_hi[7:0]    <= go_r10_w ? b[23:16]  : sum[23:16];
			if (ce_r11)
				r_hi[WHI-1:8] <= go_r11_w ? b[W-1:24] : sum[W-1:24];
`else
			if (ce_r0)
				r_lo <= go_r0 ? b[15:0] : sum[15:0];

			if (ce_r1)
				r_hi <= go_r1 ? b[W-1:16] : sum[W-1:16];
`endif
		end
	end

`ifdef ATG_BLT_ACC_ASIC
	wire unused_ok = &{1'b0, sum_co_unused, unused_idle_lh};
`else
	wire unused_ok = &{1'b0, sum_co_unused};
`endif
endmodule

`undef ATG_BLT_ACC_ASIC
`default_nettype wire
