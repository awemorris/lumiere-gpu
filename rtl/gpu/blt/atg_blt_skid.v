/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

`timescale 1ns / 1ps
`default_nettype none

(* keep_hierarchy = "yes" *)
module atg_blt_skid #(
	parameter W = 32
) (
	input wire clk,
	input wire rst_n,
	input wire clr,

	input wire in_valid,
	input wire in_valid_b,
	output reg in_ready,
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) output reg in_ready_b,
	input wire [W-1:0] in_data,

	output reg out_valid,
	(* keep = "true", dont_touch = "true" *) output reg out_valid_b,
	input wire out_ready,
	input wire out_ready_b,
	output wire [W-1:0] out_data
);
`ifdef SYNTH_ASIC
	localparam integer SL_W = 4;
	localparam integer FULL_SL = W / SL_W;
	localparam integer REM_W   = W - FULL_SL * SL_W;
	localparam integer SKID_SL = FULL_SL + ((REM_W > 0) ? 1 : 0);
	localparam integer GRP_SZ  = 4;
	localparam integer N_GRP   = (SKID_SL + GRP_SZ - 1) / GRP_SZ;
	localparam integer TOP_SZ  = 4;
	localparam integer N_TOP   = (N_GRP + TOP_SZ - 1) / TOP_SZ;

	(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0]   skid_valid_t;
	(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0]   out_valid_t;
	(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0]   in_ready_t;

	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0]   skid_valid_g;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0]   out_valid_g;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0]   in_ready_g;

	(* keep = "true", dont_touch = "true" *) reg [SKID_SL-1:0] skid_valid_sl;
	(* keep = "true", dont_touch = "true" *) reg [SKID_SL-1:0] in_ready_sl;

	reg skid_valid;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg skid_valid_b;
	reg [W-1:0] r_out_data;
	reg [W-1:0] r_skid_data;
	assign out_data = r_out_data;

	wire [N_TOP-1:0] t_skid_rdy;
	wire [N_TOP-1:0] t_pass_ok;
	wire [N_TOP-1:0] t_in_rdy;
	wire [N_TOP-1:0] t_clr_skid;
	wire [N_TOP-1:0] t_set_skid;

	wire [N_GRP-1:0] g_skid_rdy;
	wire [N_GRP-1:0] g_pass_ok;
	wire [N_GRP-1:0] g_in_rdy;
	wire [N_GRP-1:0] g_clr_skid;
	wire [N_GRP-1:0] g_set_skid;
	wire [N_GRP-1:0] g_sl_clr;

	wire [SKID_SL-1:0] load_out_v;
	wire [SKID_SL-1:0] load_skid_v;
	wire [W-1:0]       next_out_v;

	genvar gt, gg, gs;
	generate
		for (gt = 0; gt < N_TOP; gt = gt + 1) begin : g_top
			assign t_skid_rdy[gt] = !clr && skid_valid_t[gt] && out_ready;
			assign t_pass_ok[gt]  = !clr && (out_ready || !out_valid_t[gt]);
			assign t_in_rdy[gt]   = !clr && in_valid && in_ready_t[gt];
			assign t_clr_skid[gt] = t_skid_rdy[gt];
			assign t_set_skid[gt] = !skid_valid_t[gt] && !t_pass_ok[gt] && t_in_rdy[gt];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_t[gt] <= 1'b0;
					out_valid_t[gt]  <= 1'b0;
					in_ready_t[gt]   <= 1'b1;
				end else if (clr) begin
					skid_valid_t[gt] <= 1'b0;
					out_valid_t[gt]  <= 1'b0;
					in_ready_t[gt]   <= 1'b1;
				end else begin
					if (t_clr_skid[gt]) begin
						out_valid_t[gt]  <= 1'b1;
						skid_valid_t[gt] <= 1'b0;
						in_ready_t[gt]   <= 1'b1;
					end else if (!skid_valid_t[gt] && t_pass_ok[gt]) begin
						out_valid_t[gt] <= in_valid;
					end else if (t_set_skid[gt]) begin
						skid_valid_t[gt] <= 1'b1;
						in_ready_t[gt]   <= 1'b0;
					end
				end
			end
		end

		for (gg = 0; gg < N_GRP; gg = gg + 1) begin : g_grp
			localparam integer TIDX = gg / TOP_SZ;
			assign g_skid_rdy[gg] = t_skid_rdy[TIDX] && skid_valid_g[gg];
			assign g_pass_ok[gg]  = t_pass_ok[TIDX] && (out_ready || !out_valid_g[gg]);
			assign g_in_rdy[gg]   = t_in_rdy[TIDX] && in_ready_g[gg];
			assign g_clr_skid[gg] = g_skid_rdy[gg];
			assign g_set_skid[gg] = !skid_valid_g[gg] && !g_pass_ok[gg] && g_in_rdy[gg];
			assign g_sl_clr[gg]   = clr || g_clr_skid[gg];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_g[gg] <= 1'b0;
					out_valid_g[gg]  <= 1'b0;
					in_ready_g[gg]   <= 1'b1;
				end else begin
					if (clr)
						out_valid_g[gg] <= 1'b0;
					else if (g_clr_skid[gg])
						out_valid_g[gg] <= 1'b1;
					else if (!skid_valid_g[gg] && g_pass_ok[gg])
						out_valid_g[gg] <= t_in_rdy[TIDX];

					if (g_sl_clr[gg]) begin
						skid_valid_g[gg] <= 1'b0;
						in_ready_g[gg]   <= 1'b1;
					end else if (g_set_skid[gg]) begin
						skid_valid_g[gg] <= 1'b1;
						in_ready_g[gg]   <= 1'b0;
					end
				end
			end
		end

		for (gs = 0; gs < FULL_SL; gs = gs + 1) begin : g_full
			localparam integer GIDX = gs / GRP_SZ;
			assign load_out_v[gs]  = (g_skid_rdy[GIDX] && skid_valid_sl[gs]) ||
				(!skid_valid_sl[gs] && g_in_rdy[GIDX] && g_pass_ok[GIDX]);
			assign load_skid_v[gs] = g_in_rdy[GIDX] && in_ready_sl[gs];
			assign next_out_v[gs*SL_W +: SL_W] = skid_valid_sl[gs] ?
				r_skid_data[gs*SL_W +: SL_W] : in_data[gs*SL_W +: SL_W];
			always @(posedge clk) begin
				if (load_skid_v[gs])
					r_skid_data[gs*SL_W +: SL_W] <= in_data[gs*SL_W +: SL_W];
				if (load_out_v[gs])
					r_out_data[gs*SL_W +: SL_W] <= next_out_v[gs*SL_W +: SL_W];
			end
		end

		if (REM_W > 0) begin : g_rem
			localparam integer R0 = FULL_SL * SL_W;
			localparam integer RS = FULL_SL;
			localparam integer GIDX = RS / GRP_SZ;
			assign load_out_v[RS]  = (g_skid_rdy[GIDX] && skid_valid_sl[RS]) ||
				(!skid_valid_sl[RS] && g_in_rdy[GIDX] && g_pass_ok[GIDX]);
			assign load_skid_v[RS] = g_in_rdy[GIDX] && in_ready_sl[RS];
			assign next_out_v[R0 +: REM_W] = skid_valid_sl[RS] ?
				r_skid_data[R0 +: REM_W] : in_data[R0 +: REM_W];
			always @(posedge clk) begin
				if (load_skid_v[RS])
					r_skid_data[R0 +: REM_W] <= in_data[R0 +: REM_W];
				if (load_out_v[RS])
					r_out_data[R0 +: REM_W] <= next_out_v[R0 +: REM_W];
			end
		end

		for (gs = 0; gs < SKID_SL; gs = gs + 1) begin : g_sl_ctl
			localparam integer GIDX = gs / GRP_SZ;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					skid_valid_sl[gs] <= 1'b0;
					in_ready_sl[gs]   <= 1'b1;
				end else begin
					if (g_sl_clr[GIDX]) begin
						skid_valid_sl[gs] <= 1'b0;
						in_ready_sl[gs]   <= 1'b1;
					end else if (g_set_skid[GIDX]) begin
						skid_valid_sl[gs] <= 1'b1;
						in_ready_sl[gs]   <= 1'b0;
					end
				end
			end
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			in_ready   <= 1'b1;
			in_ready_b <= 1'b1;
			out_valid  <= 1'b0;
			out_valid_b <= 1'b0;
			skid_valid <= 1'b0;
			skid_valid_b <= 1'b0;
		end else if (clr) begin
			in_ready   <= 1'b1;
			in_ready_b <= 1'b1;
			out_valid  <= 1'b0;
			out_valid_b <= 1'b0;
			skid_valid <= 1'b0;
			skid_valid_b <= 1'b0;
		end else begin
			if (skid_valid) begin
				if (out_ready) begin
					out_valid  <= 1'b1;
					out_valid_b <= 1'b1;
					skid_valid <= 1'b0;
					skid_valid_b <= 1'b0;
					in_ready   <= 1'b1;
					in_ready_b <= 1'b1;
				end
			end else begin
				if (out_ready || !out_valid) begin
					out_valid <= in_valid;
					out_valid_b <= in_valid;
				end else if (in_valid && in_ready) begin
					skid_valid <= 1'b1;
					skid_valid_b <= 1'b1;
					in_ready   <= 1'b0;
					in_ready_b <= 1'b0;
				end
			end
		end
	end
`else
	reg skid_valid;
	(* keep = "true", dont_touch = "true", equivalent_register_removal = "no" *) reg skid_valid_b;

	wire load_out_raw = skid_valid ? out_ready : (in_valid && (out_ready || !out_valid));
	wire load_skid_raw = in_valid && in_ready && !out_ready && out_valid;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			in_ready   <= 1'b1;
			in_ready_b <= 1'b1;
			out_valid  <= 1'b0;
			out_valid_b <= 1'b0;
			skid_valid <= 1'b0;
			skid_valid_b <= 1'b0;
		end else if (clr) begin
			in_ready   <= 1'b1;
			in_ready_b <= 1'b1;
			out_valid  <= 1'b0;
			out_valid_b <= 1'b0;
			skid_valid <= 1'b0;
			skid_valid_b <= 1'b0;
		end else begin
			if (skid_valid) begin
				if (out_ready) begin
					out_valid  <= 1'b1;
					out_valid_b <= 1'b1;
					skid_valid <= 1'b0;
					skid_valid_b <= 1'b0;
					in_ready   <= 1'b1;
					in_ready_b <= 1'b1;
				end
			end else begin
				if (out_ready || !out_valid) begin
					out_valid <= in_valid;
					out_valid_b <= in_valid;
				end else if (in_valid && in_ready) begin
					skid_valid <= 1'b1;
					skid_valid_b <= 1'b1;
					in_ready   <= 1'b0;
					in_ready_b <= 1'b0;
				end
			end
		end
	end

	localparam NUM_SLICES = (W + 15) / 16;
	reg [W-1:0] r_out_data;
	reg [W-1:0] r_skid_data;
	assign out_data = r_out_data;

	genvar si;
	generate
		for (si = 0; si < NUM_SLICES; si = si + 1) begin : g_slice
			localparam LO = si * 16;
			localparam HI = (si == NUM_SLICES - 1) ? (W - 1) : (si * 16 + 15);

`ifdef SYNTH_KINTEX7
			(* keep = "true", dont_touch = "true" *) wire ld_out_b;
			(* keep = "true", dont_touch = "true" *) wire ld_skid_b;
			(* keep = "true", dont_touch = "true" *) wire sk_valid_b;
			LUT4 #(.INIT(16'hF0C4)) u_ldo (
				.I0((si < 3) ? out_valid_b : out_valid),
				.I1(in_valid),
				.I2(out_ready),
				.I3(skid_valid),
				.O(ld_out_b)
			);
			LUT4 #(.INIT(16'h0080)) u_lds (
				.I0(out_valid_b),
				.I1(in_valid_b),
				.I2(in_ready),
				.I3(out_ready_b),
				.O(ld_skid_b)
			);
			LUT1 #(.INIT(2'b10)) u_skv (.I0(skid_valid_b), .O(sk_valid_b));
`elsif SYNTH_KINTEX_ULTRASCALE
			(* keep = "true", dont_touch = "true" *) wire ld_out_b;
			(* keep = "true", dont_touch = "true" *) wire ld_skid_b;
			(* keep = "true", dont_touch = "true" *) wire sk_valid_b;
			LUT4 #(.INIT(16'hF0C4)) u_ldo (
				.I0((si < 3) ? out_valid_b : out_valid),
				.I1(in_valid),
				.I2(out_ready),
				.I3(skid_valid),
				.O(ld_out_b)
			);
			LUT4 #(.INIT(16'h0080)) u_lds (
				.I0(out_valid_b),
				.I1(in_valid_b),
				.I2(in_ready),
				.I3(out_ready_b),
				.O(ld_skid_b)
			);
			assign sk_valid_b = skid_valid;
`else
			wire ld_out_b = load_out_raw;
			wire ld_skid_b = load_skid_raw;
			wire sk_valid_b = skid_valid;
`endif

			always @(posedge clk) begin
				if (ld_skid_b)
					r_skid_data[HI:LO] <= in_data[HI:LO];
				if (ld_out_b)
					r_out_data[HI:LO] <= sk_valid_b ? r_skid_data[HI:LO] : in_data[HI:LO];
			end
		end
	endgenerate
`endif
endmodule

`default_nettype wire
