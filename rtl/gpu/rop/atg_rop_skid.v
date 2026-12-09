/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_skid: fanout-buffered register slice / skid buffer for ROP.
 * Compliant with ASIC 5nm 1.5 GHz / Kintex-7 fanout <= 16 limits.
 */

`timescale 1ns / 1ps
`default_nettype none

`ifndef SYNTH_ASIC
(* keep_hierarchy = "yes" *)
`endif
module atg_rop_skid #(
	parameter W = 32
) (
	input wire clk,
	input wire rst_n,

	input wire in_valid,
	output wire in_ready,
	input wire [W-1:0] in_data,

	output wire out_valid,
	input wire out_ready,
	output wire [W-1:0] out_data
);
`ifdef SYNTH_ASIC
	am_skid #(.W(W), .RST_DATA(0)) u_asic_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(in_valid),
		.in_ready(in_ready),
		.in_data(in_data),
		.out_valid(out_valid),
		.out_ready(out_ready),
		.out_data(out_data)
	);
`else
	reg r_in_ready, r_out_valid;
	assign in_ready = r_in_ready;
	assign out_valid = r_out_valid;
	reg skid_valid;

	wire rdy_gate_w = skid_valid || in_valid;
	wire bypass_w   = !skid_valid && in_valid && !r_out_valid;
	wire load_out_raw = !(!(out_ready && rdy_gate_w) && !bypass_w);
	wire load_skid_raw = in_valid && r_in_ready && !out_ready && r_out_valid;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_in_ready   <= 1'b1;
			r_out_valid  <= 1'b0;
			skid_valid   <= 1'b0;
		end else begin
			if (skid_valid) begin
				if (out_ready) begin
					r_out_valid  <= 1'b1;
					skid_valid   <= 1'b0;
					r_in_ready   <= 1'b1;
				end
			end else begin
				if (out_ready || !r_out_valid) begin
					r_out_valid <= in_valid;
				end else if (in_valid && r_in_ready) begin
					skid_valid <= 1'b1;
					r_in_ready <= 1'b0;
				end
			end
		end
	end

	localparam NUM_SLICES = (W + 11) / 12;
	localparam NUM_GROUPS = (NUM_SLICES + 15) / 16;

	reg [W-1:0] r_out_data;
	reg [W-1:0] r_skid_data;
	assign out_data = r_out_data;

	wire [NUM_GROUPS-1:0] ld_out_grp;
	wire [NUM_GROUPS-1:0] ld_skid_grp;
	wire [NUM_GROUPS-1:0] sk_val_grp;

	genvar gi, si;
	generate
		for (gi = 0; gi < NUM_GROUPS; gi = gi + 1) begin : g_grp
`ifdef SYNTH_KINTEX7
			(* keep = "true", dont_touch = "true" *) wire ldo_g;
			(* keep = "true", dont_touch = "true" *) wire lds_g;
			(* keep = "true", dont_touch = "true" *) wire skv_g;
			LUT1 #(.INIT(2'b10)) u_g_ldo (.I0(load_out_raw), .O(ldo_g));
			LUT1 #(.INIT(2'b10)) u_g_lds (.I0(load_skid_raw), .O(lds_g));
			LUT1 #(.INIT(2'b10)) u_g_skv (.I0(skid_valid), .O(skv_g));
			assign ld_out_grp[gi] = ldo_g;
			assign ld_skid_grp[gi] = lds_g;
			assign sk_val_grp[gi] = skv_g;
`elsif SYNTH_KINTEX_ULTRASCALE
			(* keep = "true", dont_touch = "true" *) wire ldo_g;
			(* keep = "true", dont_touch = "true" *) wire lds_g;
			(* keep = "true", dont_touch = "true" *) wire skv_g;
			assign ldo_g = load_out_raw;
			assign lds_g = load_skid_raw;
			assign skv_g = skid_valid;
			assign ld_out_grp[gi] = ldo_g;
			assign ld_skid_grp[gi] = lds_g;
			assign sk_val_grp[gi] = skv_g;
`else
			assign ld_out_grp[gi] = load_out_raw;
			assign ld_skid_grp[gi] = load_skid_raw;
			assign sk_val_grp[gi] = skid_valid;
`endif
		end

		for (si = 0; si < NUM_SLICES; si = si + 1) begin : g_slice
			localparam LO = si * 12;
			localparam HI = (si == NUM_SLICES - 1) ? (W - 1) : (si * 12 + 11);
			localparam GRP_IDX = si / 16;

`ifdef SYNTH_KINTEX7
			(* keep = "true", dont_touch = "true" *) wire ld_out_b;
			(* keep = "true", dont_touch = "true" *) wire ld_skid_b;
			(* keep = "true", dont_touch = "true" *) wire sk_valid_b;
			LUT1 #(.INIT(2'b10)) u_ldo (.I0(ld_out_grp[GRP_IDX]), .O(ld_out_b));
			LUT1 #(.INIT(2'b10)) u_lds (.I0(ld_skid_grp[GRP_IDX]), .O(ld_skid_b));
			LUT1 #(.INIT(2'b10)) u_skv (.I0(sk_val_grp[GRP_IDX]), .O(sk_valid_b));
`elsif SYNTH_KINTEX_ULTRASCALE
			(* keep = "true", dont_touch = "true" *) wire ld_out_b;
			(* keep = "true", dont_touch = "true" *) wire ld_skid_b;
			(* keep = "true", dont_touch = "true" *) wire sk_valid_b;
			assign ld_out_b = ld_out_grp[GRP_IDX];
			assign ld_skid_b = ld_skid_grp[GRP_IDX];
			assign sk_valid_b = sk_val_grp[GRP_IDX];
`else
			wire ld_out_b = ld_out_grp[GRP_IDX];
			wire ld_skid_b = ld_skid_grp[GRP_IDX];
			wire sk_valid_b = sk_val_grp[GRP_IDX];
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

`ifndef SYNTH_ASIC
(* keep_hierarchy = "yes" *)
`endif
module atg_rop_skid_rep #(
	parameter W = 563,
	parameter R_W = 10
) (
	input wire clk,
	input wire rst_n,

	input wire in_valid,
	output reg in_ready,
	input wire [W-1:0] in_data,

	output reg out_valid,
	input wire [R_W-1:0] out_ready_vec,
	output wire [W-1:0] out_data
);
	localparam SLICE_W = (R_W >= 10) ? (R_W - 1) : R_W;
	localparam CTRL_R  = R_W - 1;
	reg skid_valid;
	localparam NUM_SLICES = (W + 11) / 12;

	reg [W-1:0] r_out_data;
	reg [W-1:0] r_skid_data;
	assign out_data = r_out_data;

	wire [R_W-1:0] in_valid_g;
`ifdef SYNTH_KINTEX7
	wire [NUM_SLICES-1:0] skid_valid_s;
	wire [SLICE_W-1:0] skid_valid_g, out_valid_g, in_ready_g;
	wire [SLICE_W-1:0] skid_valid_gb, out_valid_gb, in_ready_gb;
	wire [SLICE_W-1:0] in_valid_ga, in_valid_gb;
	localparam integer RST_S_N = (NUM_SLICES + 7) / 8;
	wire rst_sync_c;
	wire [1:0] rst_mid, in_valid_mid;
	wire [SLICE_W-1:0] rst_sync_g;
	wire [RST_S_N-1:0] rst_sync_s;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_rstc (.I0(rst_n), .O(rst_sync_c));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rstm0 (.I0(rst_n), .O(rst_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rstm1 (.I0(rst_n), .O(rst_mid[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ivm0  (.I0(in_valid), .O(in_valid_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ivm1  (.I0(in_valid), .O(in_valid_mid[1]));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [NUM_SLICES-1:0] skid_valid_s;
	wire [SLICE_W-1:0] skid_valid_g, out_valid_g, in_ready_g;
	wire [SLICE_W-1:0] skid_valid_gb, out_valid_gb, in_ready_gb;
	wire [SLICE_W-1:0] in_valid_ga, in_valid_gb;
	localparam integer RST_S_N = (NUM_SLICES + 7) / 8;
	wire rst_sync_c;
	wire [1:0] rst_mid, in_valid_mid;
	wire [SLICE_W-1:0] rst_sync_g;
	wire [RST_S_N-1:0] rst_sync_s;
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_rstc (.I0(rst_n), .O(rst_sync_c));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rstm0 (.I0(rst_n), .O(rst_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_rstm1 (.I0(rst_n), .O(rst_mid[1]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ivm0  (.I0(in_valid), .O(in_valid_mid[0]));
	(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ivm1  (.I0(in_valid), .O(in_valid_mid[1]));
`else
	localparam integer SL_W_A = 7;
	localparam integer GRP_SZ_A = 6;
	localparam integer NUM_SL_A = (W + SL_W_A - 1) / SL_W_A;
	localparam integer N_GRP_A = (NUM_SL_A + GRP_SZ_A - 1) / GRP_SZ_A;
	localparam integer N_RST_G = (N_GRP_A + 4) / 5;
	localparam integer N_RST_SL = (NUM_SL_A + 13) / 14;
	(* keep = "true", dont_touch = "true" *) reg [NUM_SL_A-1:0] skid_valid_sl;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP_A-1:0] skid_valid_g, out_valid_g, in_ready_g;
	(* keep = "true", dont_touch = "true" *) wire [N_RST_G-1:0] rst_inv_g;
	(* keep = "true", dont_touch = "true" *) wire [N_RST_SL-1:0] rst_inv_sl;
`endif
	genvar gr, si;
	generate
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
		for (gr = 0; gr < N_RST_G; gr = gr + 1) begin : g_rst_ga
			(* keep = "true", dont_touch = "true" *) wire r_i = !rst_n;
			assign rst_inv_g[gr] = r_i;
		end
		for (gr = 0; gr < N_RST_SL; gr = gr + 1) begin : g_rst_sla
			(* keep = "true", dont_touch = "true" *) wire r_i = !rst_n;
			assign rst_inv_sl[gr] = r_i;
		end
`endif
		for (gr = 0; gr < R_W; gr = gr + 1) begin : g_iv
`ifdef SYNTH_KINTEX7
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iv (.I0(in_valid_mid[gr >= 8]), .O(in_valid_g[gr]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign in_valid_g[gr] = in_valid;
`else
			(* keep = "true", dont_touch = "true" *) wire iv_b = !(!in_valid);
			assign in_valid_g[gr] = iv_b;
`endif
		end
`ifdef SYNTH_KINTEX7
		for (gr = 0; gr < SLICE_W; gr = gr + 1) begin : g_rst_g
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_rstg (.I0(rst_mid[gr >= 8]), .O(rst_sync_g[gr]));
		end
		for (gr = 0; gr < RST_S_N; gr = gr + 1) begin : g_rst_s
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_rsts (.I0(rst_n), .O(rst_sync_s[gr]));
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		for (gr = 0; gr < SLICE_W; gr = gr + 1) begin : g_rst_g
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_rstg (.I0(rst_mid[gr >= 8]), .O(rst_sync_g[gr]));
		end
		for (gr = 0; gr < RST_S_N; gr = gr + 1) begin : g_rst_s
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'b01)) u_rsts (.I0(rst_n), .O(rst_sync_s[gr]));
		end
`endif
	endgenerate

`ifdef SYNTH_KINTEX7
	always @(posedge clk or posedge rst_sync_c) begin
		if (rst_sync_c) begin
`elsif SYNTH_KINTEX_ULTRASCALE
	always @(posedge clk or posedge rst_sync_c) begin
		if (rst_sync_c) begin
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
`endif
			in_ready   <= 1'b1;
			out_valid  <= 1'b0;
			skid_valid <= 1'b0;
		end else begin
			if (skid_valid) begin
				if (out_ready_vec[CTRL_R]) begin
					out_valid  <= 1'b1;
					skid_valid <= 1'b0;
					in_ready   <= 1'b1;
				end
			end else begin
				if (out_ready_vec[CTRL_R] || !out_valid) begin
					out_valid <= in_valid_g[CTRL_R];
				end else if (in_valid_g[CTRL_R] && in_ready) begin
					skid_valid <= 1'b1;
					in_ready   <= 1'b0;
				end
			end
		end
	end

	generate
`ifdef SYNTH_KINTEX7
		for (gr = 0; gr < SLICE_W; gr = gr + 1) begin : g_ctrl_g
			(* keep = "true", dont_touch = "true" *) reg in_ready_gr, out_valid_gr, skid_valid_gr;
			(* keep = "true", dont_touch = "true" *) reg in_ready_gr_b, out_valid_gr_b, skid_valid_gr_b;
			assign in_ready_g[gr]   = in_ready_gr;
			assign out_valid_g[gr]  = out_valid_gr;
			assign skid_valid_g[gr] = skid_valid_gr;
			assign in_ready_gb[gr]   = in_ready_gr_b;
			assign out_valid_gb[gr]  = out_valid_gr_b;
			assign skid_valid_gb[gr] = skid_valid_gr_b;
			wire or_a, or_b;
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ora_c (.O(or_a), .I0(out_ready_vec[gr]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_orb_c (.O(or_b), .I0(out_ready_vec[gr]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_iva (.O(in_valid_ga[gr]), .I0(in_valid_g[gr]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ivb (.O(in_valid_gb[gr]), .I0(in_valid_g[gr]));
			always @(posedge clk or posedge rst_sync_g[gr]) begin
				if (rst_sync_g[gr]) begin
					in_ready_gr     <= 1'b1;
					out_valid_gr    <= 1'b0;
					skid_valid_gr   <= 1'b0;
					in_ready_gr_b   <= 1'b1;
					out_valid_gr_b  <= 1'b0;
					skid_valid_gr_b <= 1'b0;
				end else begin
					if (skid_valid_gr) begin
						if (or_a) begin
							out_valid_gr  <= 1'b1;
							skid_valid_gr <= 1'b0;
							in_ready_gr   <= 1'b1;
						end
					end else begin
						if (or_a || !out_valid_gr) begin
							out_valid_gr <= in_valid_g[gr];
						end else if (in_valid_g[gr] && in_ready_gr) begin
							skid_valid_gr <= 1'b1;
							in_ready_gr   <= 1'b0;
						end
					end
					if (skid_valid_gr_b) begin
						if (or_b) begin
							out_valid_gr_b  <= 1'b1;
							skid_valid_gr_b <= 1'b0;
							in_ready_gr_b   <= 1'b1;
						end
					end else begin
						if (or_b || !out_valid_gr_b) begin
							out_valid_gr_b <= in_valid_g[gr];
						end else if (in_valid_g[gr] && in_ready_gr_b) begin
							skid_valid_gr_b <= 1'b1;
							in_ready_gr_b   <= 1'b0;
						end
					end
				end
			end
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		for (gr = 0; gr < SLICE_W; gr = gr + 1) begin : g_ctrl_g
			(* keep = "true", dont_touch = "true" *) reg in_ready_gr, out_valid_gr, skid_valid_gr;
			(* keep = "true", dont_touch = "true" *) reg in_ready_gr_b, out_valid_gr_b, skid_valid_gr_b;
			assign in_ready_g[gr]   = in_ready_gr;
			assign out_valid_g[gr]  = out_valid_gr;
			assign skid_valid_g[gr] = skid_valid_gr;
			assign in_ready_gb[gr]   = in_ready_gr_b;
			assign out_valid_gb[gr]  = out_valid_gr_b;
			assign skid_valid_gb[gr] = skid_valid_gr_b;
			wire or_a, or_b;
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ora_c (.O(or_a), .I0(out_ready_vec[gr]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_orb_c (.O(or_b), .I0(out_ready_vec[gr]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_iva (.O(in_valid_ga[gr]), .I0(in_valid_g[gr]));
			(* keep = "true", dont_touch = "true" *) LUT1 #(.INIT(2'h2)) u_ivb (.O(in_valid_gb[gr]), .I0(in_valid_g[gr]));
			always @(posedge clk or posedge rst_sync_g[gr]) begin
				if (rst_sync_g[gr]) begin
					in_ready_gr     <= 1'b1;
					out_valid_gr    <= 1'b0;
					skid_valid_gr   <= 1'b0;
					in_ready_gr_b   <= 1'b1;
					out_valid_gr_b  <= 1'b0;
					skid_valid_gr_b <= 1'b0;
				end else begin
					if (skid_valid_gr) begin
						if (or_a) begin
							out_valid_gr  <= 1'b1;
							skid_valid_gr <= 1'b0;
							in_ready_gr   <= 1'b1;
						end
					end else begin
						if (or_a || !out_valid_gr) begin
							out_valid_gr <= in_valid_g[gr];
						end else if (in_valid_g[gr] && in_ready_gr) begin
							skid_valid_gr <= 1'b1;
							in_ready_gr   <= 1'b0;
						end
					end
					if (skid_valid_gr_b) begin
						if (or_b) begin
							out_valid_gr_b  <= 1'b1;
							skid_valid_gr_b <= 1'b0;
							in_ready_gr_b   <= 1'b1;
						end
					end else begin
						if (or_b || !out_valid_gr_b) begin
							out_valid_gr_b <= in_valid_g[gr];
						end else if (in_valid_g[gr] && in_ready_gr_b) begin
							skid_valid_gr_b <= 1'b1;
							in_ready_gr_b   <= 1'b0;
						end
					end
				end
			end
		end
`else
		for (gr = 0; gr < N_GRP_A; gr = gr + 1) begin : g_ctrl_a
			localparam integer R_G = gr % R_W;
			localparam integer RG_RST = gr / 5;
			wire g_in_rdy_w   = in_valid_g[R_G] && in_ready_g[gr];
			wire g_pass_ok_w  = out_ready_vec[R_G] || !out_valid_g[gr];
			wire g_clr_skid_w = skid_valid_g[gr] && out_ready_vec[R_G];
			wire g_set_skid_w = !skid_valid_g[gr] && !g_pass_ok_w && g_in_rdy_w;
			wire g_skid_nxt_w = !out_ready_vec[R_G] && (skid_valid_g[gr] || (out_valid_g[gr] && g_in_rdy_w));
			always @(posedge clk or posedge rst_inv_g[RG_RST]) begin
				if (rst_inv_g[RG_RST]) begin
					skid_valid_g[gr] <= 1'b0;
					out_valid_g[gr]  <= 1'b0;
					in_ready_g[gr]   <= 1'b1;
				end else begin
					skid_valid_g[gr] <= g_skid_nxt_w;
					in_ready_g[gr]   <= !g_skid_nxt_w;
					if (skid_valid_g[gr] ? out_ready_vec[R_G] : g_pass_ok_w)
						out_valid_g[gr] <= skid_valid_g[gr] ? 1'b1 : in_valid_g[R_G];
				end
			end
		end

		for (si = 0; si < NUM_SL_A; si = si + 1) begin : g_slice
			localparam LO = si * SL_W_A;
			localparam HI = (si == NUM_SL_A - 1) ? (W - 1) : (si * SL_W_A + SL_W_A - 1);
			localparam integer G_IDX = si / GRP_SZ_A;
			localparam integer SL_RST = si / 14;
			wire g_clr_w  = g_ctrl_a[G_IDX].g_clr_skid_w;
			wire g_set_w  = g_ctrl_a[G_IDX].g_set_skid_w;
			wire g_inr_w  = g_ctrl_a[G_IDX].g_in_rdy_w;
			wire g_pass_w = g_ctrl_a[G_IDX].g_pass_ok_w;
			always @(posedge clk or posedge rst_inv_sl[SL_RST]) begin
				if (rst_inv_sl[SL_RST])
					skid_valid_sl[si] <= 1'b0;
				else if (g_clr_w)
					skid_valid_sl[si] <= 1'b0;
				else if (g_set_w)
					skid_valid_sl[si] <= 1'b1;
			end
			wire ld_out_b  = (g_clr_w && skid_valid_sl[si]) || (!skid_valid_sl[si] && g_inr_w && g_pass_w);
			wire ld_skid_b = g_inr_w && !skid_valid_sl[si];
			always @(posedge clk) begin
				if (ld_skid_b)
					r_skid_data[HI:LO] <= in_data[HI:LO];
				if (ld_out_b)
					r_out_data[HI:LO] <= skid_valid_sl[si] ? r_skid_data[HI:LO] : in_data[HI:LO];
			end
		end
`endif

`ifdef SYNTH_KINTEX7
		for (si = 0; si < NUM_SLICES; si = si + 1) begin : g_slice
			localparam LO = si * 12;
			localparam HI = (si == NUM_SLICES - 1) ? (W - 1) : (si * 12 + 11);
			localparam integer R_IDX = si % SLICE_W;
			localparam integer IS_HI = (si >= (NUM_SLICES / 2));
			wire s_or  = out_ready_vec[R_IDX];
			wire s_iv  = IS_HI ? in_valid_gb[R_IDX]  : in_valid_ga[R_IDX];
			wire s_sk  = IS_HI ? skid_valid_gb[R_IDX] : skid_valid_g[R_IDX];
			wire s_ov  = IS_HI ? out_valid_gb[R_IDX]  : out_valid_g[R_IDX];
			wire s_ir  = IS_HI ? in_ready_gb[R_IDX]   : in_ready_g[R_IDX];
			(* keep = "true", dont_touch = "true" *) reg skid_valid_si;
			assign skid_valid_s[si] = skid_valid_si;
			always @(posedge clk or posedge rst_sync_s[si / 8]) begin
				if (rst_sync_s[si / 8]) begin
					skid_valid_si <= 1'b0;
				end else if (s_sk) begin
					if (s_or)
						skid_valid_si <= 1'b0;
				end else if (!s_or && s_ov && s_iv && s_ir) begin
					skid_valid_si <= 1'b1;
				end
			end
			wire ld_out_b, ld_skid_b;
			(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'hA8B8)) u_ldo (
				.I0(s_or), .I1(s_sk),
				.I2(s_iv), .I3(s_ov),
				.O(ld_out_b)
			);
			(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'h4000)) u_lds (
				.I0(s_or), .I1(s_iv),
				.I2(s_ir), .I3(s_ov),
				.O(ld_skid_b)
			);
			always @(posedge clk) begin
				if (ld_skid_b)
					r_skid_data[HI:LO] <= in_data[HI:LO];
				if (ld_out_b)
					r_out_data[HI:LO] <= skid_valid_s[si] ? r_skid_data[HI:LO] : in_data[HI:LO];
			end
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		for (si = 0; si < NUM_SLICES; si = si + 1) begin : g_slice
			localparam LO = si * 12;
			localparam HI = (si == NUM_SLICES - 1) ? (W - 1) : (si * 12 + 11);
			localparam integer R_IDX = si % SLICE_W;
			localparam integer IS_HI = (si >= (NUM_SLICES / 2));
			wire s_or  = out_ready_vec[R_IDX];
			wire s_iv  = IS_HI ? in_valid_gb[R_IDX]  : in_valid_ga[R_IDX];
			wire s_sk  = IS_HI ? skid_valid_gb[R_IDX] : skid_valid_g[R_IDX];
			wire s_ov  = IS_HI ? out_valid_gb[R_IDX]  : out_valid_g[R_IDX];
			wire s_ir  = IS_HI ? in_ready_gb[R_IDX]   : in_ready_g[R_IDX];
			(* keep = "true", dont_touch = "true" *) reg skid_valid_si;
			assign skid_valid_s[si] = skid_valid_si;
			always @(posedge clk or posedge rst_sync_s[si / 8]) begin
				if (rst_sync_s[si / 8]) begin
					skid_valid_si <= 1'b0;
				end else if (s_sk) begin
					if (s_or)
						skid_valid_si <= 1'b0;
				end else if (!s_or && s_ov && s_iv && s_ir) begin
					skid_valid_si <= 1'b1;
				end
			end
			wire ld_out_b, ld_skid_b;
			(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'hA8B8)) u_ldo (
				.I0(s_or), .I1(s_sk),
				.I2(s_iv), .I3(s_ov),
				.O(ld_out_b)
			);
			(* keep = "true", dont_touch = "true" *) LUT4 #(.INIT(16'h4000)) u_lds (
				.I0(s_or), .I1(s_iv),
				.I2(s_ir), .I3(s_ov),
				.O(ld_skid_b)
			);
			always @(posedge clk) begin
				if (ld_skid_b)
					r_skid_data[HI:LO] <= in_data[HI:LO];
				if (ld_out_b)
					r_out_data[HI:LO] <= skid_valid_s[si] ? r_skid_data[HI:LO] : in_data[HI:LO];
			end
		end
`endif
	endgenerate

endmodule

`default_nettype wire
