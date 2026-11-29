/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_asm: an assembly buffer of the MC's root (spec/gpu/mc/atg_mc.md):
 * it takes a request's header flit and, for a write, its data flit from
 * the tree (t_*), and offers the complete request (full, head, data) until
 * take.  A flit is taken when the buffer is empty or its request is taken
 * in the same cycle (t_ready).  rst_n and flush empty it.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_asm #(
	parameter LINE_BYTES = 32
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire t_valid,
	output wire t_ready,
	input wire [LINE_BYTES*8-1:0] t_data,
	input wire t_last,
	input wire t_ap,
	output reg full,
	output reg [LINE_BYTES*8-1:0] head,
	output reg [LINE_BYTES*8-1:0] data,
	output wire ap_ok,
	input wire take
);
	reg ap_ok_r;
`ifdef SYNTH_KINTEX7
	reg ap_clr_r;
	assign ap_ok = ap_ok_r & !ap_clr_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg ap_clr_r;
	assign ap_ok = ap_ok_r & !ap_clr_r;
`else
	assign ap_ok = ap_ok_r;
`endif
	/* A write's header is in, its data flit is not. */
	reg hdr;

	assign t_ready = !full;

	wire head_en = t_valid && t_ready && !hdr;
	wire data_en = t_valid && hdr;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			hdr <= 1'b0;
			full <= 1'b0;
		end else if (flush) begin
			hdr <= 1'b0;
			full <= 1'b0;
		end else begin
			if (take)
				full <= 1'b0;
			if (t_valid && t_ready) begin
				if (!hdr) begin
					hdr <= !t_last;
					full <= t_last;
				end else begin
					hdr <= 1'b0;
					full <= 1'b1;
				end
			end
		end
	end

`ifdef SYNTH_KINTEX7
	wire [2:0] tv_g, hdr_g;
	wire [1:0] full_g;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_tv0  (.I0(t_valid), .O(tv_g[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_tv1  (.I0(t_valid), .O(tv_g[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_tv2  (.I0(t_valid), .O(tv_g[2]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_hdr0 (.I0(hdr),     .O(hdr_g[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_hdr1 (.I0(hdr),     .O(hdr_g[1]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_hdr2 (.I0(hdr),     .O(hdr_g[2]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fl0  (.I0(full),    .O(full_g[0]));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_fl1  (.I0(full),    .O(full_g[1]));

	localparam NSLICE = (LINE_BYTES * 8) / 16;
	wire [NSLICE-1:0] head_en_b, data_en_b;
	genvar gs;
	generate
		for (gs = 0; gs < NSLICE; gs = gs + 1) begin : g_en_buf
			localparam HGRP = (gs >= 11) ? 2 : ((gs >= 5) ? 1 : 0);
			localparam FGRP = (gs >= 8) ? 1 : 0;
			/* head_en = t_valid && !hdr && !full in 1 LUT4 */
			(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_he (
				.I0(tv_g[HGRP]), .I1(full_g[FGRP]), .I2(1'b0), .I3(hdr_g[HGRP]),
				.O(head_en_b[gs])
			);
			/* data_en = t_valid && hdr in 1 LUT2 (full is always 0 when hdr is 1) */
			(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h8)) u_de (
				.I0(tv_g[HGRP]), .I1(hdr_g[HGRP]), .O(data_en_b[gs])
			);
			always @(posedge clk) begin
				if (head_en_b[gs])
					head[gs*16 +: 16] <= t_data[gs*16 +: 16];
				if (data_en_b[gs])
					data[gs*16 +: 16] <= t_data[gs*16 +: 16];
			end
		end
	endgenerate
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ap_ok_r  <= 1'b0;
			ap_clr_r <= 1'b1;
		end else begin
			if (flush)
				ap_clr_r <= 1'b1;
			else if (head_en_b[0])
				ap_clr_r <= 1'b0;
			if (head_en_b[0])
				ap_ok_r <= t_ap;
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [2:0] tv_g, hdr_g;
	wire [1:0] full_g;
	assign tv_g[0] = t_valid;
	assign tv_g[1] = t_valid;
	assign tv_g[2] = t_valid;
	assign hdr_g[0] = hdr;
	assign hdr_g[1] = hdr;
	assign hdr_g[2] = hdr;
	assign full_g[0] = full;
	assign full_g[1] = full;

	localparam NSLICE = (LINE_BYTES * 8) / 16;
	wire [NSLICE-1:0] head_en_b, data_en_b;
	genvar gs;
	generate
		for (gs = 0; gs < NSLICE; gs = gs + 1) begin : g_en_buf
			localparam HGRP = (gs >= 11) ? 2 : ((gs >= 5) ? 1 : 0);
			localparam FGRP = (gs >= 8) ? 1 : 0;
			/* head_en = t_valid && !hdr && !full in 1 LUT4 */
			(* DONT_TOUCH = "TRUE" *) LUT4 #(.INIT(16'h0002)) u_he (
				.I0(tv_g[HGRP]), .I1(full_g[FGRP]), .I2(1'b0), .I3(hdr_g[HGRP]),
				.O(head_en_b[gs])
			);
			/* data_en = t_valid && hdr in 1 LUT2 (full is always 0 when hdr is 1) */
			(* DONT_TOUCH = "TRUE" *) LUT2 #(.INIT(4'h8)) u_de (
				.I0(tv_g[HGRP]), .I1(hdr_g[HGRP]), .O(data_en_b[gs])
			);
			always @(posedge clk) begin
				if (head_en_b[gs])
					head[gs*16 +: 16] <= t_data[gs*16 +: 16];
				if (data_en_b[gs])
					data[gs*16 +: 16] <= t_data[gs*16 +: 16];
			end
		end
	endgenerate
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ap_ok_r  <= 1'b0;
			ap_clr_r <= 1'b1;
		end else begin
			if (flush)
				ap_clr_r <= 1'b1;
			else if (head_en_b[0])
				ap_clr_r <= 1'b0;
			if (head_en_b[0])
				ap_ok_r <= t_ap;
		end
	end
`else
	/*
	 * ASIC 13-FO4 / FO <= 16 fanout tree for head_en, data_en, flush, take, t_last:
	 * 3 levels (top -> group -> 8-bit slice) gated by unique dont_touch FFs so
	 * t_valid, t_last, take, flush, and every gate stay <= 16 loads.
	 */
	localparam integer SL_W   = 8;
	localparam integer NSL    = (LINE_BYTES * 8) / SL_W;
	localparam integer GRP_SZ = 8;
	localparam integer N_GRP  = (NSL + GRP_SZ - 1) / GRP_SZ;
	localparam integer TOP_SZ = 4;
	localparam integer N_TOP  = (N_GRP + TOP_SZ - 1) / TOP_SZ;

	(* keep = "true", dont_touch = "true" *) reg [N_TOP-1:0] hdr_t, full_t;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] hdr_g, full_g;
	(* keep = "true", dont_touch = "true" *) reg [NSL-1:0]   hdr_sl, full_sl;

	wire [N_TOP-1:0] t_he, t_de, t_he_l, t_he_nl, t_take, t_clr;
	wire [N_GRP-1:0] g_he, g_de, g_he_l, g_he_nl, g_take, g_clr;
	wire [NSL-1:0]   sl_he, sl_de, sl_he_l, sl_he_nl, sl_take, sl_clr;

	genvar gt, gg, gs;
	generate
		for (gt = 0; gt < N_TOP; gt = gt + 1) begin : g_top
			assign t_he[gt]    = t_valid && !full_t[gt] && !hdr_t[gt];
			assign t_de[gt]    = t_valid && hdr_t[gt];
			assign t_he_l[gt]  = t_he[gt] && t_last;
			assign t_he_nl[gt] = t_he[gt] && !t_last;
			assign t_take[gt]  = take && full_t[gt];
			assign t_clr[gt]   = flush && (full_t[gt] || hdr_t[gt]);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					hdr_t[gt]  <= 1'b0;
					full_t[gt] <= 1'b0;
				end else if (t_clr[gt]) begin
					hdr_t[gt]  <= 1'b0;
					full_t[gt] <= 1'b0;
				end else begin
					if (t_take[gt])
						full_t[gt] <= 1'b0;
					if (t_he_nl[gt])
						hdr_t[gt] <= 1'b1;
					if (t_he_l[gt])
						full_t[gt] <= 1'b1;
					if (t_de[gt]) begin
						hdr_t[gt]  <= 1'b0;
						full_t[gt] <= 1'b1;
					end
				end
			end
		end

		for (gg = 0; gg < N_GRP; gg = gg + 1) begin : g_grp
			localparam integer TIDX = gg / TOP_SZ;
			assign g_he[gg]    = t_he[TIDX]    && !full_g[gg] && !hdr_g[gg];
			assign g_de[gg]    = t_de[TIDX]    && hdr_g[gg];
			assign g_he_l[gg]  = t_he_l[TIDX]  && !full_g[gg] && !hdr_g[gg];
			assign g_he_nl[gg] = t_he_nl[TIDX] && !full_g[gg] && !hdr_g[gg];
			assign g_take[gg]  = t_take[TIDX]  && full_g[gg];
			assign g_clr[gg]   = t_clr[TIDX]   && (full_g[gg] || hdr_g[gg]);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					hdr_g[gg]  <= 1'b0;
					full_g[gg] <= 1'b0;
				end else if (g_clr[gg]) begin
					hdr_g[gg]  <= 1'b0;
					full_g[gg] <= 1'b0;
				end else begin
					if (g_take[gg])
						full_g[gg] <= 1'b0;
					if (g_he_nl[gg])
						hdr_g[gg] <= 1'b1;
					if (g_he_l[gg])
						full_g[gg] <= 1'b1;
					if (g_de[gg]) begin
						hdr_g[gg]  <= 1'b0;
						full_g[gg] <= 1'b1;
					end
				end
			end
		end

		for (gs = 0; gs < NSL; gs = gs + 1) begin : g_sl
			localparam integer GIDX = gs / GRP_SZ;
			assign sl_he[gs]    = g_he[GIDX]    && !full_sl[gs] && !hdr_sl[gs];
			assign sl_de[gs]    = g_de[GIDX]    && hdr_sl[gs];
			assign sl_he_l[gs]  = g_he_l[GIDX]  && !full_sl[gs] && !hdr_sl[gs];
			assign sl_he_nl[gs] = g_he_nl[GIDX] && !full_sl[gs] && !hdr_sl[gs];
			assign sl_take[gs]  = g_take[GIDX]  && full_sl[gs];
			assign sl_clr[gs]   = g_clr[GIDX]   && (full_sl[gs] || hdr_sl[gs]);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					hdr_sl[gs]  <= 1'b0;
					full_sl[gs] <= 1'b0;
					head[gs*SL_W +: SL_W] <= {SL_W{1'b0}};
					data[gs*SL_W +: SL_W] <= {SL_W{1'b0}};
				end else begin
					if (sl_clr[gs]) begin
						hdr_sl[gs]  <= 1'b0;
						full_sl[gs] <= 1'b0;
					end else begin
						if (sl_take[gs])
							full_sl[gs] <= 1'b0;
						if (sl_he_nl[gs])
							hdr_sl[gs] <= 1'b1;
						if (sl_he_l[gs])
							full_sl[gs] <= 1'b1;
						if (sl_de[gs]) begin
							hdr_sl[gs]  <= 1'b0;
							full_sl[gs] <= 1'b1;
						end
					end
					if (sl_he[gs])
						head[gs*SL_W +: SL_W] <= t_data[gs*SL_W +: SL_W];
					if (sl_de[gs])
						data[gs*SL_W +: SL_W] <= t_data[gs*SL_W +: SL_W];
				end
			end
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ap_ok_r <= 1'b0;
		end else if (flush) begin
			ap_ok_r <= 1'b0;
		end else if (head_en) begin
			ap_ok_r <= t_ap;
		end
	end
	wire unused_en = &{1'b0, data_en};
`endif
endmodule

`default_nettype wire
