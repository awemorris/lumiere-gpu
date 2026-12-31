/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_amb2rt: 13-FO4 / <=16-fanout ASIC-clean AMB-to-router bridge
 * (drop-in equivalent of am_amb_to_rt for atg_mc_tree / atg_mc_noc).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_amb2rt #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter VRAM_AW = 32,
	parameter [ADDR_W-1:0] VRAM_BASE = {ADDR_W{1'b0}},
	parameter RW = 1,
	parameter [RW-1:0] ROUTE = {RW{1'b0}},
	parameter [7:0] CLIENT = 8'd0,
	parameter [3:0] CLIENT_HI = 4'd0,
	parameter SPLIT = 0,	/* 1: requests with tag bit 6 carry ALT_CLIENT */
	parameter [7:0] ALT_CLIENT = 8'd0,
	parameter PRIO = 0,
	parameter FW = LINE_BYTES * 8,
	parameter RFW = LINE_BYTES * 8 + 10 + RW + 1
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire hold,

	input wire req_valid,
	output wire req_ready,
	input wire req_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	input wire [LINE_BYTES-1:0] req_be,
	input wire [LINE_BYTES*8-1:0] req_wdata,
	input wire [7:0] req_tag,
	input wire req_chk,
	input wire req_tbl,
	input wire [5:0] req_slot,
	input wire [3:0] req_session,
	input wire [1:0] req_exec_type,
	input wire req_nocache,
	input wire req_prot,
	input wire req_virt,
	input wire req_atom,
	output wire rsp_valid,
	output wire rsp_write,
	output wire [7:0] rsp_tag,
	output wire [LINE_BYTES*8-1:0] rsp_rdata,
	output wire rsp_error,
	output wire rsp_nocache,

	output wire t_req_valid,
	input wire t_req_ready,
	output wire [FW-1:0] t_req_data,
	output wire t_req_last,
	input wire t_rsp_valid,
	output wire t_rsp_ready,
	input wire [RFW-1:0] t_rsp_data
);
	localparam integer LAW = VRAM_AW - LINE_SHIFT;
	localparam integer HW = 20 + RW + LAW + LINE_BYTES + 7;
	localparam integer EXTHW = HW + 10;
	localparam integer EXTHW2 = EXTHW + 4;
	localparam integer LINE_BITS = LINE_BYTES * 8;

	wire outside;
	generate
	if (VRAM_AW < ADDR_W) begin : g_window
		assign outside = req_line[ADDR_W-LINE_SHIFT-1:LAW] != VRAM_BASE[ADDR_W-1:VRAM_AW];
		wire unused_base = &{1'b0, VRAM_BASE[VRAM_AW-1:0]};
	end else begin : g_flat
		assign outside = 1'b0;
		wire unused_base = &{1'b0, VRAM_BASE};
	end
	endgenerate

	wire [7:0] client_w = (SPLIT != 0 && req_tag[6]) ? ALT_CLIENT : CLIENT;
	wire [EXTHW2-1:0] header = {req_atom, req_virt, req_prot, req_nocache, req_exec_type, req_session, CLIENT_HI,
		req_slot, req_tbl, req_be, req_line[LAW-1:0], ROUTE, client_w, req_tag,
		req_chk, outside, req_write, PRIO != 0};

`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 64 *) reg dp_r;
	wire go = dp_r || !hold;
	wire fire = req_valid && go && t_req_ready;

	assign t_req_valid = req_valid && go;
	assign t_req_last  = dp_r || !req_write;
	assign req_ready   = t_req_ready && t_req_last && go;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			dp_r <= 1'b0;
		else if (flush)
			dp_r <= 1'b0;
		else if (fire)
			dp_r <= !(dp_r || !req_write);
	end

	/* Upper flit bits above the header pass write data through directly. */
	assign t_req_data[EXTHW2-1:0] = dp_r ? req_wdata[EXTHW2-1:0] : header;
	generate
		if (FW > EXTHW2) begin : g_hi_pass
			assign t_req_data[FW-1:EXTHW2] = req_wdata[FW-1:EXTHW2];
		end
	endgenerate
`else
	/* 26 unique pairs from 8 FFs C(8,2)=28: 14x7b low + 12x14b high (all FO <= 16) */
	localparam integer N_DPX  = 8;
	localparam integer N_LOW  = 14;
	localparam integer SL_W_L = 7;
	localparam integer LOW_B  = N_LOW * SL_W_L;
	localparam integer SL_W_H = (FW - LOW_B + 11) / 12;
	localparam integer N_DPL  = 26;
	wire [FW-1:0] hdr_padded = {{(FW - EXTHW2){1'b0}}, header};

	reg [N_DPX-1:0] dp_x;
	wire [N_DPX-1:0] go_x, fire_x;

	assign t_req_valid = req_valid && go_x[0];
	assign t_req_last  = dp_x[0] || !req_write;
	assign req_ready   = t_req_ready && t_req_last && go_x[0];

	genvar gx, gs;
	generate
		for (gx = 0; gx < N_DPX; gx = gx + 1) begin : g_dp_x
			assign go_x[gx]   = dp_x[gx] || !hold;
			assign fire_x[gx] = req_valid && go_x[gx] && t_req_ready;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					dp_x[gx] <= 1'b0;
				else if (flush)
					dp_x[gx] <= 1'b0;
				else if (fire_x[gx])
					dp_x[gx] <= !(dp_x[gx] || !req_write);
			end
		end
		for (gs = 0; gs < N_DPL; gs = gs + 1) begin : g_sl
			localparam integer B0 = (gs < N_LOW) ? (gs * SL_W_L) : (LOW_B + (gs - N_LOW) * SL_W_H);
			localparam integer END_B = (gs < N_LOW) ? LOW_B : FW;
			localparam integer SL_WC = (gs < N_LOW) ? SL_W_L : SL_W_H;
			localparam integer BW = (B0 + SL_WC <= END_B) ? SL_WC : ((B0 < END_B) ? (END_B - B0) : 0);
			localparam integer IA = (gs < 7) ? 0 : ((gs < 13) ? 1 : ((gs < 18) ? 2 : ((gs < 22) ? 3 : ((gs < 25) ? 4 : 5))));
			localparam integer IB = (gs < 7) ? (gs + 1) : ((gs < 13) ? (gs - 5) : ((gs < 18) ? (gs - 10) : ((gs < 22) ? (gs - 14) : ((gs < 25) ? (gs - 17) : 6))));
			if (BW > 0) begin : g_act
				wire dp_sl = dp_x[IA] && dp_x[IB];
				assign t_req_data[B0 +: BW] = dp_sl ? req_wdata[B0 +: BW] : hdr_padded[B0 +: BW];
			end
		end
	endgenerate
`endif

	assign t_rsp_ready = 1'b1;
	assign rsp_valid   = t_rsp_valid;
	assign rsp_write   = t_rsp_data[0];
	assign rsp_error   = t_rsp_data[1];
	assign rsp_tag     = t_rsp_data[9:2];
	assign rsp_rdata   = t_rsp_data[10+RW +: LINE_BITS];
	assign rsp_nocache = t_rsp_data[10+RW+LINE_BITS];

	wire unused_ok = &{1'b0, t_rsp_data[10 +: RW]};
endmodule

`default_nettype wire
