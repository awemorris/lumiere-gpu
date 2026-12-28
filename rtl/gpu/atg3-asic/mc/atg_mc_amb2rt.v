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
	localparam integer EXTHW2 = EXTHW + 2;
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

	wire [EXTHW2-1:0] header = {req_prot, req_nocache, req_exec_type, req_session, CLIENT_HI,
		req_slot, req_tbl, req_be, req_line[LAW-1:0], ROUTE, CLIENT, req_tag,
		req_chk, outside, req_write, PRIO != 0};

	/* 8 FFs -> 28 unique pairs + 36 unique 4-subsets = 64 algebraically distinct 8b selects (all FO <= 16) */
	localparam integer N_DPX = 8;
	localparam integer SL_W  = 8;
	localparam integer N_DPL = (FW + SL_W - 1) / SL_W;
	wire [FW-1:0] hdr_padded = {{(FW - EXTHW2){1'b0}}, header};

	(* keep = "true", dont_touch = "true" *)
	reg [N_DPX-1:0] dp_x;
	wire [N_DPX-1:0] go_x, fire_x;

	assign t_req_valid = req_valid && go_x[0];
	assign t_req_last  = dp_x[0] || !req_write;
	assign req_ready   = t_req_ready && t_req_last && go_x[0];

	wire [27:0] p2;
	assign p2[0]  = dp_x[0] && dp_x[1];
	assign p2[1]  = dp_x[0] && dp_x[2];
	assign p2[2]  = dp_x[0] && dp_x[3];
	assign p2[3]  = dp_x[0] && dp_x[4];
	assign p2[4]  = dp_x[0] && dp_x[5];
	assign p2[5]  = dp_x[0] && dp_x[6];
	assign p2[6]  = dp_x[0] && dp_x[7];
	assign p2[7]  = dp_x[1] && dp_x[2];
	assign p2[8]  = dp_x[1] && dp_x[3];
	assign p2[9]  = dp_x[1] && dp_x[4];
	assign p2[10] = dp_x[1] && dp_x[5];
	assign p2[11] = dp_x[1] && dp_x[6];
	assign p2[12] = dp_x[1] && dp_x[7];
	assign p2[13] = dp_x[2] && dp_x[3];
	assign p2[14] = dp_x[2] && dp_x[4];
	assign p2[15] = dp_x[2] && dp_x[5];
	assign p2[16] = dp_x[2] && dp_x[6];
	assign p2[17] = dp_x[2] && dp_x[7];
	assign p2[18] = dp_x[3] && dp_x[4];
	assign p2[19] = dp_x[3] && dp_x[5];
	assign p2[20] = dp_x[3] && dp_x[6];
	assign p2[21] = dp_x[3] && dp_x[7];
	assign p2[22] = dp_x[4] && dp_x[5];
	assign p2[23] = dp_x[4] && dp_x[6];
	assign p2[24] = dp_x[4] && dp_x[7];
	assign p2[25] = dp_x[5] && dp_x[6];
	assign p2[26] = dp_x[5] && dp_x[7];
	assign p2[27] = dp_x[6] && dp_x[7];

	wire [35:0] q4;
	assign q4[0]  = p2[0]  && p2[13];
	assign q4[1]  = p2[1]  && p2[9];
	assign q4[2]  = p2[4]  && p2[7];
	assign q4[3]  = p2[0]  && p2[16];
	assign q4[4]  = p2[1]  && p2[12];
	assign q4[5]  = p2[3]  && p2[8];
	assign q4[6]  = p2[2]  && p2[10];
	assign q4[7]  = p2[2]  && p2[11];
	assign q4[8]  = p2[6]  && p2[8];
	assign q4[9]  = p2[3]  && p2[10];
	assign q4[10] = p2[5]  && p2[9];
	assign q4[11] = p2[0]  && p2[24];
	assign q4[12] = p2[4]  && p2[11];
	assign q4[13] = p2[4]  && p2[12];
	assign q4[14] = p2[5]  && p2[12];
	assign q4[15] = p2[1]  && p2[18];
	assign q4[16] = p2[2]  && p2[15];
	assign q4[17] = p2[5]  && p2[13];
	assign q4[18] = p2[6]  && p2[13];
	assign q4[19] = p2[3]  && p2[15];
	assign q4[20] = p2[6]  && p2[14];
	assign q4[21] = p2[7]  && p2[18];
	assign q4[22] = p2[7]  && p2[19];
	assign q4[23] = p2[8]  && p2[16];
	assign q4[24] = p2[10] && p2[14];
	assign q4[25] = p2[9]  && p2[16];
	assign q4[26] = p2[11] && p2[15];
	assign q4[27] = p2[14] && p2[19];
	assign q4[28] = p2[17] && p2[18];
	assign q4[29] = p2[17] && p2[19];
	assign q4[30] = p2[17] && p2[20];
	assign q4[31] = p2[20] && p2[22];
	assign q4[32] = p2[21] && p2[22];
	assign q4[33] = p2[21] && p2[23];
	assign q4[34] = p2[20] && p2[26];
	assign q4[35] = p2[24] && p2[25];
	/* Put q4 (zero internal fanout) on low slices [0..287] (full 2:1 muxes) and p2 on high slices [288..511] (hdr=0 ANDs) */
	wire [63:0] dp_sel_all = {p2, q4};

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
			localparam integer B0 = gs * SL_W;
			localparam integer BW = (B0 + SL_W <= FW) ? SL_W : (FW - B0);
			wire dp_sl = dp_sel_all[gs];
			assign t_req_data[B0 +: BW] = dp_sl ? req_wdata[B0 +: BW] : hdr_padded[B0 +: BW];
		end
	endgenerate

	assign t_rsp_ready = 1'b1;
	assign rsp_valid   = t_rsp_valid;
	assign rsp_write   = t_rsp_data[0];
	assign rsp_error   = t_rsp_data[1];
	assign rsp_tag     = t_rsp_data[9:2];
	assign rsp_rdata   = t_rsp_data[10+RW +: LINE_BITS];
	assign rsp_nocache = t_rsp_data[10+RW+LINE_BITS];

	wire unused_ok = &{1'b0, t_rsp_data[10 +: RW], dp_sel_all};
endmodule

`default_nettype wire
