/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rep: Integrated 4-channel pipeline repeater for 2D horizontal/vertical
 * NoC links across multi-SU dies (docs/noc_and_mmu_architecture.md §4.2).
 *
 * Contains STAGES pipeline stages (default 1) across 4 channels:
 *   1. Upward NoC request flit channel (am_skid, dn_req -> up_req)
 *   2. Downward NoC response flit channel (am_skid, up_rsp -> dn_rsp)
 *   3. Downward control broadcast FF slice (st_*, kicks, inv, scrub, session_id)
 *   4. Upward status/fault FF slice (busy, scrub_busy, fault, fault_addr, fault_stage)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rep #(
	parameter FW = 512,
	parameter RFW = 535,
	parameter STAGES = 1
) (
	input wire clk,
	input wire rst_n,
	input wire core_rst_n,
	input wire flush,

	/* Channel 1: Upward NoC Request (child/tile -> spine/root) */
	input wire dn_req_valid,
	output wire dn_req_ready,
	input wire [FW-1:0] dn_req_data,
	input wire dn_req_last,
	output wire up_req_valid,
	input wire up_req_ready,
	output wire [FW-1:0] up_req_data,
	output wire up_req_last,

	/* Channel 2: Downward NoC Response (spine/root -> child/tile) */
	input wire up_rsp_valid,
	output wire up_rsp_ready,
	input wire [RFW-1:0] up_rsp_data,
	output wire dn_rsp_valid,
	input wire dn_rsp_ready,
	output wire [RFW-1:0] dn_rsp_data,
	output wire rsp_idle,

	/* Channel 3: Downward Control Broadcast (spine -> child/tile) */
	input wire in_st_we,
	input wire [8:0] in_st_idx,
	input wire [31:0] in_st_wdata,
	input wire in_cs_kick,
	input wire in_cs_mesh,
	input wire in_lc_kick,
	input wire [3:0] in_inv,
	input wire in_scrub,
	input wire in_sess_abort,
	input wire [3:0] in_session_id,
	output wire out_st_we,
	output wire [8:0] out_st_idx,
	output wire [31:0] out_st_wdata,
	output wire out_cs_kick,
	output wire out_cs_mesh,
	output wire out_lc_kick,
	output wire [3:0] out_inv,
	output wire out_scrub,
	output wire out_sess_abort,
	output wire [3:0] out_session_id,

	/* Channel 4: Upward Status / Fault Slice (child/tile -> spine) */
	input wire in_busy,
	input wire in_scrub_busy,
	input wire in_fault,
	input wire [7:0] in_fault_kind,
	input wire [63:0] in_fault_addr,
	input wire [3:0] in_fault_stage,
	input wire in_fault_wr,
	output wire out_busy,
	output wire out_scrub_busy,
	output wire out_fault,
	output wire [7:0] out_fault_kind,
	output wire [63:0] out_fault_addr,
	output wire [3:0] out_fault_stage,
	output wire out_fault_wr
);
	localparam CTRL_W = 1 + 9 + 32 + 1 + 1 + 1 + 4 + 1 + 1 + 4; /* 55 bits */
	localparam STAT_W = 1 + 1 + 1 + 8 + 64 + 4 + 1;             /* 80 bits */

	generate
	if (STAGES == 0) begin : g_bypass
		assign up_req_valid    = dn_req_valid;
		assign dn_req_ready    = up_req_ready;
		assign up_req_data     = dn_req_data;
		assign up_req_last     = dn_req_last;
		assign dn_rsp_valid    = up_rsp_valid;
		assign up_rsp_ready    = dn_rsp_ready;
		assign dn_rsp_data     = up_rsp_data;
		assign rsp_idle        = 1'b1;

		assign out_st_we       = in_st_we;
		assign out_st_idx      = in_st_idx;
		assign out_st_wdata    = in_st_wdata;
		assign out_cs_kick     = in_cs_kick;
		assign out_cs_mesh     = in_cs_mesh;
		assign out_lc_kick     = in_lc_kick;
		assign out_inv         = in_inv;
		assign out_scrub       = in_scrub;
		assign out_sess_abort  = in_sess_abort;
		assign out_session_id  = in_session_id;

		assign out_busy        = in_busy;
		assign out_scrub_busy  = in_scrub_busy;
		assign out_fault       = in_fault;
		assign out_fault_kind  = in_fault_kind;
		assign out_fault_addr  = in_fault_addr;
		assign out_fault_stage = in_fault_stage;
		assign out_fault_wr    = in_fault_wr;
		wire unused_byp = &{1'b0, clk, rst_n, core_rst_n, flush};
	end else begin : g_pipe
		wire [STAGES:0] req_v, req_r, req_l;
		wire [FW-1:0]   req_d [0:STAGES];
		wire [STAGES:0] rsp_v, rsp_r;
		wire [RFW-1:0]  rsp_d [0:STAGES];
		wire [STAGES-1:0] st_rsp_idle;

		wire [CTRL_W-1:0] ctrl_w [0:STAGES];
		wire [STAT_W-1:0] stat_w [0:STAGES];

		assign ctrl_w[0] = {in_st_we, in_st_idx, in_st_wdata, in_cs_kick, in_cs_mesh, in_lc_kick, in_inv, in_scrub, in_sess_abort, in_session_id};
		assign stat_w[0] = {in_busy, in_scrub_busy, in_fault, in_fault_kind, in_fault_addr, in_fault_stage, in_fault_wr};

		assign req_v[0]     = dn_req_valid;
		assign dn_req_ready = req_r[0];
		assign req_d[0]     = dn_req_data;
		assign req_l[0]     = dn_req_last;
		assign up_req_valid = req_v[STAGES];
		assign req_r[STAGES] = up_req_ready;
		assign up_req_data  = req_d[STAGES];
		assign up_req_last  = req_l[STAGES];

		assign rsp_v[0]     = up_rsp_valid;
		assign up_rsp_ready = rsp_r[0];
		assign rsp_d[0]     = up_rsp_data;
		assign dn_rsp_valid = rsp_v[STAGES];
		assign rsp_r[STAGES] = dn_rsp_ready;
		assign dn_rsp_data  = rsp_d[STAGES];
		assign rsp_idle     = &st_rsp_idle;

		(* keep = "true", equivalent_register_removal = "no" *) reg [STAGES*2-1:0] noc_rst_b;
		(* keep = "true", equivalent_register_removal = "no" *) reg [STAGES-1:0]   core_rst_s1;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				noc_rst_b <= {(STAGES*2){1'b0}};
			else
				noc_rst_b <= {(STAGES*2){1'b1}};
		end
		always @(posedge clk or negedge core_rst_n) begin
			if (!core_rst_n)
				core_rst_s1 <= {STAGES{1'b0}};
			else
				core_rst_s1 <= {STAGES{1'b1}};
		end

		genvar gs;
		for (gs = 0; gs < STAGES; gs = gs + 1) begin : g_stg
			atg_ex_rt_skid #(.WIDTH(FW + 1), .SL_S(7)) u_req_skid (
				.clk(clk), .rst_n(noc_rst_b[gs*2]), .flush(flush),
				.in_valid(req_v[gs]), .in_ready(req_r[gs]),
				.in_data({req_l[gs], req_d[gs]}),
				.out_valid(req_v[gs+1]), .out_ready(req_r[gs+1]),
				.out_data({req_l[gs+1], req_d[gs+1]})
			);

			atg_ex_rt_skid #(.WIDTH(RFW), .SL_S(7)) u_rsp_skid (
				.clk(clk), .rst_n(noc_rst_b[gs*2+1]), .flush(flush),
				.in_valid(rsp_v[gs]), .in_ready(rsp_r[gs]),
				.in_data(rsp_d[gs]),
				.out_valid(rsp_v[gs+1]), .out_ready(rsp_r[gs+1]),
				.out_data(rsp_d[gs+1])
			);
			assign st_rsp_idle[gs] = !rsp_v[gs+1];

			reg [13:0]        ctrl_r0;
			reg [13:0]        ctrl_r1;
			reg [13:0]        ctrl_r2;
			reg [CTRL_W-43:0] ctrl_r3;
			reg [13:0]        stat_r0;
			reg [13:0]        stat_r1;
			reg [13:0]        stat_r2;
			reg [13:0]        stat_r3;
			reg [13:0]        stat_r4;
			reg [STAT_W-71:0] stat_r5;

			assign ctrl_w[gs+1] = {ctrl_r3, ctrl_r2, ctrl_r1, ctrl_r0};
			assign stat_w[gs+1] = {stat_r5, stat_r4, stat_r3, stat_r2, stat_r1, stat_r0};

			(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] core_rst_b;
			always @(posedge clk or negedge core_rst_s1[gs]) begin
				if (!core_rst_s1[gs])
					core_rst_b <= 10'd0;
				else
					core_rst_b <= 10'b1111111111;
			end

			/* Split ctrl_r (55b) and stat_r (80b) across <= 14-FF reset groups */
			always @(posedge clk or negedge core_rst_b[0]) begin
				if (!core_rst_b[0]) ctrl_r0 <= 14'd0;
				else                ctrl_r0 <= ctrl_w[gs][13:0];
			end
			always @(posedge clk or negedge core_rst_b[1]) begin
				if (!core_rst_b[1]) ctrl_r1 <= 14'd0;
				else                ctrl_r1 <= ctrl_w[gs][27:14];
			end
			always @(posedge clk or negedge core_rst_b[2]) begin
				if (!core_rst_b[2]) ctrl_r2 <= 14'd0;
				else                ctrl_r2 <= ctrl_w[gs][41:28];
			end
			always @(posedge clk or negedge core_rst_b[3]) begin
				if (!core_rst_b[3]) ctrl_r3 <= {(CTRL_W-42){1'b0}};
				else                ctrl_r3 <= ctrl_w[gs][CTRL_W-1:42];
			end
			always @(posedge clk or negedge core_rst_b[4]) begin
				if (!core_rst_b[4]) stat_r0 <= 14'd0;
				else                stat_r0 <= stat_w[gs][13:0];
			end
			always @(posedge clk or negedge core_rst_b[5]) begin
				if (!core_rst_b[5]) stat_r1 <= 14'd0;
				else                stat_r1 <= stat_w[gs][27:14];
			end
			always @(posedge clk or negedge core_rst_b[6]) begin
				if (!core_rst_b[6]) stat_r2 <= 14'd0;
				else                stat_r2 <= stat_w[gs][41:28];
			end
			always @(posedge clk or negedge core_rst_b[7]) begin
				if (!core_rst_b[7]) stat_r3 <= 14'd0;
				else                stat_r3 <= stat_w[gs][55:42];
			end
			always @(posedge clk or negedge core_rst_b[8]) begin
				if (!core_rst_b[8]) stat_r4 <= 14'd0;
				else                stat_r4 <= stat_w[gs][69:56];
			end
			always @(posedge clk or negedge core_rst_b[9]) begin
				if (!core_rst_b[9]) stat_r5 <= {(STAT_W-70){1'b0}};
				else                stat_r5 <= stat_w[gs][STAT_W-1:70];
			end
		end

		wire stat_out_busy;
		assign {out_st_we, out_st_idx, out_st_wdata, out_cs_kick, out_cs_mesh,
		        out_lc_kick, out_inv, out_scrub, out_sess_abort, out_session_id} = ctrl_w[STAGES];
		assign {stat_out_busy, out_scrub_busy, out_fault, out_fault_kind, out_fault_addr, out_fault_stage, out_fault_wr} = stat_w[STAGES];
		assign out_busy = stat_out_busy || (|req_v[STAGES:1]) || (|rsp_v[STAGES:1]);
	end
	endgenerate
endmodule

`default_nettype wire
