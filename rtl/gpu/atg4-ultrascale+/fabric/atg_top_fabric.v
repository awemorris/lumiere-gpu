/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_top_fabric: top-level memory fabric connecting the GPU units' AMB
 * ports to atg_mc. Selects atg_mc_ring (UltraScale+), atg_mc_tree, or
 * atg_mc_noc, and handles quiesce/flush hold and DC preemption/priority
 * class routing.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_top_fabric #(
	parameter NCLIENT = 2,
	parameter [NCLIENT-1:0] HIGH_MASK = {NCLIENT{1'b0}},
	parameter [NCLIENT-1:0] SPLIT_MASK = {NCLIENT{1'b0}},
	parameter [7:0] ALT_CLIENT = 8'd0,
	parameter [NCLIENT-1:0] QUIESCE_EXEMPT = {NCLIENT{1'b0}},
	parameter ROOT_CLIENT = -1,
	parameter ROOT_KEEP = 0,
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter VRAM_AW = 32,
	parameter [ADDR_W-1:0] VRAM_BASE = {ADDR_W{1'b0}},
	parameter HAS_PROT = 0,
	parameter HAS_PMEM = 0,
	parameter USE_FLUSH_REP = 0,
	parameter USE_NOC_FABRIC = 0,
	parameter SU_BASE = NCLIENT,
	parameter HAS_BLT = 1,
	parameter RFW = LINE_BYTES*8 + 11 + ((USE_NOC_FABRIC != 0) ? (((ROOT_CLIENT >= 0 && ROOT_CLIENT < NCLIENT) ? 1 : 0) + 6) : 4)
) (
	input wire clk,
	input wire rst_n,

	input wire [NCLIENT-1:0] c_req_valid,
	output wire [NCLIENT-1:0] c_req_ready,
	input wire [NCLIENT-1:0] c_req_write,
	input wire [NCLIENT*(ADDR_W-LINE_SHIFT)-1:0] c_req_line,
	input wire [NCLIENT*LINE_BYTES-1:0] c_req_be,
	input wire [NCLIENT*LINE_BYTES*8-1:0] c_req_wdata,
	input wire [NCLIENT*8-1:0] c_req_tag,
	input wire [NCLIENT-1:0] c_req_chk,
	input wire [NCLIENT-1:0] c_req_tbl,
	input wire [NCLIENT*6-1:0] c_req_slot,
	input wire [NCLIENT*4-1:0] c_req_session,
	input wire [NCLIENT*2-1:0] c_req_exec_type,
	input wire [NCLIENT-1:0] c_req_nocache,
	input wire [NCLIENT-1:0] c_req_prot,
	input wire [NCLIENT-1:0] c_req_virt,
	input wire [NCLIENT-1:0] c_req_atom,

	output wire [NCLIENT-1:0] rsp_valid,
	output wire [NCLIENT-1:0] rsp_write,
	output wire [NCLIENT*8-1:0] rsp_tag,
	output wire [NCLIENT*LINE_BYTES*8-1:0] rsp_rdata,
	output wire [NCLIENT-1:0] rsp_error,
	output wire [NCLIENT-1:0] rsp_nocache,

	input wire quiesce,
	input wire flush,
	input wire [3:0] flush_rep,
	input wire dc_urgent,
	input wire dc_panic,

	/* Root interface to atg_mc (normal + DC priority class).
	 * Spec §4.1: DC is an ordinary port (ROOT_CLIENT) on the fabric and is
	 * carried in its own priority class (s_req / s_rsp) up to MC so DC
	 * requests never wait behind other units' requests.  When ROOT_KEEP != 0,
	 * GPU reset (flush) does not empty DC's class. */
	output wire r_req_valid,
	input wire r_req_ready,
	output wire [LINE_BYTES*8-1:0] r_req_data,
	output wire r_req_last,
	input wire r_rsp_valid,
	output wire r_rsp_ready,
	input wire [RFW-1:0] r_rsp_data,

	output wire s_req_valid,
	input wire s_req_ready,
	output wire [LINE_BYTES*8-1:0] s_req_data,
	output wire s_req_last,
	input wire s_rsp_valid,
	input wire [RFW-1:0] s_rsp_data,

	output wire [NCLIENT-1:0] c_take,
	output wire [NCLIENT-1:0] c_take_chk,
	output wire [NCLIENT-1:0] c_rsp_done,
	output wire rsp_idle
);
	localparam HAS_ROOT = (ROOT_CLIENT >= 0 && ROOT_CLIENT < NCLIENT) ? 1 : 0;
	localparam NT = NCLIENT - HAS_ROOT;
	localparam TREE_L = NT > 1 ? $clog2(NT) : 0;
	localparam RW = (USE_NOC_FABRIC != 0) ? (HAS_ROOT + 6) : ((TREE_L + HAS_ROOT > 0) ? (TREE_L + HAS_ROOT) : 1);
	localparam RC = HAS_ROOT != 0 ? ROOT_CLIENT : 0;
	localparam HAS_KEEP = ROOT_KEEP != 0 && HAS_ROOT != 0 ? 1 : 0;
	localparam HAS_DC = (HAS_PROT != 0 || HAS_PMEM != 0 || HAS_KEEP != 0) && HAS_ROOT != 0 ? 1 : 0;

	/* DC preemption: when dc_urgent or dc_panic is asserted AND DC is requesting,
	 * hold other rendering clients (exempting Client 0: CP). */
	wire [NCLIENT-1:0] dc_preempt = (HAS_DC != 0 && (dc_urgent || dc_panic) && c_req_valid[RC]) ?
		(~({{(NCLIENT-1){1'b0}}, 1'b1} << RC) & ~{{(NCLIENT-1){1'b0}}, 1'b1}) : {NCLIENT{1'b0}};

	reg [NCLIENT-1:0] tree_hold_r;
`ifdef SYNTH_KINTEX7
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			tree_hold_r <= {NCLIENT{1'b0}};
		else
			tree_hold_r <= ({NCLIENT{quiesce}} & ~QUIESCE_EXEMPT) | dc_preempt;
	end
`else
	reg [9:0] flush_hold_sr;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			flush_hold_sr <= 10'd0;
			tree_hold_r   <= {NCLIENT{1'b0}};
		end else begin
			flush_hold_sr <= {flush_hold_sr[8:0], flush || (USE_FLUSH_REP != 0 && (|flush_rep))};
			tree_hold_r   <= ({NCLIENT{quiesce || flush || (|flush_hold_sr)}} & ~QUIESCE_EXEMPT) | dc_preempt;
		end
	end
`endif

	wire [NCLIENT-1:0] tree_hold = tree_hold_r;
	wire [NCLIENT-1:0] c_req_ready_raw;
	assign c_req_ready = c_req_ready_raw;
	assign c_take = c_req_valid & c_req_ready_raw;
	assign c_take_chk = (HAS_PROT != 0) ? c_req_chk : {NCLIENT{1'b0}};
	assign c_rsp_done = rsp_valid;

`ifdef SYNTH_KINTEX7
	wire flush_tree_raw;
	generate
		if (USE_FLUSH_REP) begin : g_frep
			assign flush_tree_raw = flush_rep[0];
		end else begin : g_fbuf
			LUT1 #(.INIT(2'h2)) u_flt (.I0(flush), .O(flush_tree_raw));
		end
	endgenerate
	wire flush_tree = flush_tree_raw;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire flush_tree_raw;
	generate
		if (USE_FLUSH_REP) begin : g_frep
			assign flush_tree_raw = flush_rep[0];
		end else begin : g_fbuf
			assign flush_tree_raw = flush;
		end
	endgenerate
	wire flush_tree = flush_tree_raw;
`else
	reg flush_tree_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) flush_tree_q <= 1'b0;
		else if (USE_FLUSH_REP) flush_tree_q <= flush_rep[0];
		else flush_tree_q <= flush;
	end
	wire flush_tree = flush_tree_q;
`endif

	generate
	if (USE_NOC_FABRIC == 0) begin : g_xbar
`ifdef SYNTH_KINTEX_ULTRASCALE
		atg_mc_ring #(
			.NCLIENT(NCLIENT), .HIGH_MASK(HIGH_MASK), .HAS_ROOT(HAS_ROOT), .ROOT_SPLIT(HAS_DC),
			.ROOT_KEEP(HAS_KEEP), .ROOT_CLIENT(RC), .HAS_BLT(HAS_BLT), .TREE_L(TREE_L), .RW(RW),
			.SPLIT_MASK(SPLIT_MASK), .ALT_CLIENT(ALT_CLIENT),
			.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE)
		) tree (
			.clk(clk), .rst_n(rst_n), .flush(flush_tree), .hold(tree_hold),
			.c_req_valid(c_req_valid), .c_req_ready(c_req_ready_raw), .c_req_write(c_req_write),
			.c_req_line(c_req_line), .c_req_be(c_req_be), .c_req_wdata(c_req_wdata),
			.c_req_tag(c_req_tag),
			.c_req_chk(HAS_PROT != 0 ? c_req_chk : {NCLIENT{1'b0}}),
			.c_req_tbl((HAS_PROT != 0 || HAS_PMEM != 0) ? c_req_tbl : {NCLIENT{1'b0}}),
			.c_req_slot(HAS_PROT != 0 ? c_req_slot : {6*NCLIENT{1'b0}}),
			.c_req_session(c_req_session),
			.c_req_exec_type(c_req_exec_type),
			.c_req_nocache(c_req_nocache),
			.c_req_prot(c_req_prot),
			.c_req_virt(c_req_virt), .c_req_atom(c_req_atom),
			.c_rsp_valid(rsp_valid), .c_rsp_write(rsp_write), .c_rsp_tag(rsp_tag),
			.c_rsp_rdata(rsp_rdata), .c_rsp_error(rsp_error), .rsp_nocache(rsp_nocache),
			.r_req_valid(r_req_valid), .r_req_ready(r_req_ready), .r_req_data(r_req_data),
			.r_req_last(r_req_last),
			.r_rsp_valid(r_rsp_valid), .r_rsp_ready(r_rsp_ready), .r_rsp_data(r_rsp_data),
			.s_req_valid(s_req_valid), .s_req_ready(s_req_ready), .s_req_data(s_req_data),
			.s_req_last(s_req_last), .s_rsp_valid(s_rsp_valid), .s_rsp_data(s_rsp_data),
			.rsp_idle(rsp_idle)
		);
`else
		atg_mc_tree #(
			.NCLIENT(NCLIENT), .HIGH_MASK(HIGH_MASK), .HAS_ROOT(HAS_ROOT), .ROOT_SPLIT(HAS_DC),
			.ROOT_KEEP(HAS_KEEP), .ROOT_CLIENT(RC), .TREE_L(TREE_L), .RW(RW), .ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES),
			.SPLIT_MASK(SPLIT_MASK), .ALT_CLIENT(ALT_CLIENT),
			.LINE_SHIFT(LINE_SHIFT), .VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE)
		) tree (
			.clk(clk), .rst_n(rst_n), .flush(flush_tree), .hold(tree_hold),
			.c_req_valid(c_req_valid), .c_req_ready(c_req_ready_raw), .c_req_write(c_req_write),
			.c_req_line(c_req_line), .c_req_be(c_req_be), .c_req_wdata(c_req_wdata),
			.c_req_tag(c_req_tag),
			.c_req_chk(HAS_PROT != 0 ? c_req_chk : {NCLIENT{1'b0}}),
			.c_req_tbl((HAS_PROT != 0 || HAS_PMEM != 0) ? c_req_tbl : {NCLIENT{1'b0}}),
			.c_req_slot(HAS_PROT != 0 ? c_req_slot : {6*NCLIENT{1'b0}}),
			.c_req_session(c_req_session),
			.c_req_exec_type(c_req_exec_type),
			.c_req_nocache(c_req_nocache),
			.c_req_prot(c_req_prot),
			.c_req_virt(c_req_virt), .c_req_atom(c_req_atom),
			.c_rsp_valid(rsp_valid), .c_rsp_write(rsp_write), .c_rsp_tag(rsp_tag),
			.c_rsp_rdata(rsp_rdata), .c_rsp_error(rsp_error), .rsp_nocache(rsp_nocache),
			.r_req_valid(r_req_valid), .r_req_ready(r_req_ready), .r_req_data(r_req_data),
			.r_req_last(r_req_last),
			.r_rsp_valid(r_rsp_valid), .r_rsp_ready(r_rsp_ready), .r_rsp_data(r_rsp_data),
			.s_req_valid(s_req_valid), .s_req_ready(s_req_ready), .s_req_data(s_req_data),
			.s_req_last(s_req_last), .s_rsp_valid(s_rsp_valid), .s_rsp_data(s_rsp_data),
			.rsp_idle(rsp_idle)
		);
`endif
		wire unused_noc_meta = &{1'b0, SU_BASE[0]};
	end else begin : g_noc
		atg_mc_noc #(
			.NCLIENT(NCLIENT), .HIGH_MASK(HIGH_MASK), .HAS_ROOT(HAS_ROOT), .ROOT_SPLIT(HAS_DC),
			.ROOT_KEEP(HAS_KEEP), .ROOT_CLIENT(RC), .SU_BASE(SU_BASE), .HAS_BLT(HAS_BLT), .RW(RW),
			.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE)
		) tree (
			.clk(clk), .rst_n(rst_n), .flush(flush_tree), .hold(tree_hold),
			.c_req_valid(c_req_valid), .c_req_ready(c_req_ready_raw), .c_req_write(c_req_write),
			.c_req_line(c_req_line), .c_req_be(c_req_be), .c_req_wdata(c_req_wdata),
			.c_req_tag(c_req_tag),
			.c_req_chk(HAS_PROT != 0 ? c_req_chk : {NCLIENT{1'b0}}),
			.c_req_tbl((HAS_PROT != 0 || HAS_PMEM != 0) ? c_req_tbl : {NCLIENT{1'b0}}),
			.c_req_slot(HAS_PROT != 0 ? c_req_slot : {6*NCLIENT{1'b0}}),
			.c_req_session(c_req_session),
			.c_req_exec_type(c_req_exec_type),
			.c_req_nocache(c_req_nocache),
			.c_req_prot(c_req_prot),
			.c_req_virt(c_req_virt), .c_req_atom(c_req_atom),
			.c_rsp_valid(rsp_valid), .c_rsp_write(rsp_write), .c_rsp_tag(rsp_tag),
			.c_rsp_rdata(rsp_rdata), .c_rsp_error(rsp_error), .rsp_nocache(rsp_nocache),
			.r_req_valid(r_req_valid), .r_req_ready(r_req_ready), .r_req_data(r_req_data),
			.r_req_last(r_req_last),
			.r_rsp_valid(r_rsp_valid), .r_rsp_ready(r_rsp_ready), .r_rsp_data(r_rsp_data),
			.s_req_valid(s_req_valid), .s_req_ready(s_req_ready), .s_req_data(s_req_data),
			.s_req_last(s_req_last), .s_rsp_valid(s_rsp_valid), .s_rsp_data(s_rsp_data),
			.rsp_idle(rsp_idle)
		);
	end
	endgenerate
endmodule

`default_nettype wire
