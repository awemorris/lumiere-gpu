/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Port-only lint stub for atg_su_tile used exclusively when linting
 * 16/32/64/128-SU structural fabric wrappers (mk/lint.sh).
 * atg_su_tile itself is linted in full in its own pass and in atg_top.
 */

`timescale 1ns / 1ps
`default_nettype none

/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNUSEDPARAM */
module atg_su_tile #(
	parameter NPHYS = 8,
	parameter NWARPS = 4,
	parameter WARP_W = 2,
	parameter GRP_W = 2,
	parameter NREGS = 32,
	parameter SB_ENTRIES = 4,
	parameter SBE_W = 2,
	parameter NSU = 1,
	parameter SU_INDEX = 0,
	parameter FRAG_RESERVE = 1,
	parameter PACKED = 0,
	parameter PK_SHARED = 0,
	parameter SUBGROUP = 0,
	parameter HAS_SA = 0,
	parameter MS4 = 0,
	parameter HAS_MESH = 0,
	parameter LDS_BYTES = 4096,
	parameter PT_ENTRIES = 64,
	parameter VARY_WORDS = 16,
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter MRT_COUNT = 1,
	parameter DUAL_SOURCE = 0,
	parameter SHARED_PT = 0,
	parameter HAS_GFX = 1,
	parameter HAS_TU = 1,
	parameter SKIP_EMPTY = 1,
	parameter SU_RW = 1,
	parameter [SU_RW-1:0] ROUTE_D = {SU_RW{1'b0}},
	parameter [SU_RW-1:0] ROUTE_I = {SU_RW{1'b0}},
	parameter RBIT_SU = 10,
	parameter FW = LINE_BYTES * 8,
	parameter RFW = LINE_BYTES * 8 + 10 + SU_RW,
	parameter PT_W = 1 + 3 + GRP_W + 7 + NPHYS + NPHYS * 32
) (
	input wire clk,
	input wire rst_n,
	input wire flush,

	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire cs_kick,
	input wire cs_mesh,
	input wire lc_kick,
	input wire [3:0] inv,
	input wire scrub,
	input wire [3:0] session_id,

	input wire vl_req,
	output wire vl_gnt,
	output wire [7:0] vl_ptbase,
	output wire vl_avail,
	input wire vl_we,
	input wire [5:0] vl_reg,
	input wire [4:0] vl_lane,
	input wire [31:0] vl_data,
	input wire vl_go,
	input wire [31:0] vl_mask,
	input wire [7:0] vl_go_ptbase,

	input wire fl_req,
	output wire fl_gnt,
	output wire fl_avail,
	input wire fl_we,
	input wire [5:0] fl_reg,
	input wire [4:0] fl_lane,
	input wire [31:0] fl_data,
	input wire fl_pw_we,
	input wire [11:0] fl_pw_addr,
	input wire [31:0] fl_pw_data,
	input wire fl_go,
	input wire [31:0] fl_mask,
	input wire [63:0] fl_info,

	input wire pt_rd,
	input wire [7:0] pt_idx,
	input wire [6:0] pt_word,
	output wire [31:0] pt_rdata,
	input wire pt_free,
	input wire [7:0] pt_free_idx,
	output wire [7:0] pt_done,

	output wire pt_exp_valid,
	input wire pt_exp_ready,
	output wire [PT_W-1:0] pt_exp_packed,

	output wire tx_valid,
	input wire tx_ready,
	output wire [7:0] tx_op,
	output wire [15:0] tx_slot,
	output wire [15:0] tx_samp_slot,
	output wire tx_vs,
	output wire tx_cs,
	output wire [3:0] tx_mask,
	output wire [639:0] tx_coord,
	output wire [11:0] tx_off,
	output wire [15:0] tx_tag,
	output wire tx_last,
	input wire tr_valid,
	output wire tr_ready,
	input wire [15:0] tr_tag,
	input wire [511:0] tr_data,
	input wire tr_last,

	output wire ex_valid,
	input wire ex_ready,
	output wire [15:0] ex_seq,
	output wire [31:0] ex_xy,
	output wire [3:0] ex_mask,
	output wire [511:0] ex_color,
	output wire [511:0] ex_color1,
	output wire ex_has_src1,
	output wire [127:0] ex_depth,
	output wire ex_last,
	input wire [15:0] ex_next,
	output wire [154:0] ex_aux,

	output wire mesh_valid,
	input wire mesh_ready,
	output wire [701:0] mesh_tri,
	output wire mesh_last,
	output wire [15:0] mesh_id,

	output wire t_req_valid,
	input wire t_req_ready,
	output wire [FW-1:0] t_req_data,
	output wire t_req_last,
	input wire t_rsp_valid,
	output wire t_rsp_ready,
	input wire [RFW-1:0] t_rsp_data,

	output wire at_valid,
	output wire [1:0] at_stage,
	input wire at_ready,
	output wire [3:0] at_op,
	output wire [ADDR_W-3:0] at_addr,
	output wire [31:0] at_a,
	output wire [31:0] at_b,
	input wire at_rsp_valid,
	input wire [31:0] at_old,
	input wire at_error,

	output wire sa_push_valid,
	input wire sa_push_ready,
	output wire [NPHYS*32-1:0] sa_push_data,
	input wire sa_pop_valid,
	output wire sa_pop_ready,
	input wire [NPHYS*32-1:0] sa_pop_data,
	output wire sa_ctl_valid,
	output wire [31:0] sa_ctl_data,
	input wire [31:0] sa_qstat,
	input wire [31:0] sa_stat,
	input wire [31:0] sa_qtag,

	output wire busy,
	output wire scrub_busy,
	output wire fault,
	output wire [7:0] fault_kind,
	output wire [63:0] fault_addr,
	output wire [3:0] fault_stage,
	output wire fault_wr,
	output wire [3:0] fsm
);
	assign vl_gnt = 1'b0;
	assign vl_ptbase = 8'd0;
	assign vl_avail = 1'b0;
	assign fl_gnt = 1'b0;
	assign fl_avail = 1'b0;
	assign pt_rdata = 32'd0;
	assign pt_done = 8'd0;
	assign pt_exp_valid = 1'b0;
	assign pt_exp_packed = {PT_W{1'b0}};
	assign tx_valid = 1'b0;
	assign tx_op = 8'd0;
	assign tx_slot = 16'd0;
	assign tx_samp_slot = 16'd0;
	assign tx_vs = 1'b0;
	assign tx_cs = 1'b0;
	assign tx_mask = 4'd0;
	assign tx_coord = 640'd0;
	assign tx_off = 12'd0;
	assign tx_tag = 16'd0;
	assign tx_last = 1'b0;
	assign tr_ready = 1'b0;
	assign ex_valid = 1'b0;
	assign ex_seq = 16'd0;
	assign ex_xy = 32'd0;
	assign ex_mask = 4'd0;
	assign ex_color = 512'd0;
	assign ex_color1 = 512'd0;
	assign ex_has_src1 = 1'b0;
	assign ex_depth = 128'd0;
	assign ex_last = 1'b0;
	assign ex_aux = 155'd0;
	assign mesh_valid = 1'b0;
	assign mesh_tri = 702'd0;
	assign mesh_last = 1'b0;
	assign mesh_id = 16'd0;
	assign t_req_valid = 1'b0;
	assign t_req_data = {FW{1'b0}};
	assign t_req_last = 1'b0;
	assign t_rsp_ready = 1'b0;
	assign at_valid = 1'b0;
	assign at_stage = 2'd0;
	assign at_op = 4'd0;
	assign at_addr = {(ADDR_W-2){1'b0}};
	assign at_a = 32'd0;
	assign at_b = 32'd0;
	assign sa_push_valid = 1'b0;
	assign sa_push_data = {(NPHYS*32){1'b0}};
	assign sa_pop_ready = 1'b0;
	assign sa_ctl_valid = 1'b0;
	assign sa_ctl_data = 32'd0;
	assign busy = 1'b0;
	assign scrub_busy = 1'b0;
	assign fault = 1'b0;
	assign fault_kind = 8'd0;
	assign fault_addr = 64'd0;
	assign fault_stage = 4'd0;
	assign fault_wr = 1'b0;
	assign fsm = 4'd0;
endmodule
/* verilator lint_on UNUSEDPARAM */
/* verilator lint_on DECLFILENAME */
/* verilator lint_on UNUSEDSIGNAL */
