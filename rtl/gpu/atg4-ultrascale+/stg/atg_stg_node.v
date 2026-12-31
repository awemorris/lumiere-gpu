/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_stg_node: STG Fabric Node for one STC (spec/atg4.md §8.10).
 *
 * 1-hop registered chain node with 8 lanes:
 *   1: Vertex warps (away from FPC, no ready)
 *   2: Fragment warps (away from FPC, no ready)
 *   3: Vertex exports / PT stream (towards FPC, valid/ready, upstream priority)
 *   4: Fragment exports (towards FPC, valid/ready, ROP order)
 *   5: L2 requests (towards L2, valid/ready, merges D$/I$/T$ + upstream)
 *   6: L2 responses (away from L2, no ready)
 *   7: Control (away from FPC, matches Lanes 1 & 2 latency)
 *   8: Status / slot return / busy / fault (towards FPC)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_stg_node #(
	parameter [1:0] STC_ID = 2'd0,
	parameter NWARPS = 4,
	parameter WARP_W = 2,
	parameter GRP_W = 2,
	parameter NPHYS = 4,
	parameter BEAT_W = 32,
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter TAG_W = 12
) (
	input wire clk,
	input wire rst_n,

	/* ---- Upstream (FPC side) <-> Downstream (L2 side) ---- */
	/* Lane 1: Vertex warps (FPC -> L2) */
	input wire up_l1_valid,
	input wire [1:0] up_l1_stc,
	input wire [WARP_W-1:0] up_l1_slot,
	input wire up_l1_we,
	input wire [5:0] up_l1_reg,
	input wire [4:0] up_l1_lane,
	input wire [NPHYS-1:0] up_l1_lmask,
	input wire [BEAT_W-1:0] up_l1_data,
	input wire up_l1_go,
	input wire [31:0] up_l1_mask,
	input wire [7:0] up_l1_ptbase,

	output reg dn_l1_valid,
	output reg [1:0] dn_l1_stc,
	output reg [WARP_W-1:0] dn_l1_slot,
	output reg dn_l1_we,
	output reg [5:0] dn_l1_reg,
	output reg [4:0] dn_l1_lane,
	output reg [NPHYS-1:0] dn_l1_lmask,
	output reg [BEAT_W-1:0] dn_l1_data,
	output reg dn_l1_go,
	output reg [31:0] dn_l1_mask,
	output reg [7:0] dn_l1_ptbase,

	/* Lane 2: Fragment warps (FPC -> L2) */
	input wire up_l2_valid,
	input wire [1:0] up_l2_stc,
	input wire [WARP_W-1:0] up_l2_slot,
	input wire up_l2_we,
	input wire [5:0] up_l2_reg,
	input wire [4:0] up_l2_lane,
	input wire [NPHYS-1:0] up_l2_lmask,
	input wire [BEAT_W-1:0] up_l2_data,
	input wire up_l2_pw_we,
	input wire [11:0] up_l2_pw_addr,
	input wire [3:0] up_l2_pw_wmask,
	input wire [127:0] up_l2_pw_data,
	input wire up_l2_go,
	input wire [31:0] up_l2_mask,
	input wire [95:0] up_l2_info,

	output reg dn_l2_valid,
	output reg [1:0] dn_l2_stc,
	output reg [WARP_W-1:0] dn_l2_slot,
	output reg dn_l2_we,
	output reg [5:0] dn_l2_reg,
	output reg [4:0] dn_l2_lane,
	output reg [NPHYS-1:0] dn_l2_lmask,
	output reg [BEAT_W-1:0] dn_l2_data,
	output reg dn_l2_pw_we,
	output reg [11:0] dn_l2_pw_addr,
	output reg [3:0] dn_l2_pw_wmask,
	output reg [127:0] dn_l2_pw_data,
	output reg dn_l2_go,
	output reg [31:0] dn_l2_mask,
	output reg [95:0] dn_l2_info,

	/* Lane 3: Vertex exports / PT stream (L2 -> FPC) */
	input wire dn_l3_valid,
	output wire dn_l3_ready,
	input wire dn_l3_end,
	input wire [2:0] dn_l3_blk,
	input wire [GRP_W-1:0] dn_l3_grp,
	input wire [6:0] dn_l3_word,
	input wire [NPHYS-1:0] dn_l3_mask,
	input wire [NPHYS*32-1:0] dn_l3_data,

	output reg up_l3_valid,
	input wire up_l3_ready,
	output reg up_l3_end,
	output reg [2:0] up_l3_blk,
	output reg [GRP_W-1:0] up_l3_grp,
	output reg [6:0] up_l3_word,
	output reg [NPHYS-1:0] up_l3_mask,
	output reg [NPHYS*32-1:0] up_l3_data,

	/* Lane 4: Fragment exports (L2 -> FPC) */
	input wire dn_l4_valid,
	output wire dn_l4_ready,
	input wire [15:0] dn_l4_seq,
	input wire [31:0] dn_l4_xy,
	input wire [3:0] dn_l4_mask,
	input wire [511:0] dn_l4_color,
	input wire [511:0] dn_l4_color1,
	input wire dn_l4_has_src1,
	input wire [127:0] dn_l4_depth,
	input wire dn_l4_last,
	input wire [166:0] dn_l4_aux,

	output reg up_l4_valid,
	input wire up_l4_ready,
	output reg [15:0] up_l4_seq,
	output reg [31:0] up_l4_xy,
	output reg [3:0] up_l4_mask,
	output reg [511:0] up_l4_color,
	output reg [511:0] up_l4_color1,
	output reg up_l4_has_src1,
	output reg [127:0] up_l4_depth,
	output reg up_l4_last,
	output reg [166:0] up_l4_aux,
	input wire [15:0] ex_next,

	/* Lane 5: L2 requests (FPC -> L2) */
	input wire up_l5_valid,
	output wire up_l5_ready,
	input wire up_l5_write,
	input wire up_l5_insn,
	input wire up_l5_atom,
	input wire [ADDR_W-LINE_SHIFT-1:0] up_l5_line,
	input wire [LINE_BYTES-1:0] up_l5_be,
	input wire [LINE_BYTES*8-1:0] up_l5_wdata,
	input wire [TAG_W-1:0] up_l5_tag,

	output reg dn_l5_valid,
	input wire dn_l5_ready,
	output reg dn_l5_write,
	output reg dn_l5_insn,
	output reg dn_l5_atom,
	output reg [ADDR_W-LINE_SHIFT-1:0] dn_l5_line,
	output reg [LINE_BYTES-1:0] dn_l5_be,
	output reg [LINE_BYTES*8-1:0] dn_l5_wdata,
	output reg [TAG_W-1:0] dn_l5_tag,

	/* Lane 6: L2 responses (L2 -> FPC, no ready) */
	input wire dn_l6_valid,
	input wire dn_l6_write,
	input wire [TAG_W-1:0] dn_l6_tag,
	input wire [LINE_BYTES*8-1:0] dn_l6_rdata,
	input wire dn_l6_error,

	output reg up_l6_valid,
	output reg up_l6_write,
	output reg [TAG_W-1:0] up_l6_tag,
	output reg [LINE_BYTES*8-1:0] up_l6_rdata,
	output reg up_l6_error,

	/* Lane 7: Control (FPC -> L2) */
	input wire up_l7_st_we,
	input wire [9:0] up_l7_st_idx,
	input wire [31:0] up_l7_st_wdata,
	input wire up_l7_sess_abort,
	input wire up_l7_cs_kick,
	input wire up_l7_cs_mesh,
	input wire up_l7_lc_kick,
	input wire [3:0] up_l7_inv,
	input wire up_l7_scrub,
	input wire up_l7_inval_l2,
	input wire up_l7_desc_bind_valid,
	input wire up_l7_desc_bind_cs,
	input wire up_l7_desc_bind_kind,
	input wire [2:0] up_l7_desc_bind_set,
	input wire [63:0] up_l7_desc_bind_va,
	input wire [15:0] up_l7_desc_bind_size,
	input wire up_l7_desc_inval,
	input wire up_l7_wg_valid,
	input wire [1:0] up_l7_wg_stc,
	input wire up_l7_wg_mesh,
	input wire [47:0] up_l7_wg_id,
	input wire [NWARPS-1:0] up_l7_wg_slot_mask,

	output reg dn_l7_st_we,
	output reg [9:0] dn_l7_st_idx,
	output reg [31:0] dn_l7_st_wdata,
	output reg dn_l7_sess_abort,
	output reg dn_l7_cs_kick,
	output reg dn_l7_cs_mesh,
	output reg dn_l7_lc_kick,
	output reg [3:0] dn_l7_inv,
	output reg dn_l7_scrub,
	output reg dn_l7_inval_l2,
	output reg dn_l7_desc_bind_valid,
	output reg dn_l7_desc_bind_cs,
	output reg dn_l7_desc_bind_kind,
	output reg [2:0] dn_l7_desc_bind_set,
	output reg [63:0] dn_l7_desc_bind_va,
	output reg [15:0] dn_l7_desc_bind_size,
	output reg dn_l7_desc_inval,
	output reg dn_l7_wg_valid,
	output reg [1:0] dn_l7_wg_stc,
	output reg dn_l7_wg_mesh,
	output reg [47:0] dn_l7_wg_id,
	output reg [NWARPS-1:0] dn_l7_wg_slot_mask,

	/* Lane 8: Status (L2 -> FPC) */
	input wire dn_l8_ret_valid,
	input wire [1:0] dn_l8_ret_stc,
	input wire [WARP_W-1:0] dn_l8_ret_slot,
	input wire dn_l8_busy,
	input wire dn_l8_abort_empty,
	input wire dn_l8_fault,
	input wire [7:0] dn_l8_fault_kind,
	input wire [63:0] dn_l8_fault_addr,
	input wire [3:0] dn_l8_fault_stage,
	input wire dn_l8_fault_wr,
	input wire dn_l8_wg_done_valid,
	input wire [1:0] dn_l8_wg_done_stc,

	output reg up_l8_ret_valid,
	output reg [1:0] up_l8_ret_stc,
	output reg [WARP_W-1:0] up_l8_ret_slot,
	output reg up_l8_busy,
	output reg up_l8_abort_empty,
	output reg up_l8_fault,
	output reg [7:0] up_l8_fault_kind,
	output reg [63:0] up_l8_fault_addr,
	output reg [3:0] up_l8_fault_stage,
	output reg up_l8_fault_wr,
	output reg up_l8_wg_done_valid,
	output reg [1:0] up_l8_wg_done_stc,

	/* ---- Local STC interface ---- */
	output wire stc_st_we,
	output wire [9:0] stc_st_idx,
	output wire [31:0] stc_st_wdata,
	output wire stc_sess_abort,
	output wire stc_cs_kick,
	output wire stc_cs_mesh,
	output wire stc_lc_kick,
	output wire [3:0] stc_inv,
	output wire stc_scrub,
	output wire stc_desc_bind_valid,
	output wire stc_desc_bind_cs,
	output wire stc_desc_bind_kind,
	output wire [2:0] stc_desc_bind_set,
	output wire [63:0] stc_desc_bind_va,
	output wire [15:0] stc_desc_bind_size,
	output wire stc_desc_inval,
	output wire stc_wg_valid,
	output wire stc_wg_mesh,
	output wire [47:0] stc_wg_id,
	output wire [NWARPS-1:0] stc_wg_slot_mask,
	input wire stc_wg_done,

	output wire stc_vl_req,
	output wire stc_vl_we,
	output wire [5:0] stc_vl_reg,
	output wire [4:0] stc_vl_lane,
	output wire [NPHYS-1:0] stc_vl_lmask,
	output wire [BEAT_W-1:0] stc_vl_data,
	output wire stc_vl_go,
	output wire [31:0] stc_vl_mask,
	output wire [7:0] stc_vl_go_ptbase,

	output wire stc_fl_req,
	output wire stc_fl_we,
	output wire [5:0] stc_fl_reg,
	output wire [4:0] stc_fl_lane,
	output wire [NPHYS-1:0] stc_fl_lmask,
	output wire [BEAT_W-1:0] stc_fl_data,
	output wire stc_fl_pw_we,
	output wire [11:0] stc_fl_pw_addr,
	output wire [3:0] stc_fl_pw_wmask,
	output wire [127:0] stc_fl_pw_data,
	output wire stc_fl_go,
	output wire [31:0] stc_fl_mask,
	output wire [95:0] stc_fl_info,

	input wire stc_pt_exp_valid,
	output wire stc_pt_exp_ready,
	input wire stc_pt_exp_end,
	input wire [2:0] stc_pt_exp_blk,
	input wire [GRP_W-1:0] stc_pt_exp_grp,
	input wire [6:0] stc_pt_exp_word,
	input wire [NPHYS-1:0] stc_pt_exp_mask,
	input wire [NPHYS*32-1:0] stc_pt_exp_data,

	input wire stc_ex_valid,
	output wire stc_ex_ready,
	input wire [15:0] stc_ex_seq,
	input wire [31:0] stc_ex_xy,
	input wire [3:0] stc_ex_mask,
	input wire [511:0] stc_ex_color,
	input wire [511:0] stc_ex_color1,
	input wire stc_ex_has_src1,
	input wire [127:0] stc_ex_depth,
	input wire stc_ex_last,
	input wire [166:0] stc_ex_aux,

	/* Local STC D$/I$/T$ */
	input wire stc_d_req_valid,
	output wire stc_d_req_ready,
	input wire stc_d_req_write,
	input wire stc_d_req_atom,
	input wire [ADDR_W-LINE_SHIFT-1:0] stc_d_req_line,
	input wire [LINE_BYTES-1:0] stc_d_req_be,
	input wire [LINE_BYTES*8-1:0] stc_d_req_wdata,
	input wire [7:0] stc_d_req_tag,
	output wire stc_d_rsp_valid,
	output wire stc_d_rsp_write,
	output wire [7:0] stc_d_rsp_tag,
	output wire [LINE_BYTES*8-1:0] stc_d_rsp_rdata,
	output wire stc_d_rsp_error,

	input wire stc_i_req_valid,
	output wire stc_i_req_ready,
	input wire stc_i_req_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] stc_i_req_line,
	input wire [LINE_BYTES-1:0] stc_i_req_be,
	input wire [LINE_BYTES*8-1:0] stc_i_req_wdata,
	input wire [7:0] stc_i_req_tag,
	output wire stc_i_rsp_valid,
	output wire stc_i_rsp_write,
	output wire [7:0] stc_i_rsp_tag,
	output wire [LINE_BYTES*8-1:0] stc_i_rsp_rdata,
	output wire stc_i_rsp_error,

	input wire stc_t_req_valid,
	output wire stc_t_req_ready,
	input wire stc_t_req_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] stc_t_req_line,
	input wire [LINE_BYTES-1:0] stc_t_req_be,
	input wire [LINE_BYTES*8-1:0] stc_t_req_wdata,
	input wire [7:0] stc_t_req_tag,
	output wire stc_t_rsp_valid,
	output wire stc_t_rsp_write,
	output wire [7:0] stc_t_rsp_tag,
	output wire [LINE_BYTES*8-1:0] stc_t_rsp_rdata,
	output wire stc_t_rsp_error,

	input wire stc_busy,
	input wire stc_ret_valid,
	input wire [WARP_W-1:0] stc_ret_slot,
	input wire stc_fault,
	input wire [7:0] stc_fault_kind,
	input wire [63:0] stc_fault_addr,
	input wire [3:0] stc_fault_stage,
	input wire stc_fault_wr
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam PT_DATA_W = NPHYS * 32;

	/* Lane 1 & 2 local decode (registered at dn_l1/dn_l2 for next node) */
	wire l1_for_me = up_l1_valid && (up_l1_stc == STC_ID);
	wire l2_for_me = up_l2_valid && (up_l2_stc == STC_ID);

	assign stc_vl_req       = l1_for_me && !up_l1_we && !up_l1_go;
	assign stc_vl_we        = l1_for_me && up_l1_we;
	assign stc_vl_reg       = up_l1_reg;
	assign stc_vl_lane      = up_l1_lane;
	assign stc_vl_lmask     = up_l1_lmask;
	assign stc_vl_data      = up_l1_data;
	assign stc_vl_go        = l1_for_me && up_l1_go;
	assign stc_vl_mask      = up_l1_mask;
	assign stc_vl_go_ptbase = up_l1_ptbase;

	assign stc_fl_req     = l2_for_me && !up_l2_we && !up_l2_pw_we && !up_l2_go;
	assign stc_fl_we      = l2_for_me && up_l2_we;
	assign stc_fl_reg     = up_l2_reg;
	assign stc_fl_lane    = up_l2_lane;
	assign stc_fl_lmask   = up_l2_lmask;
	assign stc_fl_data    = up_l2_data;
	assign stc_fl_pw_we   = l2_for_me && up_l2_pw_we;
	assign stc_fl_pw_addr = up_l2_pw_addr;
	assign stc_fl_pw_wmask = up_l2_pw_wmask;
	assign stc_fl_pw_data = up_l2_pw_data;
	assign stc_fl_go      = l2_for_me && up_l2_go;
	assign stc_fl_mask    = up_l2_mask;
	assign stc_fl_info    = up_l2_info;

	/* Lane 7 local tap (same cycle as Lane 1 & 2) */
	assign stc_st_we           = up_l7_st_we;
	assign stc_st_idx          = up_l7_st_idx;
	assign stc_st_wdata        = up_l7_st_wdata;
	assign stc_sess_abort      = up_l7_sess_abort;
	assign stc_cs_kick         = up_l7_cs_kick;
	assign stc_cs_mesh         = up_l7_cs_mesh;
	assign stc_lc_kick         = up_l7_lc_kick;
	assign stc_inv             = up_l7_inv;
	assign stc_scrub           = up_l7_scrub;
	assign stc_desc_bind_valid = up_l7_desc_bind_valid;
	assign stc_desc_bind_cs    = up_l7_desc_bind_cs;
	assign stc_desc_bind_kind  = up_l7_desc_bind_kind;
	assign stc_desc_bind_set   = up_l7_desc_bind_set;
	assign stc_desc_bind_va    = up_l7_desc_bind_va;
	assign stc_desc_bind_size  = up_l7_desc_bind_size;
	assign stc_desc_inval      = up_l7_desc_inval;
	assign stc_wg_valid        = up_l7_wg_valid && (up_l7_wg_stc == STC_ID);
	assign stc_wg_mesh         = up_l7_wg_mesh;
	assign stc_wg_id           = up_l7_wg_id;
	assign stc_wg_slot_mask    = up_l7_wg_slot_mask;

	/* Lane 3 (PT export): upstream priority, keeps local order */
	wire l3_can_take = !up_l3_valid || up_l3_ready;
	wire l3_take_dn  = l3_can_take && dn_l3_valid;
	wire l3_take_loc = l3_can_take && !dn_l3_valid && stc_pt_exp_valid;
	assign dn_l3_ready      = l3_can_take;
	assign stc_pt_exp_ready = l3_can_take && !dn_l3_valid;

	/* Lane 4 (Fragment export): ROP order, no overtaking */
	wire l4_can_take = !up_l4_valid || up_l4_ready;
	wire dn_l4_match  = dn_l4_valid && (dn_l4_seq == ex_next);
	wire loc_l4_match = stc_ex_valid && (stc_ex_seq == ex_next);
	wire l4_take_dn   = l4_can_take && dn_l4_valid && (dn_l4_match || !loc_l4_match);
	wire l4_take_loc  = l4_can_take && stc_ex_valid && !l4_take_dn;
	assign dn_l4_ready  = l4_take_dn;
	assign stc_ex_ready = l4_take_loc;

	/* Lane 5 (L2 request): upstream priority, then local D$/I$/T$ round-robin */
	reg [1:0] rr_r;
	wire l5_can_take = !dn_l5_valid || dn_l5_ready;
	wire l5_take_up  = l5_can_take && up_l5_valid;
	wire [2:0] loc_req_v = {stc_t_req_valid, stc_i_req_valid, stc_d_req_valid};
	reg [1:0] loc_sel;
	reg loc_any;
	always @(*) begin
		loc_any = |loc_req_v;
		loc_sel = 2'd0;
		case (rr_r)
		2'd0: begin
			if (stc_d_req_valid) loc_sel = 2'd0;
			else if (stc_i_req_valid) loc_sel = 2'd1;
			else loc_sel = 2'd2;
		end
		2'd1: begin
			if (stc_i_req_valid) loc_sel = 2'd1;
			else if (stc_t_req_valid) loc_sel = 2'd2;
			else loc_sel = 2'd0;
		end
		default: begin
			if (stc_t_req_valid) loc_sel = 2'd2;
			else if (stc_d_req_valid) loc_sel = 2'd0;
			else loc_sel = 2'd1;
		end
		endcase
	end
	wire l5_take_loc = l5_can_take && !up_l5_valid && loc_any;
	assign up_l5_ready     = l5_can_take;
	assign stc_d_req_ready = l5_take_loc && (loc_sel == 2'd0);
	assign stc_i_req_ready = l5_take_loc && (loc_sel == 2'd1);
	assign stc_t_req_ready = l5_take_loc && (loc_sel == 2'd2);

	/* Lane 6 (L2 response): local delivery (no ready) */
	wire l6_for_me = dn_l6_valid && (dn_l6_tag[11:10] == STC_ID);
	assign stc_d_rsp_valid = l6_for_me && (dn_l6_tag[9:8] == 2'd0);
	assign stc_d_rsp_write = dn_l6_write;
	assign stc_d_rsp_tag   = dn_l6_tag[7:0];
	assign stc_d_rsp_rdata = dn_l6_rdata;
	assign stc_d_rsp_error = dn_l6_error;

	assign stc_i_rsp_valid = l6_for_me && (dn_l6_tag[9:8] == 2'd1);
	assign stc_i_rsp_write = dn_l6_write;
	assign stc_i_rsp_tag   = dn_l6_tag[7:0];
	assign stc_i_rsp_rdata = dn_l6_rdata;
	assign stc_i_rsp_error = dn_l6_error;

	assign stc_t_rsp_valid = l6_for_me && (dn_l6_tag[9:8] == 2'd2);
	assign stc_t_rsp_write = dn_l6_write;
	assign stc_t_rsp_tag   = dn_l6_tag[7:0];
	assign stc_t_rsp_rdata = dn_l6_rdata;
	assign stc_t_rsp_error = dn_l6_error;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			dn_l1_valid  <= 1'b0;
			dn_l1_stc    <= 2'd0;
			dn_l1_slot   <= {WARP_W{1'b0}};
			dn_l1_we     <= 1'b0;
			dn_l1_reg    <= 6'd0;
			dn_l1_lane   <= 5'd0;
			dn_l1_lmask  <= {NPHYS{1'b0}};
			dn_l1_data   <= {BEAT_W{1'b0}};
			dn_l1_go     <= 1'b0;
			dn_l1_mask   <= 32'd0;
			dn_l1_ptbase <= 8'd0;
			dn_l2_valid   <= 1'b0;
			dn_l2_stc     <= 2'd0;
			dn_l2_slot    <= {WARP_W{1'b0}};
			dn_l2_we      <= 1'b0;
			dn_l2_reg     <= 6'd0;
			dn_l2_lane    <= 5'd0;
			dn_l2_lmask   <= {NPHYS{1'b0}};
			dn_l2_data    <= {BEAT_W{1'b0}};
			dn_l2_pw_we   <= 1'b0;
			dn_l2_pw_addr <= 12'd0;
			dn_l2_pw_wmask <= 4'd0;
			dn_l2_pw_data <= 128'd0;
			dn_l2_go      <= 1'b0;
			dn_l2_mask    <= 32'd0;
			dn_l2_info    <= 96'd0;
			up_l3_valid <= 1'b0;
			up_l3_end   <= 1'b0;
			up_l3_blk   <= 3'd0;
			up_l3_grp   <= {GRP_W{1'b0}};
			up_l3_word  <= 7'd0;
			up_l3_mask  <= {NPHYS{1'b0}};
			up_l3_data  <= {PT_DATA_W{1'b0}};
			up_l4_valid    <= 1'b0;
			up_l4_seq      <= 16'd0;
			up_l4_xy       <= 32'd0;
			up_l4_mask     <= 4'd0;
			up_l4_color    <= 512'd0;
			up_l4_color1   <= 512'd0;
			up_l4_has_src1 <= 1'b0;
			up_l4_depth    <= 128'd0;
			up_l4_last     <= 1'b0;
			up_l4_aux      <= 167'd0;
			dn_l5_valid <= 1'b0;
			dn_l5_write <= 1'b0;
			dn_l5_insn  <= 1'b0;
			dn_l5_atom  <= 1'b0;
			dn_l5_line  <= {LA_W{1'b0}};
			dn_l5_be    <= {LINE_BYTES{1'b0}};
			dn_l5_wdata <= {LINE_BITS{1'b0}};
			dn_l5_tag   <= {TAG_W{1'b0}};
			rr_r        <= 2'd0;
			up_l6_valid <= 1'b0;
			up_l6_write <= 1'b0;
			up_l6_tag   <= {TAG_W{1'b0}};
			up_l6_rdata <= {LINE_BITS{1'b0}};
			up_l6_error <= 1'b0;
			dn_l7_st_we           <= 1'b0;
			dn_l7_st_idx          <= 10'd0;
			dn_l7_st_wdata        <= 32'd0;
			dn_l7_sess_abort      <= 1'b0;
			dn_l7_cs_kick         <= 1'b0;
			dn_l7_cs_mesh         <= 1'b0;
			dn_l7_lc_kick         <= 1'b0;
			dn_l7_inv             <= 4'd0;
			dn_l7_scrub           <= 1'b0;
			dn_l7_inval_l2        <= 1'b0;
			dn_l7_desc_bind_valid <= 1'b0;
			dn_l7_desc_bind_cs    <= 1'b0;
			dn_l7_desc_bind_kind  <= 1'b0;
			dn_l7_desc_bind_set   <= 3'd0;
			dn_l7_desc_bind_va    <= 64'd0;
			dn_l7_desc_bind_size  <= 16'd0;
			dn_l7_desc_inval      <= 1'b0;
			up_l8_ret_valid   <= 1'b0;
			up_l8_ret_stc     <= 2'd0;
			up_l8_ret_slot    <= {WARP_W{1'b0}};
			up_l8_busy        <= 1'b0;
			up_l8_abort_empty <= 1'b1;
			up_l8_fault       <= 1'b0;
			up_l8_fault_kind  <= 8'd0;
			up_l8_fault_addr  <= 64'd0;
			up_l8_fault_stage <= 4'd0;
			up_l8_fault_wr    <= 1'b0;
		end else begin
			/* Lane 1 & 2 forward */
			dn_l1_valid  <= up_l1_valid && !l1_for_me;
			dn_l1_stc    <= up_l1_stc;
			dn_l1_slot   <= up_l1_slot;
			dn_l1_we     <= up_l1_we;
			dn_l1_reg    <= up_l1_reg;
			dn_l1_lane   <= up_l1_lane;
			dn_l1_lmask  <= up_l1_lmask;
			dn_l1_data   <= up_l1_data;
			dn_l1_go     <= up_l1_go;
			dn_l1_mask   <= up_l1_mask;
			dn_l1_ptbase <= up_l1_ptbase;

			dn_l2_valid   <= up_l2_valid && !l2_for_me;
			dn_l2_stc     <= up_l2_stc;
			dn_l2_slot    <= up_l2_slot;
			dn_l2_we      <= up_l2_we;
			dn_l2_reg     <= up_l2_reg;
			dn_l2_lane    <= up_l2_lane;
			dn_l2_lmask   <= up_l2_lmask;
			dn_l2_data    <= up_l2_data;
			dn_l2_pw_we   <= up_l2_pw_we;
			dn_l2_pw_addr <= up_l2_pw_addr;
			dn_l2_pw_wmask <= up_l2_pw_wmask;
			dn_l2_pw_data <= up_l2_pw_data;
			dn_l2_go      <= up_l2_go;
			dn_l2_mask    <= up_l2_mask;
			dn_l2_info    <= up_l2_info;

			/* Lane 3 */
			if (l3_take_dn) begin
				up_l3_valid <= 1'b1;
				up_l3_end   <= dn_l3_end;
				up_l3_blk   <= dn_l3_blk;
				up_l3_grp   <= dn_l3_grp;
				up_l3_word  <= dn_l3_word;
				up_l3_mask  <= dn_l3_mask;
				up_l3_data  <= dn_l3_data;
			end else if (l3_take_loc) begin
				up_l3_valid <= 1'b1;
				up_l3_end   <= stc_pt_exp_end;
				up_l3_blk   <= stc_pt_exp_blk;
				up_l3_grp   <= stc_pt_exp_grp;
				up_l3_word  <= stc_pt_exp_word;
				up_l3_mask  <= stc_pt_exp_mask;
				up_l3_data  <= stc_pt_exp_data;
			end else if (up_l3_ready) begin
				up_l3_valid <= 1'b0;
			end

			/* Lane 4 */
			if (up_l7_sess_abort) begin
				up_l4_valid <= 1'b0;
			end else if (l4_take_dn) begin
				up_l4_valid    <= 1'b1;
				up_l4_seq      <= dn_l4_seq;
				up_l4_xy       <= dn_l4_xy;
				up_l4_mask     <= dn_l4_mask;
				up_l4_color    <= dn_l4_color;
				up_l4_color1   <= dn_l4_color1;
				up_l4_has_src1 <= dn_l4_has_src1;
				up_l4_depth    <= dn_l4_depth;
				up_l4_last     <= dn_l4_last;
				up_l4_aux      <= dn_l4_aux;
			end else if (l4_take_loc) begin
				up_l4_valid    <= 1'b1;
				up_l4_seq      <= stc_ex_seq;
				up_l4_xy       <= stc_ex_xy;
				up_l4_mask     <= stc_ex_mask;
				up_l4_color    <= stc_ex_color;
				up_l4_color1   <= stc_ex_color1;
				up_l4_has_src1 <= stc_ex_has_src1;
				up_l4_depth    <= stc_ex_depth;
				up_l4_last     <= stc_ex_last;
				up_l4_aux      <= stc_ex_aux;
			end else if (up_l4_ready) begin
				up_l4_valid <= 1'b0;
			end

			/* Lane 5 */
			if (l5_take_up) begin
				dn_l5_valid <= 1'b1;
				dn_l5_write <= up_l5_write;
				dn_l5_insn  <= up_l5_insn;
				dn_l5_atom  <= up_l5_atom;
				dn_l5_line  <= up_l5_line;
				dn_l5_be    <= up_l5_be;
				dn_l5_wdata <= up_l5_wdata;
				dn_l5_tag   <= up_l5_tag;
			end else if (l5_take_loc) begin
				dn_l5_valid <= 1'b1;
				case (loc_sel)
				2'd0: begin
					dn_l5_write <= stc_d_req_write;
					dn_l5_insn  <= 1'b0;
					dn_l5_atom  <= stc_d_req_atom;
					dn_l5_line  <= stc_d_req_line;
					dn_l5_be    <= stc_d_req_be;
					dn_l5_wdata <= stc_d_req_wdata;
					dn_l5_tag   <= {STC_ID, 2'd0, stc_d_req_tag};
					rr_r        <= 2'd1;
				end
				2'd1: begin
					dn_l5_write <= stc_i_req_write;
					dn_l5_insn  <= 1'b1;
					dn_l5_atom  <= 1'b0;
					dn_l5_line  <= stc_i_req_line;
					dn_l5_be    <= stc_i_req_be;
					dn_l5_wdata <= stc_i_req_wdata;
					dn_l5_tag   <= {STC_ID, 2'd1, stc_i_req_tag};
					rr_r        <= 2'd2;
				end
				default: begin
					dn_l5_write <= stc_t_req_write;
					dn_l5_insn  <= 1'b0;
					dn_l5_atom  <= 1'b0;
					dn_l5_line  <= stc_t_req_line;
					dn_l5_be    <= stc_t_req_be;
					dn_l5_wdata <= stc_t_req_wdata;
					dn_l5_tag   <= {STC_ID, 2'd2, stc_t_req_tag};
					rr_r        <= 2'd0;
				end
				endcase
			end else if (dn_l5_ready) begin
				dn_l5_valid <= 1'b0;
			end

			/* Lane 6 */
			up_l6_valid <= dn_l6_valid && !l6_for_me;
			up_l6_write <= dn_l6_write;
			up_l6_tag   <= dn_l6_tag;
			up_l6_rdata <= dn_l6_rdata;
			up_l6_error <= dn_l6_error;

			/* Lane 7 */
			dn_l7_st_we           <= up_l7_st_we;
			dn_l7_st_idx          <= up_l7_st_idx;
			dn_l7_st_wdata        <= up_l7_st_wdata;
			dn_l7_sess_abort      <= up_l7_sess_abort;
			dn_l7_cs_kick         <= up_l7_cs_kick;
			dn_l7_cs_mesh         <= up_l7_cs_mesh;
			dn_l7_lc_kick         <= up_l7_lc_kick;
			dn_l7_inv             <= up_l7_inv;
			dn_l7_scrub           <= up_l7_scrub;
			dn_l7_inval_l2        <= up_l7_inval_l2;
			dn_l7_desc_bind_valid <= up_l7_desc_bind_valid;
			dn_l7_desc_bind_cs    <= up_l7_desc_bind_cs;
			dn_l7_desc_bind_kind  <= up_l7_desc_bind_kind;
			dn_l7_desc_bind_set   <= up_l7_desc_bind_set;
			dn_l7_desc_bind_va    <= up_l7_desc_bind_va;
			dn_l7_desc_bind_size  <= up_l7_desc_bind_size;
			dn_l7_desc_inval      <= up_l7_desc_inval;
			dn_l7_wg_valid        <= up_l7_wg_valid;
			dn_l7_wg_stc          <= up_l7_wg_stc;
			dn_l7_wg_mesh         <= up_l7_wg_mesh;
			dn_l7_wg_id           <= up_l7_wg_id;
			dn_l7_wg_slot_mask    <= up_l7_wg_slot_mask;

			/* Lane 8 */
			if (stc_wg_done) begin
				up_l8_wg_done_valid <= 1'b1;
				up_l8_wg_done_stc   <= STC_ID;
			end else begin
				up_l8_wg_done_valid <= dn_l8_wg_done_valid;
				up_l8_wg_done_stc   <= dn_l8_wg_done_stc;
			end
			if (stc_ret_valid) begin
				up_l8_ret_valid <= 1'b1;
				up_l8_ret_stc   <= STC_ID;
				up_l8_ret_slot  <= stc_ret_slot;
			end else begin
				up_l8_ret_valid <= dn_l8_ret_valid;
				up_l8_ret_stc   <= dn_l8_ret_stc;
				up_l8_ret_slot  <= dn_l8_ret_slot;
			end
			up_l8_busy        <= dn_l8_busy || stc_busy || up_l3_valid || up_l4_valid || dn_l5_valid;
			up_l8_abort_empty <= dn_l8_abort_empty && !stc_busy && !up_l3_valid && !up_l4_valid && !dn_l5_valid;
			up_l8_fault       <= stc_fault || dn_l8_fault;
			if (stc_fault) begin
				up_l8_fault_kind  <= stc_fault_kind;
				up_l8_fault_addr  <= stc_fault_addr;
				up_l8_fault_stage <= stc_fault_stage;
				up_l8_fault_wr    <= stc_fault_wr;
			end else if (dn_l8_fault) begin
				up_l8_fault_kind  <= dn_l8_fault_kind;
				up_l8_fault_addr  <= dn_l8_fault_addr;
				up_l8_fault_stage <= dn_l8_fault_stage;
				up_l8_fault_wr    <= dn_l8_fault_wr;
			end
		end
	end
endmodule

`default_nettype wire
