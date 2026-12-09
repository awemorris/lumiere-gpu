/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_sched: The SU's warp scheduler: warp slots and their PCs, slot
 * allocation for vertex warps (VF), fragment warps (RX) and compute
 * workgroups (DISPATCH), round-robin selection of a ready warp for fetch,
 * and the warp-info word for special operands.
 *
 * The behaviour, and where it differs from
 * the design: spec/gpu/su/atg_su_sched.md (§10 Status).
 */

`timescale 1ns / 1ps
`default_nettype none

/* verilator lint_off BLKSEQ */
module atg_su_sched #(
	parameter NPHYS = 8,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
	parameter NWARPS = 4,	/* Resident warps (slots): 2, 4 or 8 */
	parameter WARP_W = 2,	/* log2(NWARPS) */
	parameter NSU = 1,	/* Number of SUs (compute workgroups are shared out: this SU takes wg_id % NSU == SU_INDEX) */
	parameter SU_INDEX = 0,	/* This SU's number */
	parameter FRAG_RESERVE = 1,	/* Slots kept for fragment warps (design §3.8; KC705 2) */
	parameter GTO = 1,	/* Scheduling policy: 1 = Greedy-Then-Oldest, 0 = Round-Robin */
	parameter USE_QW_REP = 0,	/* 1: use 4-slice replicated q_warp_rep */
	parameter HAS_GFX = 1,	/* 1: vertex/fragment scheduling enabled; 0: compute-only */
	parameter SHARED_PT = 0	/* 1: shared Spine PT; ignore local pt_ok */
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	output reg [31:0] vs_base_hi,
	output reg [31:0] fs_base_hi,
	output reg [31:0] cs_base_hi,
	input wire cs_kick,
	input wire cs_mesh,
	output wire cs_is_mesh_act,
	/* Vertex warp allocation (VF, via atg_su ports vl_*) */
	input wire vl_req,
	output wire vl_gnt,
	output wire [WARP_W-1:0] vl_slot,
	output wire vl_avail,
	input wire vl_go,
	input wire [31:0] vl_mask,
	/* Fragment warp allocation (RX, via atg_su ports fl_*) */
	input wire fl_req,
	output wire fl_gnt,
	output wire [WARP_W-1:0] fl_slot,
	output wire fl_avail,
	input wire fl_go,
	input wire [31:0] fl_mask,
	input wire [63:0] fl_info,
	/* Fetch (to atg_su_fetch) */
	output wire f_valid,
	input wire f_ready,
	output wire [WARP_W-1:0] f_warp,
	output wire [15:0] f_pc,
	output wire [31:0] f_addr,
	output wire f_addr_cy,
	/* Feedback (from atg_su_sb and atg_su_exec) */
	input wire fb_valid,
	input wire [WARP_W-1:0] fb_warp,
	input wire [1:0] fb_kind,
	input wire [NWARPS-1:0] wake,
	input wire [NWARPS-1:0] warp_ready,
	input wire wc_valid,
	input wire [WARP_W-1:0] wc_warp,
	input wire [1:0] wc_op,
	input wire [15:0] wc_pc,
	/* Warp information */
	input wire [WARP_W-1:0] q_warp,
	input wire [WARP_W*4-1:0] q_warp_rep,
	output wire [159:0] q_info,
	output wire [31:0] q_ext,
	output wire init_valid,
	output wire [WARP_W-1:0] init_warp,
	output wire [31:0] init_mask,
	input wire pt_ok,
	input wire xr_valid,
	input wire [WARP_W-1:0] xr_warp,
	output wire busy
);
`include "atg_su_uop.vh"
`include "ghci_regs.vh"
`include "atg1_regs.vh"

	localparam G = 32 / NPHYS;
	localparam GAP_W = 3;
	localparam [2:0] S_FREE = 3'd0, S_ALLOC = 3'd1, S_READY = 3'd2, S_FETCH = 3'd3,
		S_WC = 3'd4, S_REPLAY = 3'd5, S_BAR = 3'd6, S_ENDED = 3'd7;
	localparam [1:0] K_VERT = 2'd0, K_FRAG = 2'd1, K_COMP = 2'd2;

	wire rst_p = !rst_n;

	/* STATE: program bases, WG_SIZE, the DISPATCH grid. */
	reg [31:0] vs_base, fs_base, cs_base;
	reg [7:0] wg_x, wg_y, wg_z;
	reg [15:0] grid_x, grid_y, grid_z;
	reg [15:0] grid_x_m1, grid_y_m1, grid_z_m1;
	wire [15:0] st_wdata_m1;
	wire wdata_m1_bo_unused;
	am_sub #(.W(16)) u_wdata_m1 (.a(st_wdata[15:0]), .b(16'd0), .bi(1'b1), .d(st_wdata_m1), .bo(wdata_m1_bo_unused));
	wire we_vsh_lo, we_vsh_hi, we_fsh_lo, we_fsh_hi, we_csh_lo, we_csh_hi;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wvshl (.I0(st_we && (st_idx == GHCI_S_VS_BASE_HI)), .O(we_vsh_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wvshh (.I0(st_we && (st_idx == GHCI_S_VS_BASE_HI)), .O(we_vsh_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wfshl (.I0(st_we && (st_idx == GHCI_S_FS_BASE_HI)), .O(we_fsh_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wfshh (.I0(st_we && (st_idx == GHCI_S_FS_BASE_HI)), .O(we_fsh_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wcshl (.I0(st_we && (st_idx == GHCI_S_CS_BASE_HI)), .O(we_csh_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wcshh (.I0(st_we && (st_idx == GHCI_S_CS_BASE_HI)), .O(we_csh_hi));
`else
	assign we_vsh_lo = st_we && (st_idx == GHCI_S_VS_BASE_HI);
	assign we_vsh_hi = st_we && (st_idx == GHCI_S_VS_BASE_HI);
	assign we_fsh_lo = st_we && (st_idx == GHCI_S_FS_BASE_HI);
	assign we_fsh_hi = st_we && (st_idx == GHCI_S_FS_BASE_HI);
	assign we_csh_lo = st_we && (st_idx == GHCI_S_CS_BASE_HI);
	assign we_csh_hi = st_we && (st_idx == GHCI_S_CS_BASE_HI);
`endif
	wire we_vs_lo, we_vs_hi, we_fs_lo, we_fs_hi, we_cs_lo, we_cs_hi;
	wire we_gx, we_gx_m1, we_gy, we_gy_m1, we_gz, we_gz_m1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wvsl  (.I0(st_we && (st_idx == GHCI_S_VS_BASE)), .O(we_vs_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wvsh  (.I0(st_we && (st_idx == GHCI_S_VS_BASE)), .O(we_vs_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wfsl  (.I0(st_we && (st_idx == GHCI_S_FS_BASE)), .O(we_fs_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wfsh  (.I0(st_we && (st_idx == GHCI_S_FS_BASE)), .O(we_fs_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wcsl  (.I0(st_we && (st_idx == GHCI_S_CS_BASE)), .O(we_cs_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wcsh  (.I0(st_we && (st_idx == GHCI_S_CS_BASE)), .O(we_cs_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wgx   (.I0(st_we && (st_idx == GHCI_S_GRID_X)),  .O(we_gx));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wgxm1 (.I0(st_we && (st_idx == GHCI_S_GRID_X)),  .O(we_gx_m1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wgy   (.I0(st_we && (st_idx == GHCI_S_GRID_Y)),  .O(we_gy));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wgym1 (.I0(st_we && (st_idx == GHCI_S_GRID_Y)),  .O(we_gy_m1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wgz   (.I0(st_we && (st_idx == GHCI_S_GRID_Z)),  .O(we_gz));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wgzm1 (.I0(st_we && (st_idx == GHCI_S_GRID_Z)),  .O(we_gz_m1));
`else
	assign we_vs_lo = st_we && (st_idx == GHCI_S_VS_BASE);
	assign we_vs_hi = st_we && (st_idx == GHCI_S_VS_BASE);
	assign we_fs_lo = st_we && (st_idx == GHCI_S_FS_BASE);
	assign we_fs_hi = st_we && (st_idx == GHCI_S_FS_BASE);
	assign we_cs_lo = st_we && (st_idx == GHCI_S_CS_BASE);
	assign we_cs_hi = st_we && (st_idx == GHCI_S_CS_BASE);
	assign we_gx    = st_we && (st_idx == GHCI_S_GRID_X);
	assign we_gx_m1 = st_we && (st_idx == GHCI_S_GRID_X);
	assign we_gy    = st_we && (st_idx == GHCI_S_GRID_Y);
	assign we_gy_m1 = st_we && (st_idx == GHCI_S_GRID_Y);
	assign we_gz    = st_we && (st_idx == GHCI_S_GRID_Z);
	assign we_gz_m1 = st_we && (st_idx == GHCI_S_GRID_Z);
`endif
	wire we_wg_x, we_wg_y, we_wg_z;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wwgx (.I0(st_we && (st_idx == GHCI_S_WG_SIZE)), .O(we_wg_x));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wwgy (.I0(st_we && (st_idx == GHCI_S_WG_SIZE)), .O(we_wg_y));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wwgz (.I0(st_we && (st_idx == GHCI_S_WG_SIZE)), .O(we_wg_z));
`else
	assign we_wg_x  = st_we && (st_idx == GHCI_S_WG_SIZE);
	assign we_wg_y  = st_we && (st_idx == GHCI_S_WG_SIZE);
	assign we_wg_z  = st_we && (st_idx == GHCI_S_WG_SIZE);
`endif
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			{vs_base, fs_base, cs_base} <= 96'd0;
			{vs_base_hi, fs_base_hi, cs_base_hi} <= 96'd0;
			{wg_x, wg_y, wg_z} <= {8'd1, 8'd1, 8'd1};
			{grid_x, grid_y, grid_z} <= {16'd1, 16'd1, 16'd1};
			{grid_x_m1, grid_y_m1, grid_z_m1} <= {16'd0, 16'd0, 16'd0};
		end else begin
			if (we_vs_lo) vs_base[15:0]  <= st_wdata[15:0];
			if (we_vs_hi) vs_base[31:16] <= st_wdata[31:16];
			if (we_fs_lo) fs_base[15:0]  <= st_wdata[15:0];
			if (we_fs_hi) fs_base[31:16] <= st_wdata[31:16];
			if (we_cs_lo) cs_base[15:0]  <= st_wdata[15:0];
			if (we_cs_hi) cs_base[31:16] <= st_wdata[31:16];
			if (we_vsh_lo) vs_base_hi[15:0]  <= st_wdata[15:0];
			if (we_vsh_hi) vs_base_hi[31:16] <= st_wdata[31:16];
			if (we_fsh_lo) fs_base_hi[15:0]  <= st_wdata[15:0];
			if (we_fsh_hi) fs_base_hi[31:16] <= st_wdata[31:16];
			if (we_csh_lo) cs_base_hi[15:0]  <= st_wdata[15:0];
			if (we_csh_hi) cs_base_hi[31:16] <= st_wdata[31:16];
			if (we_wg_x)  wg_x           <= st_wdata[7:0];
			if (we_wg_y)  wg_y           <= st_wdata[15:8];
			if (we_wg_z)  wg_z           <= st_wdata[23:16];
			if (we_gx)    grid_x    <= st_wdata[15:0];
			if (we_gx_m1) grid_x_m1 <= st_wdata_m1;
			if (we_gy)    grid_y    <= st_wdata[15:0];
			if (we_gy_m1) grid_y_m1 <= st_wdata_m1;
			if (we_gz)    grid_z    <= st_wdata[15:0];
			if (we_gz_m1) grid_z_m1 <= st_wdata_m1;
		end
	end

	/* The warp-info word (ATG_WI_* of include/atg_su_uop.vh). */
	function [159:0] wi;
		input [47:0] wg, nwg;
		input [7:0] lid;
		input [1:0] kind;
		input front;
		input [15:0] seq;
		input [31:0] mask;
		wi = {mask, seq, 5'd0, front, kind, lid, nwg, wg};
	endfunction

	/* Per slot. */
	reg [NWARPS*3-1:0] st;
	(* dont_touch = "true" *) reg [NWARPS-1:0] st_free_r, st_free_r_out, st_free_r_pc, st_free_r_bar;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS-1:0] st_rdy_r, st_rdy_r_pc, st_rdy_r_f0, st_rdy_r_f1;
	reg [NWARPS-1:0] st_rof_r;
	reg [NWARPS*16-1:0] pc;
	reg [NWARPS*GAP_W-1:0] gap;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS-1:0] gap_z_r, gap_z_r_pc, gap_z_r_f0, gap_z_r_f1;
	wire [NWARPS*160-1:0] info;
	reg [NWARPS*4-1:0] tag;	/* workgroup of a compute warp (barriers) */

	/* Compute launch: the next workgroup id, its warps, and whose it is. */
	reg cs_act, cs_is_mesh;
	reg [15:0] id_x, id_y, id_z;
	reg [7:0] rot;	/* linear id % NSU */
	reg [3:0] wg_tag;
	reg [3:0] wk;	/* next warp of the workgroup being launched */
	reg launching;
	(* dont_touch = "true" *) reg launching_vg, launching_st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] launching_fa_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] launching_info_r;
	(* dont_touch = "true" *) reg [WARP_W-1:0] free_slot_r_st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [10*WARP_W-1:0] free_slot_fa_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [10*WARP_W-1:0] free_slot_info_r;
	/* Compute workgroup size pipelined over 7 cycles (u_lxy LAT=3 + 2x8x8 LAT=2 + reg + 16b add + output reg) */
	reg [7:0] wg_z_r1, wg_z_r2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] wg_z_r3_lo, wg_z_r3_hi;
	wire [8:0] wg_x_eff = (wg_x == 8'd0) ? 9'd256 : {1'b0, wg_x};
	wire [8:0] wg_y_eff = (wg_y == 8'd0) ? 9'd256 : {1'b0, wg_y};
	wire [17:0] lanes_xy;
	wire [15:0] lanes_lo_w, lanes_hi_w;
	reg  [15:0] lanes_lo_r, lanes_hi_r;
	wire [15:0] lanes_hi_sum;
	wire        lanes_co_unused;
	wire [23:0] lanes = {lanes_hi_sum, lanes_lo_r[7:0]};
	(* dont_touch = "true" *) reg [23:0] lanes_r;
	(* dont_touch = "true" *) reg [3:0]  lanes_q_b;
	(* dont_touch = "true" *) reg [4:0]  lanes_r_m;
	(* dont_touch = "true" *) reg [4:0]  lanes_r_b;
	am_mul #(.AW(9), .BW(9), .LAT(3)) u_lxy      (.clk(clk), .en(1'b1), .a(wg_x_eff), .b(wg_y_eff), .p(lanes_xy));
	am_mul #(.AW(8), .BW(8), .LAT(2)) u_lanes_lo (.clk(clk), .en(1'b1), .a(lanes_xy[7:0]),  .b(wg_z_r3_lo), .p(lanes_lo_w));
	am_mul #(.AW(8), .BW(8), .LAT(2)) u_lanes_hi (.clk(clk), .en(1'b1), .a(lanes_xy[15:8]), .b(wg_z_r3_hi), .p(lanes_hi_w));
	am_add #(.W(16)) u_lanes_add (.a(lanes_hi_r), .b({8'd0, lanes_lo_r[15:8]}), .ci(1'b0), .s(lanes_hi_sum), .co(lanes_co_unused));

	/* Pure-LUT ceil(lanes_r / 32) clamped to NWARPS (0 CARRY4s, <= 3 LUTs) */
	wire [3:0] q_lanes = lanes_q_b;
	wire       rem_nz  = |lanes_r_b;
	wire       hi_nz   = |lanes_r[23:9];
	wire [3:0] q_p1    = {q_lanes[3] ^ (&q_lanes[2:0]), q_lanes[2] ^ (&q_lanes[1:0]), q_lanes[1] ^ q_lanes[0], ~q_lanes[0]};
	wire [3:0] nw_cand = rem_nz ? q_p1 : q_lanes;
	wire       nw_ovf  = hi_nz || (rem_nz && (&q_lanes)) || ({28'd0, nw_cand} > NWARPS);
	wire [3:0] nw_nxt  = nw_ovf ? NWARPS[3:0] : nw_cand;
	wire [3:0] nw_m1_w = {nw_nxt[3] ^ (~|nw_nxt[2:0]), nw_nxt[2] ^ (~|nw_nxt[1:0]), nw_nxt[1] ^ (~nw_nxt[0]), ~nw_nxt[0]};
	reg [3:0] nw, nw_m1_r;
	reg       nw_nz_r;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wg_z_r1    <= 8'd1;
			wg_z_r2    <= 8'd1;
			wg_z_r3_lo <= 8'd1;
			wg_z_r3_hi <= 8'd1;
			lanes_lo_r <= 16'd0;
			lanes_hi_r <= 16'd0;
			lanes_r    <= 24'd1;
			lanes_q_b  <= 4'd0;
			lanes_r_m  <= 5'd1;
			lanes_r_b  <= 5'd1;
			nw         <= 4'd1;
			nw_m1_r    <= 4'd0;
			nw_nz_r    <= 1'b1;
		end else begin
			wg_z_r1    <= wg_z;
			wg_z_r2    <= wg_z_r1;
			wg_z_r3_lo <= wg_z_r2;
			wg_z_r3_hi <= wg_z_r2;
			lanes_lo_r <= lanes_lo_w;
			lanes_hi_r <= lanes_hi_w;
			lanes_r    <= lanes;
			lanes_q_b  <= lanes[8:5];
			lanes_r_m  <= lanes[4:0];
			lanes_r_b  <= lanes[4:0];
			nw         <= nw_nxt;
			nw_m1_r    <= nw_m1_w;
			nw_nz_r    <= |nw_nxt;
		end
	end
	(* dont_touch = "true" *) reg mine_wg_r;
	wire mine_wg = mine_wg_r;
	wire [7:0] id_x1_lo, id_y1_lo, id_z1_lo;	/* the ids + 1 (8b+8b carry-select) */
	wire [7:0] id_x1_hi1, id_y1_hi1, id_z1_hi1;
	wire ix_lo_co_unused, iy_lo_co_unused, iz_lo_co_unused;
	wire ix_hi_co_unused, iy_hi_co_unused, iz_hi_co_unused;
	am_add #(.W(8)) u_idx1_lo (.a(id_x[7:0]),  .b(8'd0), .ci(1'b1), .s(id_x1_lo),  .co(ix_lo_co_unused));
	am_add #(.W(8)) u_idx1_hi (.a(id_x[15:8]), .b(8'd0), .ci(1'b1), .s(id_x1_hi1), .co(ix_hi_co_unused));
	am_add #(.W(8)) u_idy1_lo (.a(id_y[7:0]),  .b(8'd0), .ci(1'b1), .s(id_y1_lo),  .co(iy_lo_co_unused));
	am_add #(.W(8)) u_idy1_hi (.a(id_y[15:8]), .b(8'd0), .ci(1'b1), .s(id_y1_hi1), .co(iy_hi_co_unused));
	am_add #(.W(8)) u_idz1_lo (.a(id_z[7:0]),  .b(8'd0), .ci(1'b1), .s(id_z1_lo),  .co(iz_lo_co_unused));
	am_add #(.W(8)) u_idz1_hi (.a(id_z[15:8]), .b(8'd0), .ci(1'b1), .s(id_z1_hi1), .co(iz_hi_co_unused));
	wire [15:0] id_x1 = {(&id_x[7:0]) ? id_x1_hi1 : id_x[15:8], id_x1_lo};
	wire [15:0] id_y1 = {(&id_y[7:0]) ? id_y1_hi1 : id_y[15:8], id_y1_lo};
	wire [15:0] id_z1 = {(&id_z[7:0]) ? id_z1_hi1 : id_z[15:8], id_z1_lo};
	wire id_x_last_raw = (id_x == grid_x_m1);
	wire id_x_last, id_x_last_y, id_x_last_z;
	wire id_y_last_raw = (id_y == grid_y_m1);
	wire id_y_last, id_y_last_y, id_y_last_z;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_idxl  (.I0(id_x_last_raw), .O(id_x_last));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_idxly (.I0(id_x_last_raw), .O(id_x_last_y));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_idxlz (.I0(id_x_last_raw), .O(id_x_last_z));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_idyl  (.I0(id_y_last_raw), .O(id_y_last));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_idyly (.I0(id_y_last_raw), .O(id_y_last_y));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_idylz (.I0(id_y_last_raw), .O(id_y_last_z));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign id_x_last = id_x_last_raw;
	assign id_x_last_y = id_x_last_raw;
	assign id_x_last_z = id_x_last_raw;
	assign id_y_last = id_y_last_raw;
	assign id_y_last_y = id_y_last_raw;
	assign id_y_last_z = id_y_last_raw;
`else
	assign id_x_last   = id_x_last_raw;
	assign id_x_last_y = id_x_last_raw;
	assign id_x_last_z = id_x_last_raw;
	assign id_y_last   = id_y_last_raw;
	assign id_y_last_y = id_y_last_raw;
	assign id_y_last_z = id_y_last_raw;
`endif
	(* keep = "true" *) wire id_z_last = (id_z == grid_z_m1);
	wire last_id = id_x_last && id_y_last && id_z_last;

	/* Free slots directly from registered 1-bit flags st_free_r (0 LUTs!). */
	wire [NWARPS-1:0] slot_free = st_free_r_out;
	wire [NWARPS-1:0] slot_free_b = st_free_r_pc;
	wire any_free = |slot_free;
	wire [WARP_W-1:0] free_slot, free_slot_b;
	wire [4:0] n_free;
	wire n_free_ge_nw;
	wire n_free_gt_frag;
	generate
		if (NWARPS == 4) begin : g_nfree4
			assign free_slot   = slot_free[0]   ? 2'd0 : slot_free[1]   ? 2'd1 : slot_free[2]   ? 2'd2 : 2'd3;
			assign free_slot_b = slot_free_b[0] ? 2'd0 : slot_free_b[1] ? 2'd1 : slot_free_b[2] ? 2'd2 : 2'd3;
			assign n_free[0] = ^slot_free;
			assign n_free[1] = (slot_free[0] & slot_free[1]) ^ (slot_free[2] & slot_free[3]) ^
			                   ((slot_free[0] ^ slot_free[1]) & (slot_free[2] ^ slot_free[3]));
			assign n_free[2] = &slot_free;
			assign n_free[4:3] = 2'b00;
			(* keep = "true" *) wire [2:0] nf3 = n_free[2:0];
			assign n_free_ge_nw   = (nf3 >= nw[2:0]);
			assign n_free_gt_frag = ({27'd0, n_free} > FRAG_RESERVE);
		end else begin : g_nfree_gen
			am_popcount #(.W(NWARPS), .OW(5)) u_nf_pop (
				.i_vec(slot_free),
				.o_cnt(n_free)
			);
			if (NWARPS == 8) begin : g_fs8
				wire lo_any = |slot_free[3:0];
				wire [1:0] lo_s = slot_free[0] ? 2'd0 : (slot_free[1] ? 2'd1 : (slot_free[2] ? 2'd2 : 2'd3));
				wire [1:0] hi_s = slot_free[4] ? 2'd0 : (slot_free[5] ? 2'd1 : (slot_free[6] ? 2'd2 : 2'd3));
				assign free_slot = lo_any ? {1'b0, lo_s} : {1'b1, hi_s};
				wire lo_any_b = |slot_free_b[3:0];
				wire [1:0] lo_sb = slot_free_b[0] ? 2'd0 : (slot_free_b[1] ? 2'd1 : (slot_free_b[2] ? 2'd2 : 2'd3));
				wire [1:0] hi_sb = slot_free_b[4] ? 2'd0 : (slot_free_b[5] ? 2'd1 : (slot_free_b[6] ? 2'd2 : 2'd3));
				assign free_slot_b = lo_any_b ? {1'b0, lo_sb} : {1'b1, hi_sb};
			end else begin : g_fs_gen
				reg [WARP_W-1:0] fs_r, fs_rb;
				integer fi;
				always @(*) begin
					fs_r  = {WARP_W{1'b0}};
					fs_rb = {WARP_W{1'b0}};
					for (fi = NWARPS - 1; fi >= 0; fi = fi - 1) begin
						if (slot_free[fi])
							fs_r = fi[WARP_W-1:0];
						if (slot_free_b[fi])
							fs_rb = fi[WARP_W-1:0];
					end
				end
				assign free_slot   = fs_r;
				assign free_slot_b = fs_rb;
			end
			assign n_free_ge_nw   = ({1'b0, n_free} >= {2'b00, nw});
			assign n_free_gt_frag = ({27'd0, n_free} > FRAG_RESERVE);
		end
	endgenerate

	/* Register slot_free-derived allocation triggers (breaks 27-cmos3 slot_free -> popcount -> alloc loop). */
	(* keep = "true", equivalent_register_removal = "no" *) reg [WARP_W-1:0] free_slot_r, free_slot_r_vl, free_slot_r_fl;
	reg any_free_r, n_free_ge_nw_r, n_free_gt_frag_r;
	reg alloc_cool_r;

	/* Post-reset kept 1-hot enable FFs to bound primary input & comb fanout (<= 16) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_post_r0, en_post_r1, en_post_r2, en_post_r3, en_post_r4, en_post_r5, en_post_r6, en_post_r7, en_post_r8, en_post_r9, en_post_cs2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS*4-1:0] en_post_fl, en_post_vl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS*8-1:0] en_post_cs;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			en_post_r0  <= 16'd0;
			en_post_r1  <= 16'd0;
			en_post_r2  <= 16'd0;
			en_post_r3  <= 16'd0;
			en_post_r4  <= 16'd0;
			en_post_r5  <= 16'd0;
			en_post_r6  <= 16'd0;
			en_post_r7  <= 16'd0;
			en_post_r8  <= 16'd0;
			en_post_r9  <= 16'd0;
			en_post_cs  <= {(NWARPS*8){1'b0}};
			en_post_fl  <= {(NWARPS*4){1'b0}};
			en_post_vl  <= {(NWARPS*4){1'b0}};
			en_post_cs2 <= 16'd0;
		end else begin
			en_post_r0  <= 16'hFFFF;
			en_post_r1  <= 16'hFFFF;
			en_post_r2  <= 16'hFFFF;
			en_post_r3  <= 16'hFFFF;
			en_post_r4  <= 16'hFFFF;
			en_post_r5  <= 16'hFFFF;
			en_post_r6  <= 16'hFFFF;
			en_post_r7  <= 16'hFFFF;
			en_post_r8  <= 16'hFFFF;
			en_post_r9  <= 16'hFFFF;
			en_post_cs  <= {(NWARPS*8){1'b1}};
			en_post_fl  <= {(NWARPS*4){1'b1}};
			en_post_vl  <= {(NWARPS*4){1'b1}};
			en_post_cs2 <= 16'hFFFF;
		end
	end

	wire vl_go_w, vl_go_w2, vl_go_k_in, vl_go_i0, vl_go_i1, vl_go_m_in;
	wire fl_go_w, fl_go_w2, fl_go_w3, fl_go_w4, fl_go_k_in, fl_go_i0, fl_go_i1, fl_go_hi_in, fl_go_m0, fl_go_m1;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vgw  (.I0(vl_go), .O(vl_go_w));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vgw2 (.I0(vl_go), .O(vl_go_w2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vgk  (.I0(vl_go), .O(vl_go_k_in));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vgi0 (.I0(vl_go), .O(vl_go_i0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vgi1 (.I0(vl_go), .O(vl_go_i1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vgm  (.I0(vl_go), .O(vl_go_m_in));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fgw  (.I0(fl_go), .O(fl_go_w));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fgw2 (.I0(fl_go), .O(fl_go_w2));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fgw3 (.I0(fl_go), .O(fl_go_w3));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fgw4 (.I0(fl_go), .O(fl_go_w4));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fgk  (.I0(fl_go), .O(fl_go_k_in));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fgi0 (.I0(fl_go), .O(fl_go_i0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fgi1 (.I0(fl_go), .O(fl_go_i1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fghi (.I0(fl_go), .O(fl_go_hi_in));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fgm0 (.I0(fl_go), .O(fl_go_m0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fgm1 (.I0(fl_go), .O(fl_go_m1));
`else
	assign vl_go_w = vl_go;
	assign vl_go_w2 = vl_go;
	assign vl_go_k_in = vl_go;
	assign vl_go_i0 = vl_go;
	assign vl_go_i1 = vl_go;
	assign vl_go_m_in = vl_go;
	assign fl_go_w = fl_go;
	assign fl_go_w2 = fl_go;
	assign fl_go_w3 = fl_go;
	assign fl_go_w4 = fl_go;
	assign fl_go_k_in = fl_go;
	assign fl_go_i0 = fl_go;
	assign fl_go_i1 = fl_go;
	assign fl_go_hi_in = fl_go;
	assign fl_go_m0 = fl_go;
	assign fl_go_m1 = fl_go;
`endif
	wire [1:0] vl_go_k;
	wire [1:0] fl_go_k;
	wire [1:0] fl_go_fa;
	wire [3:0] vl_go_info;
	wire [3:0] fl_go_hi;
	wire [9:0] vl_go_we, fl_go_we;
	genvar gwev;
	generate
		for (gwev = 0; gwev < 5; gwev = gwev + 1) begin : g_go_we_fan
			wire vgw = ((gwev < 3) ? vl_go_w : vl_go_w2) && en_post_r8[gwev];
			wire fg_src_a = (gwev < 3) ? fl_go_w : (gwev == 3) ? fl_go_w2 : fl_go_w3;
			wire fg_src_b = (gwev < 3) ? fl_go_w : (gwev == 3) ? fl_go_w2 : fl_go_w4;
			wire fgw_a = fg_src_a && en_post_r9[gwev];
			wire fgw_b = fg_src_b && en_post_r9[8 + gwev];
			assign vl_go_we[gwev*2]     = vgw;
			assign vl_go_we[gwev*2 + 1] = vgw;
			assign fl_go_we[gwev*2]     = fgw_a;
			assign fl_go_we[gwev*2 + 1] = fgw_b;
		end
	endgenerate
	wire [4:0] vl_go_m, fl_go_m;
	genvar gvk;
	generate
		for (gvk = 0; gvk < 2; gvk = gvk + 1) begin : g_go_fan
			assign vl_go_k[gvk] = vl_go_k_in && en_post_r0[gvk];
		end
		for (gvk = 0; gvk < 2; gvk = gvk + 1) begin : g_fl_fan
			assign fl_go_k[gvk]  = fl_go_k_in && en_post_r1[gvk];
			assign fl_go_fa[gvk] = ((gvk == 0) ? fl_go_i0 : fl_go_i1) && en_post_r1[2 + gvk];
		end
		for (gvk = 0; gvk < 2; gvk = gvk + 1) begin : g_go_info_fan
			assign vl_go_info[gvk] = ((gvk == 0) ? vl_go_i0 : vl_go_i1) && en_post_r3[gvk];
		end
		assign vl_go_info[3:2] = 2'd0;
		for (gvk = 0; gvk < 4; gvk = gvk + 1) begin : g_fl_hi_fan
			assign fl_go_hi[gvk] = fl_go_hi_in && en_post_r4[gvk];
		end
		for (gvk = 0; gvk < 5; gvk = gvk + 1) begin : g_mask_go_fan
			assign vl_go_m[gvk] = vl_go_m_in && en_post_r3[8 + gvk];
			assign fl_go_m[gvk] = ((gvk < 3) ? fl_go_m0 : fl_go_m1) && en_post_r1[8 + gvk];
		end
	endgenerate
	wire [9:0] vl_go_info_10 = {
		vl_go_info[1], vl_go_info[1], vl_go_info[1], vl_go_info[1], vl_go_info[1],
		vl_go_info[0], vl_go_info[0], vl_go_info[0], vl_go_info[0], vl_go_info[0]
	};
	wire [9:0] fl_go_info = {
		fl_go_fa[1], fl_go_fa[1], fl_go_fa[1], fl_go_fa[1], fl_go_fa[1],
		fl_go_fa[0], fl_go_fa[0], fl_go_fa[0], fl_go_fa[0], fl_go_fa[0]
	};
	wire vl_go_l   = vl_go_k[0];
	wire fl_go_l   = fl_go_k[0];
	wire vl_go_st  = vl_go_k[1];
	wire fl_go_st  = fl_go_k[1];
	wire vl_go_ctl = vl_go_k[1];
	wire fl_go_ctl = fl_go_k[1];

	/* Grants (one outstanding per source); compute launches hold them off (<= 3 LUTs from FFs). */
	reg vl_wait, fl_wait;
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] vl_wait_fa, fl_wait_fa;
	reg vl_gnt_r, fl_gnt_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [WARP_W-1:0] vl_s, fl_s;
	(* keep = "true", equivalent_register_removal = "no" *) reg [10*WARP_W-1:0] vl_s_info, fl_s_info;
	(* keep = "true" *) wire cs_try  = cs_act && !launching && mine_wg && !alloc_cool_r && n_free_ge_nw_r;
	wire cs_try_b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cstryb (.I0(cs_try), .O(cs_try_b));
`else
	assign cs_try_b = cs_try;
`endif
	(* keep = "true" *) wire cs_skip_raw = cs_act && !launching && !mine_wg;
	wire cs_skip, cs_skip_ctl;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cssk0 (.I0(cs_skip_raw), .O(cs_skip));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cssk1 (.I0(cs_skip_raw), .O(cs_skip_ctl));
`else
	assign cs_skip     = cs_skip_raw;
	assign cs_skip_ctl = cs_skip_raw;
`endif
	wire cs_busy_blk = cs_act && mine_wg && !alloc_cool_r && n_free_ge_nw_r;
	wire fl_req_a, fl_req_b, fl_req_c, vl_req_a, vl_req_b, cs_kick_a, cs_kick_b;
	wire cs_kick_ctl, cs_kick_idx, cs_kick_idy, cs_kick_idz;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_flra (.I0(fl_req), .O(fl_req_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_flrb (.I0(fl_req), .O(fl_req_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_flrc (.I0(fl_req), .O(fl_req_c));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vlra (.I0(vl_req), .O(vl_req_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vlrb (.I0(vl_req), .O(vl_req_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cska (.I0(cs_kick), .O(cs_kick_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cskb (.I0(cs_kick), .O(cs_kick_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cskctl (.I0(cs_kick_a && !cs_act), .O(cs_kick_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cskidx (.I0(cs_kick_a && !cs_act), .O(cs_kick_idx));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cskidy (.I0(cs_kick_a && !cs_act), .O(cs_kick_idy));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cskidz (.I0(cs_kick_a && !cs_act), .O(cs_kick_idz));
`else
	assign fl_req_a = fl_req;
	assign fl_req_b = fl_req;
	assign fl_req_c = fl_req;
	assign vl_req_a = vl_req;
	assign vl_req_b = vl_req;
	assign cs_kick_a = cs_kick;
	assign cs_kick_b = cs_kick;
	assign cs_kick_ctl = cs_kick_a && !cs_act;
	assign cs_kick_idx = cs_kick_a && !cs_act;
	assign cs_kick_idy = cs_kick_a && !cs_act;
	assign cs_kick_idz = cs_kick_a && !cs_act;
`endif
	wire fl_req_can = (HAS_GFX != 0) && fl_req_a && !fl_wait && !alloc_cool_r && any_free_r;
	wire vl_req_can = (HAS_GFX != 0) && vl_req && !vl_wait && (SHARED_PT != 0 ? 1'b1 : pt_ok) && !alloc_cool_r && n_free_gt_frag_r;
	wire fl_g = fl_req_can && !launching_vg && !cs_busy_blk;
	wire vl_g = vl_req_can && !fl_req_can && !launching_vg && !cs_busy_blk;

	/* Replicated control flags for 10 g_faddr / g_info_w slices (<= 16 sinks per FF/gate) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] any_free_fa, alloc_cool_fa, cs_act_fa, mine_wg_fa, launching_vg_fa, pt_ok_fa_unused;
	(* keep = "true", equivalent_register_removal = "no" *) reg [9:0] n_free_ge_nw_fa, n_free_gt_frag_fa;
	wire [9:0] fl_g_fa, vl_g_fa, any_fl_vl_fa, cs_launch_fa, cs_try_fa, cs_skip_fa, alloc_cool_fa_nxt;
	genvar gfa_r;
	generate
		for (gfa_r = 0; gfa_r < 10; gfa_r = gfa_r + 1) begin : g_fa_ctl
			wire cs_b_f  = cs_act_fa[gfa_r] && mine_wg_fa[gfa_r] && !alloc_cool_fa[gfa_r] && n_free_ge_nw_fa[gfa_r];
			wire fl_r_f  = (HAS_GFX != 0) && ((gfa_r < 5) ? fl_req_b : fl_req_c) && !fl_wait_fa[gfa_r] && !alloc_cool_fa[gfa_r] && any_free_fa[gfa_r];
			wire vl_r_f  = (HAS_GFX != 0) && ((gfa_r < 5) ? vl_req_a : vl_req_b) && !vl_wait_fa[gfa_r] && (SHARED_PT != 0 ? 1'b1 : pt_ok_fa_unused[gfa_r]) && !alloc_cool_fa[gfa_r] && n_free_gt_frag_fa[gfa_r];
			assign fl_g_fa[gfa_r]      = fl_r_f && !launching_vg_fa[gfa_r] && !cs_b_f;
			assign vl_g_fa[gfa_r]      = vl_r_f && !fl_r_f && !launching_vg_fa[gfa_r] && !cs_b_f;
			assign any_fl_vl_fa[gfa_r] = (fl_r_f || vl_r_f) && !launching_vg_fa[gfa_r] && !cs_b_f;
			assign cs_launch_fa[gfa_r] = launching_fa_r[gfa_r] && !vl_go_info_10[gfa_r] && !fl_go_info[gfa_r] && !alloc_cool_fa[gfa_r] && any_free_fa[gfa_r];
			assign cs_try_fa[gfa_r]    = cs_act_fa[gfa_r] && !launching_fa_r[gfa_r] && mine_wg_fa[gfa_r] && !alloc_cool_fa[gfa_r] && n_free_ge_nw_fa[gfa_r];
			assign cs_skip_fa[gfa_r]   = cs_act_fa[gfa_r] && !launching_fa_r[gfa_r] && !mine_wg_fa[gfa_r];
			assign alloc_cool_fa_nxt[gfa_r] = cs_launch_fa[gfa_r] || fl_g_fa[gfa_r] || vl_g_fa[gfa_r];
		end
	endgenerate
	assign fl_gnt = fl_gnt_r;
	assign vl_gnt = vl_gnt_r;
	assign fl_slot = fl_s;
	assign vl_slot = vl_s;

	reg vl_avail_r, fl_avail_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			vl_avail_r <= 1'b0;
			fl_avail_r <= 1'b0;
		end else begin
			vl_avail_r <= (HAS_GFX != 0) && !vl_wait && (SHARED_PT != 0 ? 1'b1 : pt_ok) &&
				!alloc_cool_r && n_free_gt_frag_r && !vl_g && !launching_vg && !cs_try;
			fl_avail_r <= (HAS_GFX != 0) && !fl_wait && !alloc_cool_r && any_free_r && !fl_g && !launching_vg && !cs_try;
		end
	end
	assign vl_avail = vl_avail_r;
	assign fl_avail = fl_avail_r;

	/* Initial EXEC: vertex/fragment go, else the next compute warp (0 CARRY4s, fanout <= 16). */
	reg [31:0] lmask;	/* (1 << lanes_r[4:0]) - 1 */
	integer li;
	always @(*) begin
		for (li = 0; li < 8; li = li + 1)
			lmask[li] = li < {27'd0, lanes_r[4:0]};
		for (li = 8; li < 16; li = li + 1)
			lmask[li] = li < {27'd0, lanes_r_m};
		for (li = 16; li < 32; li = li + 1)
			lmask[li] = li < {27'd0, lanes_r_b};
	end
	wire wl_ge32_raw = hi_nz || (q_lanes > wk);
	(* keep = "true" *) wire wl_ge32_b0 = wl_ge32_raw && en_post_r1[4];
	(* keep = "true" *) wire wl_ge32_b1 = wl_ge32_raw && en_post_r1[5];
	(* keep = "true" *) wire wl_ge32_b2 = wl_ge32_raw && en_post_r1[6];
	(* keep = "true" *) wire wl_ge32_b3 = wl_ge32_raw && en_post_r1[7];
	wire [31:0] cmask = {
		wl_ge32_b3 ? 8'hFF : lmask[31:24],
		wl_ge32_b2 ? 8'hFF : lmask[23:16],
		wl_ge32_b1 ? 8'hFF : lmask[15:8],
		wl_ge32_b0 ? 8'hFF : lmask[7:0]
	};
	wire vl_go_l_unused_check = 1'b0;
	wire [4:0] fl_only_m;
	wire [4:0] use_cm_m;
	genvar gim;
	generate
		for (gim = 0; gim < 5; gim = gim + 1) begin : g_init_chk
			localparam integer IM_LO = (gim == 0) ? 0 : (gim == 1) ? 7 : (gim == 2) ? 14 : (gim == 3) ? 20 : 26;
			localparam integer IM_W  = (gim < 2) ? 7 : 6;
			assign fl_only_m[gim] = fl_go_m[gim] && !vl_go_m[gim];
			assign use_cm_m[gim]  = !vl_go_m[gim] && !fl_go_m[gim];
			assign init_mask[IM_LO +: IM_W] =
				({IM_W{vl_go_m[gim]}}   & vl_mask[IM_LO +: IM_W]) |
				({IM_W{fl_only_m[gim]}} & fl_mask[IM_LO +: IM_W]) |
				({IM_W{use_cm_m[gim]}}  & cmask[IM_LO +: IM_W]);
		end
	endgenerate
	wire cs_launch     = launching_st && !vl_go_l && !fl_go_l && !alloc_cool_r && any_free_r;
	wire cs_launch_st  = launching_st && !vl_go_l && !fl_go_l && !alloc_cool_r && any_free_r && en_post_r4[8];
	wire cs_launch_ctl, cs_launch_wka, cs_launch_wkb, cs_launch_wkc;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cslctl (.I0(cs_launch), .O(cs_launch_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cslwka (.I0(cs_launch), .O(cs_launch_wka));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cslwkb (.I0(cs_launch), .O(cs_launch_wkb));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cslwkc (.I0(cs_launch), .O(cs_launch_wkc));
`else
	assign cs_launch_ctl = launching_st && !vl_go_l && !fl_go_l && !alloc_cool_r && any_free_r && en_post_r4[9];
	assign cs_launch_wka = launching_st && !vl_go_l && !fl_go_l && !alloc_cool_r && any_free_r && en_post_r6[10];
	assign cs_launch_wkb = launching_st && !vl_go_l && !fl_go_l && !alloc_cool_r && any_free_r && en_post_r6[11];
	assign cs_launch_wkc = launching_st && !vl_go_l && !fl_go_l && !alloc_cool_r && any_free_r && en_post_r6[12];
`endif
	wire [9:0] cs_launch_info;
	genvar gci;
	generate
		for (gci = 0; gci < 10; gci = gci + 1) begin : g_csl_info
			assign cs_launch_info[gci] = launching_info_r[gci] && !vl_go_info_10[gci] && !fl_go_info[gci] && !alloc_cool_fa[gci] && any_free_fa[gci];
		end
	endgenerate
	assign init_valid = vl_go_l || fl_go_l || cs_launch_ctl;
	assign init_warp = vl_go_l ? vl_s : fl_go_l ? fl_s : free_slot_r_st;

	wire any_free_nxt = any_free;
	wire n_free_ge_nw_nxt = n_free_ge_nw;
	wire n_free_gt_frag_nxt = n_free_gt_frag;
	wire alloc_cool_nxt = cs_launch_ctl || fl_g || vl_g;
	integer kfa;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			free_slot_r       <= {WARP_W{1'b0}};
			free_slot_r_vl    <= {WARP_W{1'b0}};
			free_slot_r_fl    <= {WARP_W{1'b0}};
			free_slot_r_st    <= {WARP_W{1'b0}};
			free_slot_fa_r    <= {(10*WARP_W){1'b0}};
			free_slot_info_r  <= {(10*WARP_W){1'b0}};
			any_free_r        <= 1'b1;
			n_free_ge_nw_r    <= 1'b1;
			n_free_gt_frag_r  <= (NWARPS > FRAG_RESERVE);
			alloc_cool_r      <= 1'b0;
			any_free_fa       <= 10'h3FF;
			alloc_cool_fa     <= 10'd0;
			pt_ok_fa_unused   <= 10'h3FF;
			n_free_ge_nw_fa   <= 10'h3FF;
			n_free_gt_frag_fa <= {(10){(NWARPS > FRAG_RESERVE)}};
		end else begin
			free_slot_r      <= free_slot;
			free_slot_r_vl   <= free_slot;
			free_slot_r_fl   <= free_slot;
			free_slot_r_st   <= free_slot;
			any_free_r       <= any_free_nxt;
			n_free_ge_nw_r   <= n_free_ge_nw_nxt;
			n_free_gt_frag_r <= n_free_gt_frag_nxt;
			alloc_cool_r     <= alloc_cool_nxt;
			for (kfa = 0; kfa < 10; kfa = kfa + 1) begin
				free_slot_fa_r[kfa*WARP_W +: WARP_W]   <= (kfa < 5) ? free_slot : free_slot_b;
				free_slot_info_r[kfa*WARP_W +: WARP_W] <= (kfa < 5) ? free_slot : free_slot_b;
				any_free_fa[kfa]       <= any_free_nxt;
				n_free_ge_nw_fa[kfa]   <= n_free_ge_nw_nxt;
				n_free_gt_frag_fa[kfa] <= n_free_gt_frag_nxt;
				alloc_cool_fa[kfa]     <= alloc_cool_fa_nxt[kfa];
				pt_ok_fa_unused[kfa]   <= pt_ok;
			end
		end
	end

	/* Candidates: slots that are READY, out of gap, clean f_addr, and warp_ready from scoreboard */
	wire [NWARPS-1:0] w_faddr_dirty;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS-1:0] w_faddr_clean_r, w_faddr_clean_pc, w_faddr_clean_f0, w_faddr_clean_f1;
	wire [NWARPS-1:0] slot_rdy_nogap = st_rdy_r & gap_z_r;
	wire [NWARPS-1:0] cand    = st_rdy_r    & gap_z_r    & warp_ready & w_faddr_clean_r;
	wire [NWARPS-1:0] cand_pc = st_rdy_r_pc & gap_z_r_pc & warp_ready & w_faddr_clean_pc;
	wire [NWARPS-1:0] cand_f0 = st_rdy_r_f0 & gap_z_r_f0 & warp_ready & w_faddr_clean_f0;
	wire [NWARPS-1:0] cand_f1 = st_rdy_r_f1 & gap_z_r_f1 & warp_ready & w_faddr_clean_f1;
	genvar gc;

	/* Registered pairwise relative ages for GTO Oldest policy (0 CARRY4s, 0 Pre-LUTs!) */
	reg cmp01_r, cmp02_r, cmp03_r, cmp12_r, cmp13_r, cmp23_r;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			{cmp01_r, cmp02_r, cmp03_r, cmp12_r, cmp13_r, cmp23_r} <= 6'd0;
		end else begin
			if (!cand[1])      cmp01_r <= 1'b0;
			else if (!cand[0]) cmp01_r <= 1'b1;
			if (!cand[2])      cmp02_r <= 1'b0;
			else if (!cand[0]) cmp02_r <= 1'b1;
			if (!cand[3])      cmp03_r <= 1'b0;
			else if (!cand[0]) cmp03_r <= 1'b1;
			if (!cand[2])      cmp12_r <= 1'b0;
			else if (!cand[1]) cmp12_r <= 1'b1;
			if (!cand[3])      cmp13_r <= 1'b0;
			else if (!cand[1]) cmp13_r <= 1'b1;
			if (!cand[3])      cmp23_r <= 1'b0;
			else if (!cand[2]) cmp23_r <= 1'b1;
		end
	end

	/* Selection: GTO (Greedy-Then-Oldest, <= 12 cmos3) or Round-Robin, replicated per output slice */
	reg [WARP_W-1:0] rr;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS-1:0] rr_ge_r, rr_ge_pc, rr_ge_f0, rr_ge_f1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [WARP_W-1:0] last_warp, last_warp_pc, last_warp_f0, last_warp_f1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS-1:0] last_warp_oh, last_warp_oh_pc, last_warp_oh_f0, last_warp_oh_f1;
	(* keep = "true", equivalent_register_removal = "no" *) reg active_valid, active_valid_pc, active_valid_f0, active_valid_f1;
	(* keep = "true", equivalent_register_removal = "no" *) reg hold_v, hold_v_pc, hold_v_f0, hold_v_f1;
	(* keep = "true", equivalent_register_removal = "no" *) reg hold_v_pc_b, hold_v_pc_c0, hold_v_pc_c1, hold_v_pc_c2, hold_v_pc_c3, hold_v_pc_d, hold_v_pc_e, hold_v_f0_b, hold_v_f1_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [WARP_W-1:0] hold_w, hold_w_pc, hold_w_f0, hold_w_f1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS-1:0] hold_oh, hold_oh_pc, hold_oh_f0, hold_oh_f1;

	wire [NWARPS-1:0] slot_rdy_or_fetch = st_rof_r;
	wire [WARP_W-1:0] fsel;
	wire [NWARPS-1:0] fsel_oh;
	wire [WARP_W-1:0] fix_mux_pc_un, cand_sel_pc_un;
	wire [NWARPS-1:0] fix_mux_pc, fix_mux_fa0, fix_mux_fa1;
	wire [NWARPS-1:0] cand_sel_pc, cand_sel_fa0, cand_sel_fa1;
	wire              ufm_pc_lo, ufm_pc_hi, ufm_fa0_lo, ufm_fa0_hi, ufm_fa1_lo, ufm_fa1_hi;
	wire              fsel_v;

	wire [4*NWARPS-1:0] cand_arr    = {cand_f1, cand_f0, cand_pc, cand};
	wire [4*NWARPS-1:0] rr_ge_arr   = {rr_ge_f1, rr_ge_f0, rr_ge_pc, rr_ge_r};
	wire [4*WARP_W-1:0] lw_arr      = {last_warp_f1, last_warp_f0, last_warp_pc, last_warp};
	wire [4*NWARPS-1:0] lwoh_arr    = {last_warp_oh_f1, last_warp_oh_f0, last_warp_oh_pc, last_warp_oh};
	wire [3:0]          av_arr      = {active_valid_f1, active_valid_f0, active_valid_pc, active_valid};
	wire [3:0]          hv_arr      = {hold_v_f1, hold_v_f0, hold_v_pc, hold_v};
	wire [3:0]          hv_arr_b    = {hold_v_f1, hold_v_f0, hold_v_pc_c0, hold_v};
	wire [3:0]          hv_arr_c1   = {hold_v_f1, hold_v_f0, hold_v_pc_c1, hold_v};
	wire [3:0]          hv_arr_c2   = {hold_v_f1, hold_v_f0, hold_v_pc_c2, hold_v};
	wire [3:0]          hv_arr_c3   = {hold_v_f1, hold_v_f0, hold_v_pc_c3, hold_v};
	wire [3:0]          hv_arr_d    = {hold_v_f1, hold_v_f0, hold_v_pc_d, hold_v};
	wire [3:0]          hv_arr_e    = {hold_v_f1, hold_v_f0, hold_v_pc_e, hold_v};
	wire [4*WARP_W-1:0] hw_arr      = {hold_w_f1, hold_w_f0, hold_w_pc, hold_w};
	wire [4*NWARPS-1:0] hoh_arr     = {hold_oh_f1, hold_oh_f0, hold_oh_pc, hold_oh};
	wire [4*NWARPS-1:0] fix_mux_arr;
	wire [4*NWARPS-1:0] cand_sel_arr;
	wire [3:0]          ufm_lo_arr, ufm_hi_arr;
	wire [4*WARP_W-1:0] fsel_arr;
	wire [4*NWARPS-1:0] fsel_oh_arr;
	wire [3:0]          fsel_v_arr;

	genvar gsel;
	generate
		for (gsel = 0; gsel < 4; gsel = gsel + 1) begin : g_sel_slice
			wire [NWARPS-1:0] sc = cand_arr[gsel*NWARPS +: NWARPS];
			wire [NWARPS-1:0] sr = rr_ge_arr[gsel*NWARPS +: NWARPS];
			wire [WARP_W-1:0] slw = lw_arr[gsel*WARP_W +: WARP_W];
			wire [NWARPS-1:0] slwoh = lwoh_arr[gsel*NWARPS +: NWARPS];
			wire              sav = av_arr[gsel];
			wire              shv = hv_arr[gsel];
			wire              shv_b = hv_arr_b[gsel];
			wire              shv_c1 = hv_arr_c1[gsel];
			wire              shv_c2 = hv_arr_c2[gsel];
			wire              shv_c3 = hv_arr_c3[gsel];
			wire              shv_d = hv_arr_d[gsel];
			wire              shv_e = hv_arr_e[gsel];
			wire [WARP_W-1:0] shw = hw_arr[gsel*WARP_W +: WARP_W];
			wire [NWARPS-1:0] shoh = hoh_arr[gsel*NWARPS +: NWARPS];
			wire s_active_live = sav && |(slwoh & sc);
			wire s_use_fixed   = shv || s_active_live;
			wire s_uf_sel      = s_use_fixed && en_post_r6[10 + gsel];
			wire s_uf_oh       = s_use_fixed && en_post_r7[gsel];
			wire s_uf_lo       = s_use_fixed && en_post_r7[4 + gsel];
			wire s_uf_hi       = s_use_fixed && en_post_r7[8 + gsel];

			if (GTO != 0 && NWARPS == 4) begin : g_sel_gto4
				wire w0_ok03 = sc[0] && !(sc[3] && cmp03_r);
				wire w0_ok12 = !(sc[1] && cmp01_r) && !(sc[2] && cmp02_r);
				wire w1_ok13 = sc[1] && !(sc[3] && cmp13_r);
				wire w1_ok02 = !(sc[0] && !cmp01_r) && !(sc[2] && cmp12_r);
				wire w2_ok23 = sc[2] && !(sc[3] && cmp23_r);
				wire w2_ok01 = !(sc[0] && !cmp02_r) && !(sc[1] && !cmp12_r);
				wire w3_ok03 = sc[3] && !(sc[0] && !cmp03_r);
				wire w3_ok12 = !(sc[1] && !cmp13_r) && !(sc[2] && !cmp23_r);
				wire w0_win  = w0_ok03 && w0_ok12;
				wire w1_win  = w1_ok13 && w1_ok02;
				wire w2_win  = w2_ok23 && w2_ok01;
				wire w3_win  = w3_ok03 && w3_ok12;
				wire [3:0] fix_oh  = {(shv_c3 ? shoh[3] : slwoh[3]), (shv_c2 ? shoh[2] : slwoh[2]), (shv_c1 ? shoh[1] : slwoh[1]), (shv_b ? shoh[0] : slwoh[0])};
				wire [WARP_W-1:0] fixed_w = shv_d ? shw : slw;
				wire [3:0] gto_oh  = {w3_win, w2_win, w1_win, w0_win};
				assign fsel_arr[gsel*WARP_W +: WARP_W] = (gsel == 0) ? (s_uf_sel ? fixed_w : {(!w0_win && !w1_win), (!w0_win && !w2_win)}) : {WARP_W{1'b0}};
				assign fsel_v_arr[gsel]                 = shv_e || (|sc);
				assign fix_mux_arr[gsel*NWARPS +: NWARPS]  = (gsel == 0) ? {NWARPS{1'b0}} : fix_oh;
				assign cand_sel_arr[gsel*NWARPS +: NWARPS] = (gsel == 0) ? {NWARPS{1'b0}} : gto_oh;
				assign ufm_lo_arr[gsel]                    = s_uf_lo;
				assign ufm_hi_arr[gsel]                    = s_uf_hi;
				assign fsel_oh_arr[gsel*NWARPS +: NWARPS]  = (gsel == 0) ? (s_uf_oh ? fix_oh : gto_oh) : {NWARPS{1'b0}};
			end else begin : g_sel_rr
				wire [NWARPS-1:0] cand_hi = sc & sr;
				wire [NWARPS-1:0] win_lo_1h, win_hi_1h;
				assign win_lo_1h[0] = sc[0];
				assign win_hi_1h[0] = cand_hi[0];
				genvar grr, gpb;
				for (grr = 1; grr < NWARPS; grr = grr + 1) begin : g_pe
					assign win_lo_1h[grr] = sc[grr]      && !(|sc[grr-1:0]);
					assign win_hi_1h[grr] = cand_hi[grr] && !(|cand_hi[grr-1:0]);
				end
				wire [NWARPS-1:0] win_rr_1h = (|cand_hi) ? win_hi_1h : win_lo_1h;
				wire [NWARPS-1:0] s_foh     = (gsel == 0) ? ((shv && en_post_r7[0]) ? shoh : win_rr_1h) : {NWARPS{1'b0}};
				assign fix_mux_arr[gsel*NWARPS +: NWARPS]  = (gsel == 0) ? {NWARPS{1'b0}} : shoh;
				assign cand_sel_arr[gsel*NWARPS +: NWARPS] = (gsel == 0) ? {NWARPS{1'b0}} : win_rr_1h;
				assign ufm_lo_arr[gsel]                    = shv && en_post_r7[4 + gsel];
				assign ufm_hi_arr[gsel]                    = shv && en_post_r7[8 + gsel];
				assign fsel_oh_arr[gsel*NWARPS +: NWARPS]  = s_foh;
				for (gpb = 0; gpb < WARP_W; gpb = gpb + 1) begin : g_bin
					if (gsel == 0) begin : g_bin0
						wire [NWARPS-1:0] bmask;
						for (grr = 0; grr < NWARPS; grr = grr + 1) begin : g_bm
							assign bmask[grr] = s_foh[grr] && grr[gpb];
						end
						assign fsel_arr[gsel*WARP_W + gpb] = |bmask;
					end else begin : g_binz
						assign fsel_arr[gsel*WARP_W + gpb] = 1'b0;
					end
				end
				assign fsel_v_arr[gsel] = shv || (|sc);
			end
		end
	endgenerate
	assign fsel         = fsel_arr[0 +: WARP_W];
	assign fsel_oh      = fsel_oh_arr[0 +: NWARPS];
	assign fsel_v       = fsel_v_arr[0];
	assign fix_mux_pc   = fix_mux_arr[1*NWARPS +: NWARPS];
	assign fix_mux_fa0  = fix_mux_arr[2*NWARPS +: NWARPS];
	assign fix_mux_fa1  = fix_mux_arr[3*NWARPS +: NWARPS];
	assign cand_sel_pc  = cand_sel_arr[1*NWARPS +: NWARPS];
	assign cand_sel_fa0 = cand_sel_arr[2*NWARPS +: NWARPS];
	assign cand_sel_fa1 = cand_sel_arr[3*NWARPS +: NWARPS];
	assign ufm_pc_lo    = ufm_lo_arr[1];
	assign ufm_pc_hi    = ufm_hi_arr[1];
	assign ufm_fa0_lo   = ufm_lo_arr[2];
	assign ufm_fa0_hi   = ufm_hi_arr[2];
	assign ufm_fa1_lo   = ufm_lo_arr[3];
	assign ufm_fa1_hi   = ufm_hi_arr[3];
	wire unused_sel_ctl = &{1'b0, fix_mux_arr[0 +: NWARPS], cand_sel_arr[0 +: NWARPS], ufm_lo_arr[0], ufm_hi_arr[0],
		fsel_arr[WARP_W +: 3*WARP_W], fsel_oh_arr[NWARPS +: 3*NWARPS], fsel_v_arr[3:1]};
	wire [NWARPS-1:0] next_rr_ge;
	assign next_rr_ge[0] = fsel_oh[NWARPS - 1];
	generate
		genvar gnge;
		for (gnge = 1; gnge < NWARPS; gnge = gnge + 1) begin : g_nrr_ge
			assign next_rr_ge[gnge] = fsel_oh[NWARPS - 1] || (|fsel_oh[gnge-1:0]);
		end
	endgenerate
	wire [159:0] q_info_out;
	reg [14:0] prim_id_slot [0:NWARPS-1];
	wire [WARP_W-1:0] q_warp_ext0, q_warp_ext1;
`ifdef SYNTH_KINTEX7
	genvar gqwex;
	generate
		for (gqwex = 0; gqwex < WARP_W; gqwex = gqwex + 1) begin : g_qwe_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qwe0 (.I0(q_warp[gqwex]), .O(q_warp_ext0[gqwex]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qwe1 (.I0(q_warp[gqwex]), .O(q_warp_ext1[gqwex]));
		end
	endgenerate
`else
	assign q_warp_ext0 = q_warp;
	assign q_warp_ext1 = q_warp;
`endif
	wire [14:0] prim_id_q = prim_id_slot[q_warp_ext0];
	assign q_ext = {1'b0, prim_id_q[14:8], prim_id_slot[q_warp_ext1][7:0], wg_y, wg_x};
	genvar gqi;
	generate
		for (gqi = 0; gqi < 14; gqi = gqi + 1) begin : g_qinfo_sl
			localparam integer QB0 = gqi * 12;
			localparam integer QBW = (QB0 + 12 <= 160) ? 12 : (160 - QB0);
			wire [WARP_W-1:0] q_warp_in = USE_QW_REP ? q_warp_rep[((gqi * 4) / 14) * WARP_W +: WARP_W] : q_warp;
			wire [WARP_W-1:0] q_warp_sl = q_warp_in & {WARP_W{en_post_r2[gqi]}};
			wire [NWARPS*QBW-1:0] q_i_m;
			genvar gy;
			for (gy = 0; gy < NWARPS; gy = gy + 1) begin : g_qi_m
				assign q_i_m[gy*QBW +: QBW] = (q_warp_sl == gy[WARP_W-1:0]) ? info[gy*160 + QB0 +: QBW] : {QBW{1'b0}};
			end
			reg [QBW-1:0] q_i_sl;
			integer y;
			always @(*) begin
				q_i_sl = {QBW{1'b0}};
				for (y = 0; y < NWARPS; y = y + 1)
					q_i_sl = q_i_sl | q_i_m[y*QBW +: QBW];
			end
			assign q_info_out[QB0 +: QBW] = q_i_sl;
		end
	endgenerate
	assign q_info[103:0] = q_info_out[103:0];
	assign q_info[159:106] = q_info_out[159:106];
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qik0 (.I0(q_info_out[104]), .O(q_info[104]));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qik1 (.I0(q_info_out[105]), .O(q_info[105]));
`else
	assign q_info[105:104] = q_info_out[105:104];
`endif

	/* Precompute and register fetch address per warp independently from selection tournament */
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS-1:0] st_fetch_fa_r, st_wc_fa_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [NWARPS-1:0] st_fetch_pc_r, st_wc_pc_r;
	wire [5:0] wc_v_fa_sl;
	wire [6*WARP_W-1:0] wc_w_fa_sl;
	wire [4:0] fb_v_fa_sl;
	wire [5*WARP_W-1:0] fb_w_fa_sl;
	wire [9:0] fb_k_fa_sl;
	wire [3:0] wc_valid_g;
	wire [WARP_W-1:0] wc_warp_g [0:3];
`ifdef SYNTH_KINTEX7
	genvar gwcb, gwcw;
	generate
		for (gwcb = 0; gwcb < 4; gwcb = gwcb + 1) begin : g_wc_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wcvb (.I0(wc_valid), .O(wc_valid_g[gwcb]));
			for (gwcw = 0; gwcw < WARP_W; gwcw = gwcw + 1) begin : g_wcw_b
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wcwb (.I0(wc_warp[gwcw]), .O(wc_warp_g[gwcb][gwcw]));
			end
		end
	endgenerate
`else
	assign wc_valid_g = {4{wc_valid}};
	assign wc_warp_g[0] = wc_warp; assign wc_warp_g[1] = wc_warp;
	assign wc_warp_g[2] = wc_warp; assign wc_warp_g[3] = wc_warp;
`endif
	genvar gfas;
	generate
		for (gfas = 0; gfas < 6; gfas = gfas + 1) begin : g_fa_wc_en
			assign wc_v_fa_sl[gfas]                  = wc_valid_g[gfas / 3] && en_post_r5[gfas];
			assign wc_w_fa_sl[gfas*WARP_W +: WARP_W] = wc_warp_g[gfas / 3] & {WARP_W{en_post_r5[gfas]}};
		end
		for (gfas = 0; gfas < 5; gfas = gfas + 1) begin : g_fa_ft_en
			assign fb_v_fa_sl[gfas]                  = fb_valid && en_post_r5[6 + gfas];
			assign fb_w_fa_sl[gfas*WARP_W +: WARP_W] = fb_warp & {WARP_W{en_post_r5[6 + gfas]}};
			assign fb_k_fa_sl[gfas*2 +: 2]           = fb_kind & {2{en_post_r5[6 + gfas]}};
		end
	endgenerate

	reg [NWARPS*32-1:0] w_f_addr_r;
	reg [NWARPS*32-1:0] w_f_addr_p8_r;
	reg [NWARPS*32-1:0] w_base_r;
	reg [NWARPS*2-1:0]  w_faddr_dirty_r;
	reg [NWARPS-1:0]    w_fa_cy_r;
	reg [NWARPS-1:0]    w_faddr_hi_cy_r, w_faddr_p8_cy_r;
	wire [NWARPS-1:0]   w_fa_co_unused;
	genvar g_fa;
	generate
		for (g_fa = 0; g_fa < NWARPS; g_fa = g_fa + 1) begin : g_faddr
			assign w_faddr_dirty[g_fa] = |w_faddr_dirty_r[g_fa*2 +: 2];

			/* +8 incrementer from registered w_f_addr_r (6b+6b+6b+6b+5b chunks, fanout <= 13) */
			wire [28:0] fa_x = w_f_addr_r[g_fa*32 + 3 +: 29];
			wire [5:0]  p8_s0, p8_s1, p8_s2, p8_s3;
			wire [4:0]  p8_s4;
			wire [4:0]  p8_co_unused;
			am_add #(.W(6)) u_p8_0 (.a(fa_x[5:0]),   .b(6'd0), .ci(1'b1), .s(p8_s0), .co(p8_co_unused[0]));
			am_add #(.W(6)) u_p8_1 (.a(fa_x[11:6]),  .b(6'd0), .ci(1'b1), .s(p8_s1), .co(p8_co_unused[1]));
			am_add #(.W(6)) u_p8_2 (.a(fa_x[17:12]), .b(6'd0), .ci(1'b1), .s(p8_s2), .co(p8_co_unused[2]));
			am_add #(.W(6)) u_p8_3 (.a(fa_x[23:18]), .b(6'd0), .ci(1'b1), .s(p8_s3), .co(p8_co_unused[3]));
			am_add #(.W(5)) u_p8_4 (.a(fa_x[28:24]), .b(5'd0), .ci(1'b1), .s(p8_s4), .co(p8_co_unused[4]));
			wire p8_c6  = &fa_x[5:0];
			wire p8_c12 = p8_c6  && (&fa_x[11:6]);
			wire p8_c18 = p8_c12 && (&fa_x[17:12]);
			wire p8_c24 = p8_c18 && (&fa_x[23:18]);
			wire [31:0] w_f_addr_p8 = {
				p8_c24 ? p8_s4 : fa_x[28:24],
				p8_c18 ? p8_s3 : fa_x[23:18],
				p8_c12 ? p8_s2 : fa_x[17:12],
				p8_c6  ? p8_s1 : fa_x[11:6],
				p8_s0,
				w_f_addr_r[g_fa*32 +: 3]
			};

			/* 2-cycle chunked carry-select fetch-address compute (<= 11 cmos3) */
			wire [3:0] fa_l0_s, fa_l1_s0, fa_l1_s1;
			wire       fa_l0_c, fa_l1_c0, fa_l1_c1;
			am_add #(.W(4)) u_fa_l0   (.a(w_base_r[g_fa*32 + 3 +: 4]), .b(pc[g_fa*16 +: 4]),     .ci(1'b0), .s(fa_l0_s),  .co(fa_l0_c));
			am_add #(.W(4)) u_fa_l1_0 (.a(w_base_r[g_fa*32 + 7 +: 4]), .b(pc[g_fa*16 + 4 +: 4]), .ci(1'b0), .s(fa_l1_s0), .co(fa_l1_c0));
			am_add #(.W(4)) u_fa_l1_1 (.a(w_base_r[g_fa*32 + 7 +: 4]), .b(pc[g_fa*16 + 4 +: 4]), .ci(1'b1), .s(fa_l1_s1), .co(fa_l1_c1));
			wire [10:0] fa_lo11_s  = {fa_l0_c ? fa_l1_s1 : fa_l1_s0, fa_l0_s, w_base_r[g_fa*32 +: 3]};
			wire        fa_lo11_co = fa_l0_c ? fa_l1_c1 : fa_l1_c0;

			wire [3:0] fa_m0_s;
			wire       fa_m0_co;
			am_add #(.W(4)) u_fa_m0 (.a(w_base_r[g_fa*32 + 11 +: 4]), .b(pc[g_fa*16 + 8 +: 4]), .ci(w_fa_cy_r[g_fa]), .s(fa_m0_s), .co(fa_m0_co));
			wire fa_b15_a  = w_base_r[g_fa*32 + 15];
			wire fa_b15_b  = pc[g_fa*16 + 12];
			wire fa_b15_s  = fa_b15_a ^ fa_b15_b ^ fa_m0_co;
			wire fa_b15_co = (fa_b15_a & fa_b15_b) | ((fa_b15_a ^ fa_b15_b) & fa_m0_co);

			wire [3:0] fa_hi0_s0, fa_hi0_s1;
			wire       fa_hi0_c0, fa_hi0_c1;
			wire [5:0] fa_hi1_lo, fa_hi1_hi;
			wire       fa_hi1_lo_co;
			am_add #(.W(4)) u_fa_hi0_0  (.a(w_base_r[g_fa*32 + 16 +: 4]), .b({1'b0, pc[g_fa*16 + 13 +: 3]}), .ci(1'b0), .s(fa_hi0_s0), .co(fa_hi0_c0));
			am_add #(.W(4)) u_fa_hi0_1  (.a(w_base_r[g_fa*32 + 16 +: 4]), .b({1'b0, pc[g_fa*16 + 13 +: 3]}), .ci(1'b1), .s(fa_hi0_s1), .co(fa_hi0_c1));
			am_add #(.W(6)) u_fa_hi1_lo (.a(w_base_r[g_fa*32 + 20 +: 6]), .b(6'd0), .ci(1'b1), .s(fa_hi1_lo), .co(fa_hi1_lo_co));
			am_add #(.W(6)) u_fa_hi1_hi (.a(w_base_r[g_fa*32 + 26 +: 6]), .b(6'd0), .ci(1'b1), .s(fa_hi1_hi), .co(w_fa_co_unused[g_fa]));
			wire [3:0]  fa_hi0_s  = fa_b15_co ? fa_hi0_s1 : fa_hi0_s0;
			wire        fa_hi0_co = fa_b15_co ? fa_hi0_c1 : fa_hi0_c0;
			wire [11:0] fa_hi_p1  = {(&w_base_r[g_fa*32 + 20 +: 6]) ? fa_hi1_hi : w_base_r[g_fa*32 + 26 +: 6], fa_hi1_lo};
			wire [15:0] fa_hi_s   = {fa_hi0_co ? fa_hi_p1 : w_base_r[g_fa*32 + 20 +: 12], fa_hi0_s};
			wire [4:0]  fa_hi5_s  = {fa_b15_s, fa_m0_s};
			wire p8_co_hi = p8_c24 && (&fa_x[28:24]);
			wire fa_co_hi = fa_hi0_co && (&w_base_r[g_fa*32 + 20 +: 12]);
			wire unused_p8_co = &{1'b0, p8_co_unused, fa_hi1_lo_co};

			wire [1:0] fa_d_cur = w_faddr_dirty_r[g_fa*2 +: 2];
			wire [9:0] fa_any_s, fa_cs_s, fa_fl_s;
			wire [5:0] fa_wc_s;
			wire [4:0] fa_ft_s;
			genvar gfsl;
			for (gfsl = 0; gfsl < 10; gfsl = gfsl + 1) begin : g_fa_dec
				wire [WARP_W-1:0] fs_sl = free_slot_fa_r[gfsl*WARP_W +: WARP_W];
				wire fs_hit = (fs_sl == g_fa[WARP_W-1:0]);
				assign fa_any_s[gfsl] = (cs_launch_fa[gfsl] || any_fl_vl_fa[gfsl]) && fs_hit;
				assign fa_cs_s[gfsl]  = cs_launch_fa[gfsl] && fs_hit;
				assign fa_fl_s[gfsl]  = fl_g_fa[gfsl] && fs_hit;
			end
			for (gfsl = 0; gfsl < 6; gfsl = gfsl + 1) begin : g_fa_wc_dec
				assign fa_wc_s[gfsl] = st_wc_fa_r[g_fa] && wc_v_fa_sl[gfsl] && (wc_w_fa_sl[gfsl*WARP_W +: WARP_W] == g_fa[WARP_W-1:0]);
			end
			for (gfsl = 0; gfsl < 5; gfsl = gfsl + 1) begin : g_fa_ft_dec
				assign fa_ft_s[gfsl] = st_fetch_fa_r[g_fa] && fb_v_fa_sl[gfsl] &&
					(fb_w_fa_sl[gfsl*WARP_W +: WARP_W] == g_fa[WARP_W-1:0]) && (fb_k_fa_sl[gfsl*2 +: 2] == 2'd0);
			end

			wire [31:0] fa_go_base;
			assign fa_go_base[7:0]   = fa_cs_s[0] ? cs_base[7:0]   : (fa_fl_s[0] ? fs_base[7:0]   : vs_base[7:0]);
			assign fa_go_base[15:8]  = fa_cs_s[1] ? cs_base[15:8]  : (fa_fl_s[1] ? fs_base[15:8]  : vs_base[15:8]);
			assign fa_go_base[23:16] = fa_cs_s[2] ? cs_base[23:16] : (fa_fl_s[2] ? fs_base[23:16] : vs_base[23:16]);
			assign fa_go_base[31:24] = fa_cs_s[3] ? cs_base[31:24] : (fa_fl_s[3] ? fs_base[31:24] : vs_base[31:24]);
			wire [31:0] fa_go_addr;
			assign fa_go_addr[5:0]   = fa_cs_s[4] ? cs_base[5:0]   : (fa_fl_s[4] ? fs_base[5:0]   : vs_base[5:0]);
			assign fa_go_addr[10:6]  = fa_cs_s[5] ? cs_base[10:6]  : (fa_fl_s[5] ? fs_base[10:6]  : vs_base[10:6]);
			assign fa_go_addr[15:11] = fa_cs_s[6] ? cs_base[15:11] : (fa_fl_s[6] ? fs_base[15:11] : vs_base[15:11]);
			assign fa_go_addr[23:16] = fa_cs_s[7] ? cs_base[23:16] : (fa_fl_s[7] ? fs_base[23:16] : vs_base[23:16]);
			assign fa_go_addr[31:24] = fa_cs_s[8] ? cs_base[31:24] : (fa_fl_s[8] ? fs_base[31:24] : vs_base[31:24]);

			wire nxt_fa_clean = fa_any_s[9] || (!fa_wc_s[5] && (fa_d_cur != 2'd2));

			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					w_f_addr_r[g_fa*32 +: 32]     <= 32'd0;
					w_f_addr_p8_r[g_fa*32 +: 32]  <= 32'd0;
					w_base_r[g_fa*32 +: 32]       <= 32'd0;
					w_faddr_dirty_r[g_fa*2 +: 2]  <= 2'd0;
					w_fa_cy_r[g_fa]               <= 1'b0;
					w_faddr_hi_cy_r[g_fa]         <= 1'b0;
					w_faddr_p8_cy_r[g_fa]         <= 1'b0;
					w_faddr_clean_r[g_fa]         <= 1'b1;
					w_faddr_clean_pc[g_fa]        <= 1'b1;
					w_faddr_clean_f0[g_fa]        <= 1'b1;
					w_faddr_clean_f1[g_fa]        <= 1'b1;
				end else begin
					w_f_addr_p8_r[g_fa*32 +: 32] <= w_f_addr_p8;
					w_faddr_p8_cy_r[g_fa]        <= w_faddr_hi_cy_r[g_fa] ^ p8_co_hi;
					if (fa_any_s[0]) w_base_r[g_fa*32 +: 8]       <= fa_go_base[7:0];
					if (fa_any_s[1]) w_base_r[g_fa*32 + 8 +: 8]   <= fa_go_base[15:8];
					if (fa_any_s[2]) w_base_r[g_fa*32 + 16 +: 8]  <= fa_go_base[23:16];
					if (fa_any_s[3]) w_base_r[g_fa*32 + 24 +: 8]  <= fa_go_base[31:24];

					if (fa_any_s[4])      w_f_addr_r[g_fa*32 +: 6] <= fa_go_addr[5:0];
					else if (!fa_wc_s[0] && (fa_d_cur == 2'd2))
						w_f_addr_r[g_fa*32 +: 6] <= fa_lo11_s[5:0];
					else if (!fa_wc_s[0] && (fa_d_cur == 2'd0) && fa_ft_s[0])
						w_f_addr_r[g_fa*32 +: 6] <= w_f_addr_p8_r[g_fa*32 +: 6];

					if (fa_any_s[5])      w_f_addr_r[g_fa*32 + 6 +: 5] <= fa_go_addr[10:6];
					else if (!fa_wc_s[1] && (fa_d_cur == 2'd2))
						w_f_addr_r[g_fa*32 + 6 +: 5] <= fa_lo11_s[10:6];
					else if (!fa_wc_s[1] && (fa_d_cur == 2'd0) && fa_ft_s[1])
						w_f_addr_r[g_fa*32 + 6 +: 5] <= w_f_addr_p8_r[g_fa*32 + 6 +: 5];

					if (fa_any_s[6])      w_f_addr_r[g_fa*32 + 11 +: 5] <= fa_go_addr[15:11];
					else if (!fa_wc_s[2] && (fa_d_cur == 2'd1))
						w_f_addr_r[g_fa*32 + 11 +: 5] <= fa_hi5_s;
					else if (!fa_wc_s[2] && (fa_d_cur == 2'd0) && fa_ft_s[2])
						w_f_addr_r[g_fa*32 + 11 +: 5] <= w_f_addr_p8_r[g_fa*32 + 11 +: 5];

					if (fa_any_s[7])      w_f_addr_r[g_fa*32 + 16 +: 8] <= fa_go_addr[23:16];
					else if (!fa_wc_s[3] && (fa_d_cur == 2'd1))
						w_f_addr_r[g_fa*32 + 16 +: 8] <= fa_hi_s[7:0];
					else if (!fa_wc_s[3] && (fa_d_cur == 2'd0) && fa_ft_s[3])
						w_f_addr_r[g_fa*32 + 16 +: 8] <= w_f_addr_p8_r[g_fa*32 + 16 +: 8];

					if (fa_any_s[8]) begin
						w_f_addr_r[g_fa*32 + 24 +: 8] <= fa_go_addr[31:24];
						w_faddr_hi_cy_r[g_fa] <= 1'b0;
					end else if (!fa_wc_s[4] && (fa_d_cur == 2'd1)) begin
						w_f_addr_r[g_fa*32 + 24 +: 8] <= fa_hi_s[15:8];
						w_faddr_hi_cy_r[g_fa] <= fa_co_hi;
					end else if (!fa_wc_s[4] && (fa_d_cur == 2'd0) && fa_ft_s[4]) begin
						w_f_addr_r[g_fa*32 + 24 +: 8] <= w_f_addr_p8_r[g_fa*32 + 24 +: 8];
						w_faddr_hi_cy_r[g_fa] <= w_faddr_p8_cy_r[g_fa];
					end

					w_faddr_clean_r[g_fa]  <= nxt_fa_clean;
					w_faddr_clean_pc[g_fa] <= nxt_fa_clean;
					w_faddr_clean_f0[g_fa] <= nxt_fa_clean;
					w_faddr_clean_f1[g_fa] <= nxt_fa_clean;
					if (fa_any_s[9]) begin
						w_faddr_dirty_r[g_fa*2 +: 2] <= 2'd0;
					end else if (fa_wc_s[5]) begin
						w_faddr_dirty_r[g_fa*2 +: 2] <= 2'd2;
					end else if (fa_d_cur == 2'd2) begin
						w_fa_cy_r[g_fa]              <= fa_lo11_co;
						w_faddr_dirty_r[g_fa*2 +: 2] <= 2'd1;
					end else if (fa_d_cur == 2'd1) begin
						w_faddr_dirty_r[g_fa*2 +: 2] <= 2'd0;
					end
				end
			end
		end
	endgenerate

	wire [WARP_W-1:0] fsel_out, fsel_pc, fsel_fa_lo, fsel_fa_hi, fsel_st;
	wire fsel_v_out, fsel_v_st;
	assign fsel_out   = fsel;
	assign fsel_pc    = fsel;
	assign fsel_fa_lo = fsel;
	assign fsel_fa_hi = fsel;
	assign fsel_st    = fsel;
	assign fsel_v_out = fsel_v;
	assign fsel_v_st  = fsel_v;

	assign f_valid = fsel_v_out;
	assign f_warp = fsel_out;
	wire [NWARPS-1:0] cand_pc_lo  = cand_sel_pc  & {NWARPS{en_post_r6[13]}};
	wire [NWARPS-1:0] cand_pc_hi  = cand_sel_pc  & {NWARPS{en_post_r6[14]}};
	wire [NWARPS-1:0] cand_fa0_lo = cand_sel_fa0 & {NWARPS{en_post_r6[15]}};
	wire [NWARPS-1:0] cand_fa0_hi = cand_sel_fa0 & {NWARPS{en_post_r7[12]}};
	wire [NWARPS-1:0] cand_fa1_lo = cand_sel_fa1 & {NWARPS{en_post_r7[13]}};
	wire [NWARPS-1:0] cand_fa1_hi = cand_sel_fa1 & {NWARPS{en_post_r7[14]}};
	reg [15:0] fix_pc_oh, cand_pc_oh;
	reg [31:0] fix_addr_oh, cand_addr_oh;
	integer gfo;
	always @(*) begin
		fix_pc_oh    = 16'd0;
		cand_pc_oh   = 16'd0;
		fix_addr_oh  = 32'd0;
		cand_addr_oh = 32'd0;
		for (gfo = 0; gfo < NWARPS; gfo = gfo + 1) begin
			if (fix_mux_pc[gfo])
				fix_pc_oh = fix_pc_oh | pc[gfo*16 +: 16];
			if (fix_mux_fa0[gfo])
				fix_addr_oh[15:0] = fix_addr_oh[15:0] | w_f_addr_r[gfo*32 +: 16];
			if (fix_mux_fa1[gfo])
				fix_addr_oh[31:16] = fix_addr_oh[31:16] | w_f_addr_r[gfo*32 + 16 +: 16];
			if (cand_pc_lo[gfo])
				cand_pc_oh[7:0] = cand_pc_oh[7:0] | pc[gfo*16 +: 8];
			if (cand_pc_hi[gfo])
				cand_pc_oh[15:8] = cand_pc_oh[15:8] | pc[gfo*16 + 8 +: 8];
			if (cand_fa0_lo[gfo])
				cand_addr_oh[7:0] = cand_addr_oh[7:0] | w_f_addr_r[gfo*32 +: 8];
			if (cand_fa0_hi[gfo])
				cand_addr_oh[15:8] = cand_addr_oh[15:8] | w_f_addr_r[gfo*32 + 8 +: 8];
			if (cand_fa1_lo[gfo])
				cand_addr_oh[23:16] = cand_addr_oh[23:16] | w_f_addr_r[gfo*32 + 16 +: 8];
			if (cand_fa1_hi[gfo])
				cand_addr_oh[31:24] = cand_addr_oh[31:24] | w_f_addr_r[gfo*32 + 24 +: 8];
		end
	end
	assign f_pc[7:0]   = ufm_pc_lo  ? fix_pc_oh[7:0]    : cand_pc_oh[7:0];
	assign f_pc[15:8]  = ufm_pc_hi  ? fix_pc_oh[15:8]   : cand_pc_oh[15:8];
	assign f_addr[7:0]   = ufm_fa0_lo ? fix_addr_oh[7:0]   : cand_addr_oh[7:0];
	assign f_addr[15:8]  = ufm_fa0_hi ? fix_addr_oh[15:8]  : cand_addr_oh[15:8];
	assign f_addr[23:16] = ufm_fa1_lo ? fix_addr_oh[23:16] : cand_addr_oh[23:16];
	assign f_addr[31:24] = ufm_fa1_hi ? fix_addr_oh[31:24] : cand_addr_oh[31:24];
	assign f_addr_cy = w_faddr_hi_cy_r[f_warp];
	wire unused_fsel_mux = &{1'b0, fsel_pc, fsel_fa_lo, fsel_fa_hi};

	/* Per slot: the gap and pc counted down / up; rr, rot, wk and the tag + 1. */
	/* verilator lint_off WIDTHTRUNC */
	localparam [GAP_W-1:0] GAP_INIT = (G > 0) ? (G - 1) : 0;
	localparam [31:0] NSU_M1 = (NSU > 0) ? (NSU - 1) : 0;
	/* verilator lint_on WIDTHTRUNC */
	wire [NWARPS*GAP_W-1:0] gap_m1;
	wire [NWARPS*16-1:0] pc_p1;
	genvar gw;
	generate
		for (gw = 0; gw < NWARPS; gw = gw + 1) begin : g_w
			wire p_co_unused;
			wire [2:0] g_cur = gap[gw*GAP_W +: GAP_W];
			assign gap_m1[gw*GAP_W +: GAP_W] = {
				g_cur[2] ^ (~|g_cur[1:0]),
				g_cur[1] ^ (~g_cur[0]),
				~g_cur[0]
			};
			am_add #(.W(16)) u_pc (.a(pc[gw*16 +: 16]), .b(16'd0), .ci(1'b1), .s(pc_p1[gw*16 +: 16]),
				.co(p_co_unused));
		end
	endgenerate
	wire [WARP_W-1:0] rr_next;
	generate
		if (WARP_W == 2) begin : g_rr2
			assign rr_next = {fsel[1] ^ fsel[0], ~fsel[0]};
		end else begin : g_rr_gen
			wire rr_co_unused;
			am_add #(.W(WARP_W)) u_rr (.a(fsel), .b({WARP_W{1'b0}}), .ci(1'b1), .s(rr_next), .co(rr_co_unused));
		end
	endgenerate
	wire [8:0] rot1;
	wire rot_co_unused;
	am_add #(.W(9)) u_rot (.a({1'b0, rot}), .b(9'd0), .ci(1'b1), .s(rot1), .co(rot_co_unused));
	reg rot_last_r;
	wire rot_last = rot_last_r;
	wire [3:0] wk1  = {wk[3] ^ (&wk[2:0]), wk[2] ^ (&wk[1:0]), wk[1] ^ wk[0], ~wk[0]};
	wire [3:0] tag1 = {wg_tag[3] ^ (&wg_tag[2:0]), wg_tag[2] ^ (&wg_tag[1:0]), wg_tag[1] ^ wg_tag[0], ~wg_tag[0]};

	/* Barrier: every warp of the workgroup is parked (level-pinned <= 3 LUTs). */
	(* keep = "true" *) wire [NWARPS-1:0] w_bar_blk;
	generate
		for (gc = 0; gc < NWARPS; gc = gc + 1) begin : g_bar_blk
			assign w_bar_blk[gc] = (info[gc*160 + ATG_WI_KIND +: 2] == K_COMP) &&
				!st_free_r_bar[gc] && (st[gc*3 +: 3] != S_BAR) && (st[gc*3 +: 3] != S_ENDED);
		end
	endgenerate
	reg [NWARPS-1:0] bar_go;
	integer a, b;
	always @(*) begin
		for (a = 0; a < NWARPS; a = a + 1) begin
			bar_go[a] = st[(a)*3 +: 3] == S_BAR;
			for (b = 0; b < NWARPS; b = b + 1)
				if (b != a && (tag[(b)*4 +: 4] == tag[(a)*4 +: 4]) && w_bar_blk[b])
					bar_go[a] = 1'b0;
		end
	end

	assign busy = cs_act || launching || (!(&slot_free));
	assign cs_is_mesh_act = cs_is_mesh;

	wire [159:0] wi_vl = wi(48'd0, 48'd0, 8'd0, K_VERT, 1'b0, 16'd0, vl_mask);
	wire [159:0] wi_fl = wi(48'd0, 48'd0, 8'd0, K_FRAG, fl_info[48], fl_info[47:32], fl_info[31:0]);
	wire [159:0] wi_cs = wi({id_z, id_y, id_x}, {grid_z, grid_y, grid_x}, {wk[2:0], 5'd0}, K_COMP, 1'b0, 16'd0, cmask);
	genvar gwi, gws;
	generate
	for (gwi = 0; gwi < NWARPS; gwi = gwi + 1) begin : g_info_w
		wire [9:0] vl_we_g;
		wire [9:0] fl_we_g;
		wire [9:0] cs_we_g;
		genvar gwe;
		for (gwe = 0; gwe < 8; gwe = gwe + 1) begin : g_we_buf
			assign vl_we_g[gwe] = vl_go_we[gwe] && (vl_s_info[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0]);
			assign fl_we_g[gwe] = fl_go_we[gwe] && (fl_s_info[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0]);
			assign cs_we_g[gwe] = cs_launch_info[gwe] && (free_slot_info_r[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0]);
		end
		for (gwe = 8; gwe < 10; gwe = gwe + 1) begin : g_we_buf_hi
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vlweg (.I0(vl_go_we[gwe] && (vl_s_info[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0])), .O(vl_we_g[gwe]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_flweg (.I0(fl_go_we[gwe] && (fl_s_info[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0])), .O(fl_we_g[gwe]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_csweg (.I0(cs_launch_info[gwe] && (free_slot_info_r[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0])), .O(cs_we_g[gwe]));
`else
			assign vl_we_g[gwe] = vl_go_we[gwe] && (vl_s_info[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0]);
			assign fl_we_g[gwe] = fl_go_we[gwe] && (fl_s_info[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0]);
			assign cs_we_g[gwe] = cs_launch_info[gwe] && (free_slot_info_r[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0]);
`endif
		end
		for (gws = 0; gws < 40; gws = gws + 1) begin : g_info_sl
			wire vl_we_s = vl_we_g[gws / 4] && en_post_vl[gwi*4 + (gws % 4)];
			wire fl_we_s = fl_we_g[gws / 4] && en_post_fl[gwi*4 + (gws % 4)];
			wire cs_we_s = cs_we_g[gws / 4] && en_post_cs[gwi*8 + (gws % 8)];
			(* shreg_extract = "no" *) reg [3:0] info_sl_r;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p)
					info_sl_r <= 4'd0;
				else if (cs_we_s)
					info_sl_r <= wi_cs[gws*4 +: 4];
				else if (fl_we_s)
					info_sl_r <= wi_fl[gws*4 +: 4];
				else if (vl_we_s)
					info_sl_r <= wi_vl[gws*4 +: 4];
			end
			assign info[gwi*160 + gws*4 +: 4] = info_sl_r;
		end
	end
	endgenerate

	/* Level-pinned state transitions per warp (direct rdy/rof bypasses 3-bit equality) */
	wire [NWARPS-1:0] s_rdy_free;
	wire [NWARPS-1:0] s_alloc_free;
	wire [NWARPS-1:0] take_free_v;
	wire [NWARPS*3-1:0] nxt_st_nonfree;
	wire [NWARPS-1:0] nf_rdy_v, nf_rof_v;
	wire fb_v_st = fb_valid && en_post_r1[14];
	wire [WARP_W-1:0] fb_w_st = fb_warp & {WARP_W{en_post_r1[14]}};
	wire [1:0] fb_k_st = fb_kind & {2{en_post_r1[14]}};
	wire wc_v_st = wc_valid_g[2] && en_post_r1[15];
	wire [WARP_W-1:0] wc_w_st = wc_warp_g[2] & {WARP_W{en_post_r1[15]}};
	wire [1:0] wc_op_st = wc_op & {2{en_post_r1[15]}};
	wire [2:0] wc_nxt_op_w = (wc_op_st == 2'd3) ? S_FREE : (wc_op_st == 2'd1) ? S_ENDED : (wc_op_st == 2'd2) ? S_BAR : S_READY;
	wire       wc_op_is_0  = (wc_op_st == 2'd0);
	wire       wc_op_is_3  = (wc_op_st == 2'd3);
	wire [NWARPS-1:0] wc_mine_free_v;
	wire f_ready_0   = f_ready && en_post_r0[12];
	wire f_ready_1   = f_ready && en_post_r0[13];
	wire f_ready_ctl = f_ready && en_post_r0[14];
	wire f_ready_gap = f_ready && en_post_r0[15];
	generate
		for (gc = 0; gc < NWARPS; gc = gc + 1) begin : g_nxt_st
			wire fs_hit_gc = (free_slot_r_st == gc[WARP_W-1:0]);
			wire vl_hit_gc = vl_go_st && (vl_s == gc[WARP_W-1:0]);
			wire fl_hit_gc = fl_go_st && (fl_s == gc[WARP_W-1:0]);
			assign s_rdy_free[gc] = (cs_launch_st && fs_hit_gc) || vl_hit_gc || fl_hit_gc;
			assign s_alloc_free[gc] = !s_rdy_free[gc] && (fl_g || vl_g) && fs_hit_gc;
			assign take_free_v[gc] = ((cs_launch_st || fl_g || vl_g) && fs_hit_gc) || vl_hit_gc || fl_hit_gc;

			wire [2:0] cur_st = st[gc*3 +: 3];
			wire is_vl_or_fl = vl_hit_gc || fl_hit_gc;
			wire is_fb_mine  = fb_v_st && (fb_w_st == gc[WARP_W-1:0]);
			wire is_wc_mine  = wc_v_st && (wc_w_st == gc[WARP_W-1:0]);
			assign wc_mine_free_v[gc] = is_wc_mine && wc_op_is_3;
			wire rdy_from_other =
				((cur_st == S_ALLOC)  && is_vl_or_fl) ||
				((cur_st == S_FETCH)  && is_fb_mine && ((fb_k_st == 2'd0) || ((fb_k_st != 2'd1) && wake[gc]))) ||
				((cur_st == S_REPLAY) && wake[gc]) ||
				((cur_st == S_WC)     && is_wc_mine && wc_op_is_0) ||
				((cur_st == S_BAR)    && bar_go[gc]);
			assign nf_rdy_v[gc] = st_rdy_r[gc] ? !((gc < (NWARPS/2) ? f_ready_0 : f_ready_1) && fsel_oh[gc]) : rdy_from_other;
			assign nf_rof_v[gc] = st_rdy_r[gc] || ((cur_st == S_FETCH) && !is_fb_mine) || rdy_from_other;

			wire st_is_alloc  = (cur_st == S_ALLOC);
			wire st_is_fetch  = (cur_st == S_FETCH);
			wire st_is_replay = (cur_st == S_REPLAY);
			wire st_is_wc     = (cur_st == S_WC);
			wire st_is_bar    = (cur_st == S_BAR);
			wire st_is_ended  = (cur_st == S_ENDED);
			wire [2:0] alloc_nxt  = {1'b0, is_vl_or_fl, ~is_vl_or_fl};
			wire [2:0] fetch_nxt  = is_fb_mine ? ((fb_k_st == 2'd0) ? S_READY : (fb_k_st == 2'd1) ? S_WC : (wake[gc] ? S_READY : S_REPLAY)) : S_FETCH;
			wire [2:0] replay_nxt = {~wake[gc], wake[gc], ~wake[gc]};
			wire [2:0] wc_nxt     = is_wc_mine ? wc_nxt_op_w : S_WC;
			wire [2:0] bar_nxt    = {~bar_go[gc], 1'b1, 1'b0};
			wire       go_free    = xr_valid && (xr_warp == gc[WARP_W-1:0]);
			wire [2:0] ended_nxt  = {3{~go_free}};
			wire [2:0] nf_st_nonrdy =
				({3{st_is_alloc}}  & alloc_nxt)  |
				({3{st_is_fetch}}  & fetch_nxt)  |
				({3{st_is_replay}} & replay_nxt) |
				({3{st_is_wc}}     & wc_nxt)     |
				({3{st_is_bar}}    & bar_nxt)    |
				({3{st_is_ended}}  & ended_nxt);
			wire f_go_gc = (gc < (NWARPS/2) ? f_ready_0 : f_ready_1) && fsel_oh[gc];
			assign nxt_st_nonfree[gc*3 + 0] = st_rdy_r[gc] ? f_go_gc : nf_st_nonrdy[0];
			assign nxt_st_nonfree[gc*3 + 1] = st_rdy_r[gc] ? 1'b1    : nf_st_nonrdy[1];
			assign nxt_st_nonfree[gc*3 + 2] = st_rdy_r[gc] ? 1'b0    : nf_st_nonrdy[2];
		end
	endgenerate

	(* keep = "true", equivalent_register_removal = "no" *) reg [12:0] wk_is_last_r;
	wire cs_adv_id_raw = cs_skip || (cs_launch_ctl && wk_is_last_r[12]);
	wire cs_adv_id_x0 = cs_adv_id_raw && en_post_r6[0];
	wire cs_adv_id_x1 = cs_adv_id_raw && en_post_r6[1];
	wire cs_adv_id_y0 = cs_adv_id_raw && en_post_r6[2];
	wire cs_adv_id_y1 = cs_adv_id_raw && en_post_r6[3];
	wire cs_adv_id_z0 = cs_adv_id_raw && en_post_r6[4];
	wire cs_adv_id_z1 = cs_adv_id_raw && en_post_r6[5];
	wire cs_launch_wk   = cs_launch && wk_is_last_r[10];
	wire cs_launch_wk_c;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_cslwk_c (.I0(cs_launch && wk_is_last_r[11]), .O(cs_launch_wk_c));
`else
	assign cs_launch_wk_c = launching_st && !vl_go_l && !fl_go_l && !alloc_cool_r && any_free_r && wk_is_last_r[11];
`endif
	wire [9:0] wk_eq_nw_fa = wk_is_last_r[9:0];
	wire f_ready_rr_0 = f_ready && en_post_r6[6];
	wire f_ready_rr_1 = f_ready && en_post_r6[7];
	wire f_ready_rr_2 = f_ready && en_post_r6[8];
	wire f_ready_rr_3 = f_ready && en_post_r6[9];
	wire up_rr_ce_0 = fsel_v_arr[0] && f_ready_rr_0;
	wire up_rr_ce_1 = fsel_v_arr[1] && f_ready_rr_1;
	wire up_rr_ce_2 = fsel_v_arr[2] && f_ready_rr_2;
	wire up_rr_ce_3 = fsel_v_arr[3] && f_ready_rr_3;
	wire rot_step_en = cs_try || cs_skip_ctl;
	wire rot_last_fa = rot_last;
	wire [8:0] rot1_fa = rot1;
	wire nxt_mine_wg = rot_last_fa ? (SU_INDEX == 32'd0) : ({24'd0, rot1_fa[7:0]} == SU_INDEX);

	integer w, kw;
	reg [2:0] nxt_st_w;
	reg nxt_free_w, nxt_rdy_w, nxt_gz_w, nxt_fetch_w, nxt_wc_w;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st <= {NWARPS{S_FREE}};
			st_free_r     <= {NWARPS{1'b1}};
			st_free_r_out <= {NWARPS{1'b1}};
			st_free_r_pc  <= {NWARPS{1'b1}};
			st_free_r_bar <= {NWARPS{1'b1}};
			st_fetch_fa_r <= {NWARPS{1'b0}};
			st_wc_fa_r    <= {NWARPS{1'b0}};
			st_fetch_pc_r <= {NWARPS{1'b0}};
			st_wc_pc_r    <= {NWARPS{1'b0}};
			st_rdy_r      <= {NWARPS{1'b0}};
			st_rdy_r_pc   <= {NWARPS{1'b0}};
			st_rdy_r_f0   <= {NWARPS{1'b0}};
			st_rdy_r_f1   <= {NWARPS{1'b0}};
			st_rof_r      <= {NWARPS{1'b0}};
			gap <= {(NWARPS*GAP_W){1'b0}};
			gap_z_r    <= {NWARPS{1'b1}};
			gap_z_r_pc <= {NWARPS{1'b1}};
			gap_z_r_f0 <= {NWARPS{1'b1}};
			gap_z_r_f1 <= {NWARPS{1'b1}};
			tag <= {(NWARPS*4){1'b0}};
			{rr, hold_v, hold_w} <= {(2*WARP_W+1){1'b0}};
			{hold_v_pc, hold_v_f0, hold_v_f1} <= 3'b000;
			{hold_v_pc_b, hold_v_pc_c0, hold_v_pc_c1, hold_v_pc_c2, hold_v_pc_c3, hold_v_pc_d, hold_v_pc_e, hold_v_f0_b, hold_v_f1_b} <= 9'd0;
			{hold_w_pc, hold_w_f0, hold_w_f1} <= {(3*WARP_W){1'b0}};
			rr_ge_r  <= {NWARPS{1'b1}};
			rr_ge_pc <= {NWARPS{1'b1}};
			rr_ge_f0 <= {NWARPS{1'b1}};
			rr_ge_f1 <= {NWARPS{1'b1}};
			hold_oh    <= {{(NWARPS-1){1'b0}}, 1'b1};
			hold_oh_pc <= {{(NWARPS-1){1'b0}}, 1'b1};
			hold_oh_f0 <= {{(NWARPS-1){1'b0}}, 1'b1};
			hold_oh_f1 <= {{(NWARPS-1){1'b0}}, 1'b1};
			last_warp    <= {WARP_W{1'b0}};
			last_warp_pc <= {WARP_W{1'b0}};
			last_warp_f0 <= {WARP_W{1'b0}};
			last_warp_f1 <= {WARP_W{1'b0}};
			last_warp_oh    <= {{(NWARPS-1){1'b0}}, 1'b1};
			last_warp_oh_pc <= {{(NWARPS-1){1'b0}}, 1'b1};
			last_warp_oh_f0 <= {{(NWARPS-1){1'b0}}, 1'b1};
			last_warp_oh_f1 <= {{(NWARPS-1){1'b0}}, 1'b1};
			active_valid    <= 1'b0;
			active_valid_pc <= 1'b0;
			active_valid_f0 <= 1'b0;
			active_valid_f1 <= 1'b0;
			{vl_wait, fl_wait, vl_s, fl_s} <= {(2*WARP_W+2){1'b0}};
			vl_wait_fa <= 10'd0;
			fl_wait_fa <= 10'd0;
			vl_s_info <= {(10*WARP_W){1'b0}};
			fl_s_info <= {(10*WARP_W){1'b0}};
			{vl_gnt_r, fl_gnt_r} <= 2'b00;
			{cs_act, cs_is_mesh, launching} <= 3'b000;
			{launching_vg, launching_st} <= 2'b00;
			launching_fa_r   <= 10'd0;
			launching_info_r <= 10'd0;
			cs_act_fa        <= 10'd0;
			mine_wg_fa       <= {(10){(SU_INDEX == 32'd0)}};
			launching_vg_fa  <= 10'd0;
			{id_x, id_y, id_z} <= 48'd0;
			rot <= 8'd0;
			rot_last_r <= (NSU_M1 == 32'd0);
			mine_wg_r <= (SU_INDEX == 32'd0);
			wg_tag <= 4'd0;
			wk <= 4'd0;
			wk_is_last_r <= 13'h1FFF;
		end else begin
			for (w = 0; w < NWARPS; w = w + 1) begin
				if (fsel_v_st && f_ready_gap && fsel_oh[w]) begin
					gap[w*GAP_W +: GAP_W] <= GAP_INIT;
					nxt_gz_w = (GAP_INIT == {GAP_W{1'b0}});
				end else if (!gap_z_r[w]) begin
					gap[(w)*GAP_W +: GAP_W] <= gap_m1[(w)*GAP_W +: GAP_W];
					nxt_gz_w = (gap[(w)*GAP_W +: GAP_W] == 3'd1);
				end else begin
					nxt_gz_w = gap_z_r[w];
				end
				gap_z_r[w]    <= nxt_gz_w;
				gap_z_r_pc[w] <= nxt_gz_w;
				gap_z_r_f0[w] <= nxt_gz_w;
				gap_z_r_f1[w] <= nxt_gz_w;

				nxt_st_w = st_free_r[w] ? {1'b0, s_rdy_free[w], s_alloc_free[w]} : nxt_st_nonfree[w*3 +: 3];
				nxt_free_w = (st_free_r[w] && !take_free_v[w]) ||
					((st[(w)*3 +: 3] == S_WC) && wc_mine_free_v[w]) ||
					((st[(w)*3 +: 3] == S_ENDED) && xr_valid && (xr_warp == w[WARP_W-1:0]));
				nxt_rdy_w = st_free_r[w] ? s_rdy_free[w] : nf_rdy_v[w];
				nxt_fetch_w = st_free_r[w] ? 1'b0 :
					(st_rdy_r[w] ? ((w < (NWARPS/2) ? f_ready_0 : f_ready_1) && fsel_oh[w]) :
					(st_fetch_fa_r[w] && !(fb_v_st && (fb_w_st == w[WARP_W-1:0]))));
				nxt_wc_w = st_free_r[w] ? 1'b0 :
					(!st_rdy_r[w] && ((st_fetch_fa_r[w] && fb_v_st && (fb_w_st == w[WARP_W-1:0]) && (fb_k_st == 2'd1)) ||
					(st_wc_fa_r[w] && !(wc_v_st && (wc_w_st == w[WARP_W-1:0])))));
				st[(w)*3 +: 3]   <= nxt_st_w;
				st_free_r[w]     <= nxt_free_w;
				st_free_r_out[w] <= nxt_free_w;
				st_free_r_pc[w]  <= nxt_free_w;
				st_free_r_bar[w] <= nxt_free_w;
				st_fetch_fa_r[w] <= nxt_fetch_w;
				st_wc_fa_r[w]    <= nxt_wc_w;
				st_fetch_pc_r[w] <= nxt_fetch_w;
				st_wc_pc_r[w]    <= nxt_wc_w;
				st_rdy_r[w]      <= nxt_rdy_w;
				st_rdy_r_pc[w]   <= nxt_rdy_w;
				st_rdy_r_f0[w]   <= nxt_rdy_w;
				st_rdy_r_f1[w]   <= nxt_rdy_w;
				st_rof_r[w]      <= st_free_r[w] ? s_rdy_free[w] : nf_rof_v[w];

				if (st_free_r[w])
					tag[(w)*4 +: 4] <= wg_tag;
			end
			hold_v    <= fsel_v_arr[0] && !f_ready_ctl;
			hold_v_pc <= fsel_v_arr[1] && !f_ready_ctl;
			hold_v_f0 <= fsel_v_arr[2] && !f_ready_ctl;
			hold_v_f1 <= fsel_v_arr[3] && !f_ready_ctl;
			hold_v_pc_b  <= fsel_v_arr[1] && !f_ready_ctl;
			hold_v_pc_c0 <= fsel_v_arr[1] && !f_ready_ctl;
			hold_v_pc_c1 <= fsel_v_arr[1] && !f_ready_ctl;
			hold_v_pc_c2 <= fsel_v_arr[1] && !f_ready_ctl;
			hold_v_pc_c3 <= fsel_v_arr[1] && !f_ready_ctl;
			hold_v_pc_d <= fsel_v_arr[1] && !f_ready_ctl;
			hold_v_pc_e <= fsel_v_arr[1] && !f_ready_ctl;
			hold_v_f0_b <= fsel_v_arr[2] && !f_ready_ctl;
			hold_v_f1_b <= fsel_v_arr[3] && !f_ready_ctl;
			hold_w    <= fsel_arr[0*WARP_W +: WARP_W];
			hold_w_pc <= fsel_arr[1*WARP_W +: WARP_W];
			hold_w_f0 <= fsel_arr[2*WARP_W +: WARP_W];
			hold_w_f1 <= fsel_arr[3*WARP_W +: WARP_W];
			hold_oh    <= fsel_oh_arr[0*NWARPS +: NWARPS];
			if (!hold_v_pc_b) hold_oh_pc <= fsel_oh_arr[1*NWARPS +: NWARPS];
			if (!hold_v_f0_b) hold_oh_f0 <= fsel_oh_arr[2*NWARPS +: NWARPS];
			if (!hold_v_f1_b) hold_oh_f1 <= fsel_oh_arr[3*NWARPS +: NWARPS];
			if (up_rr_ce_0) begin
				rr           <= rr_next;
				rr_ge_r      <= next_rr_ge;
				last_warp    <= fsel_arr[0*WARP_W +: WARP_W];
				last_warp_oh <= fsel_oh_arr[0*NWARPS +: NWARPS];
				active_valid <= 1'b1;
			end
			if (up_rr_ce_1) begin
				rr_ge_pc        <= next_rr_ge;
				last_warp_pc    <= fsel_arr[1*WARP_W +: WARP_W];
				last_warp_oh_pc <= fsel_oh_arr[1*NWARPS +: NWARPS];
				active_valid_pc <= 1'b1;
			end
			if (up_rr_ce_2) begin
				rr_ge_f0        <= next_rr_ge;
				last_warp_f0    <= fsel_arr[2*WARP_W +: WARP_W];
				last_warp_oh_f0 <= fsel_oh_arr[2*NWARPS +: NWARPS];
				active_valid_f0 <= 1'b1;
			end
			if (up_rr_ce_3) begin
				rr_ge_f1        <= next_rr_ge;
				last_warp_f1    <= fsel_arr[3*WARP_W +: WARP_W];
				last_warp_oh_f1 <= fsel_oh_arr[3*NWARPS +: NWARPS];
				active_valid_f1 <= 1'b1;
			end
			/* Vertex and fragment slots. */
			vl_gnt_r <= vl_g;
			fl_gnt_r <= fl_g;
			if (vl_g) begin
				vl_s    <= free_slot_r_vl;
				vl_wait <= 1'b1;
			end
			if (fl_g) begin
				fl_s    <= free_slot_r_fl;
				fl_wait <= 1'b1;
			end
			if (vl_go_ctl)
				vl_wait <= 1'b0;
			if (fl_go_ctl)
				fl_wait <= 1'b0;
			for (kw = 0; kw < 10; kw = kw + 1) begin
				if (vl_g_fa[kw]) begin
					vl_s_info[kw*WARP_W +: WARP_W] <= free_slot_info_r[kw*WARP_W +: WARP_W];
					vl_wait_fa[kw] <= 1'b1;
				end
				if (fl_g_fa[kw]) begin
					fl_s_info[kw*WARP_W +: WARP_W] <= free_slot_info_r[kw*WARP_W +: WARP_W];
					fl_wait_fa[kw] <= 1'b1;
				end
				if (vl_go_info_10[kw])
					vl_wait_fa[kw] <= 1'b0;
				if (fl_go_info[kw])
					fl_wait_fa[kw] <= 1'b0;
			end
			/* Compute. */
			if (cs_kick_ctl) begin
				cs_act     <= 1'b1;
				cs_is_mesh <= cs_mesh;
				rot <= 8'd0;
				rot_last_r <= (NSU_M1 == 32'd0);
				mine_wg_r  <= (SU_INDEX == 32'd0);
			end
			if (cs_kick_idx)
				id_x <= 16'd0;
			if (cs_kick_idy)
				id_y <= 16'd0;
			if (cs_kick_idz)
				id_z <= 16'd0;
			if (cs_try) begin
				launching    <= 1'b1;
				launching_vg <= 1'b1;
				launching_st <= 1'b1;
				wk <= 4'd0;
			end
			if (cs_try_b)
				wk_is_last_r <= {13{(nw == 4'd1)}};
			if (rot_step_en) begin
				rot        <= rot_last ? 8'd0 : rot1[7:0];
				rot_last_r <= rot_last ? (NSU_M1 == 32'd0) : ({23'd0, rot1} == NSU_M1);
				mine_wg_r  <= nxt_mine_wg;
				if (last_id)
					cs_act <= 1'b0;
			end
			for (kw = 0; kw < 5; kw = kw + 1) begin
				if (cs_kick_b && !cs_act_fa[kw]) begin
					cs_act_fa[kw]  <= 1'b1;
					mine_wg_fa[kw] <= (SU_INDEX == 32'd0);
				end
				if (cs_try_fa[kw]) begin
					launching_fa_r[kw]   <= 1'b1;
					launching_info_r[kw] <= 1'b1;
					launching_vg_fa[kw]  <= 1'b1;
				end
				if (cs_try_fa[kw] || cs_skip_fa[kw]) begin
					mine_wg_fa[kw] <= nxt_mine_wg;
					if (last_id)
						cs_act_fa[kw] <= 1'b0;
				end
				if (cs_launch_fa[kw] && wk_eq_nw_fa[kw]) begin
					launching_fa_r[kw]   <= 1'b0;
					launching_info_r[kw] <= 1'b0;
					launching_vg_fa[kw]  <= 1'b0;
				end
			end
			for (kw = 5; kw < 10; kw = kw + 1) begin
				if (cs_kick_b && !cs_act_fa[kw]) begin
					cs_act_fa[kw]  <= 1'b1;
					mine_wg_fa[kw] <= (SU_INDEX == 32'd0);
				end
				if (cs_try_fa[kw]) begin
					launching_fa_r[kw]   <= 1'b1;
					launching_info_r[kw] <= 1'b1;
					launching_vg_fa[kw]  <= 1'b1;
				end
				if (cs_try_fa[kw] || cs_skip_fa[kw]) begin
					mine_wg_fa[kw] <= nxt_mine_wg;
					if (last_id)
						cs_act_fa[kw] <= 1'b0;
				end
				if (cs_launch_fa[kw] && wk_eq_nw_fa[kw]) begin
					launching_fa_r[kw]   <= 1'b0;
					launching_info_r[kw] <= 1'b0;
					launching_vg_fa[kw]  <= 1'b0;
				end
			end
			if (cs_adv_id_x0) id_x[7:0]  <= (id_x_last && en_post_cs2[10]) ? 8'd0 : id_x1[7:0];
			if (cs_adv_id_x1) id_x[15:8] <= (id_x_last && en_post_cs2[11]) ? 8'd0 : id_x1[15:8];
			if (cs_adv_id_y0 && id_x_last_y) id_y[7:0]  <= id_y_last_y ? 8'd0 : id_y1[7:0];
			if (cs_adv_id_y1 && id_x_last_y) id_y[15:8] <= id_y_last_y ? 8'd0 : id_y1[15:8];
			if (cs_adv_id_z0 && id_x_last_z && id_y_last_z) id_z[7:0]  <= id_z1[7:0];
			if (cs_adv_id_z1 && id_x_last_z && id_y_last_z) id_z[15:8] <= id_z1[15:8];
			if (cs_launch_wka)
				wk <= wk1;
			if (cs_launch_wkb)
				wk_is_last_r[6:0] <= {7{nw_nz_r && (wk1 == nw_m1_r)}};
			if (cs_launch_wkc)
				wk_is_last_r[12:7] <= {6{nw_nz_r && (wk1 == nw_m1_r)}};
			if (cs_launch_wk) begin
				launching <= 1'b0;
				wg_tag    <= tag1;
			end
			if (cs_launch_wk_c) begin
				launching_vg <= 1'b0;
				launching_st <= 1'b0;
			end
		end
	end

	wire fb_v_pc0 = fb_valid && en_post_r1[12];
	wire fb_v_pc1 = fb_valid && en_post_r1[13];
	wire [WARP_W-1:0] fb_w_pc0 = fb_warp & {WARP_W{en_post_r1[12]}};
	wire [WARP_W-1:0] fb_w_pc1 = fb_warp & {WARP_W{en_post_r1[13]}};
	wire [1:0] fb_k_pc0 = fb_kind & {2{en_post_r1[12]}};
	wire [1:0] fb_k_pc1 = fb_kind & {2{en_post_r1[13]}};
	wire wc_v_pc0 = wc_valid_g[3] && en_post_r1[12];
	wire wc_v_pc1 = wc_valid_g[3] && en_post_r1[13];
	wire [WARP_W-1:0] wc_w_pc0 = wc_warp_g[3] & {WARP_W{en_post_r1[12]}};
	wire [WARP_W-1:0] wc_w_pc1 = wc_warp_g[3] & {WARP_W{en_post_r1[13]}};

	genvar gwp;
	generate
		for (gwp = 0; gwp < NWARPS; gwp = gwp + 1) begin : g_pc_ctrl
			wire clr_lo   = (st_free_r_pc[gwp] || (st[gwp*3 +: 3] == S_ALLOC)) && en_post_r0[2];
			wire clr_hi   = (st_free_r_pc[gwp] || (st[gwp*3 +: 3] == S_ALLOC)) && en_post_r0[3];
			wire fetch_lo = st_fetch_pc_r[gwp] && fb_v_pc0 && (fb_w_pc0 == gwp[WARP_W-1:0]) && (fb_k_pc0 == 2'd0);
			wire fetch_hi = st_fetch_pc_r[gwp] && fb_v_pc1 && (fb_w_pc1 == gwp[WARP_W-1:0]) && (fb_k_pc1 == 2'd0);
			wire wc_lo    = st_wc_pc_r[gwp] && wc_v_pc0 && (wc_w_pc0 == gwp[WARP_W-1:0]);
			wire wc_hi    = st_wc_pc_r[gwp] && wc_v_pc1 && (wc_w_pc1 == gwp[WARP_W-1:0]);
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					pc[gwp*16 +: 8]     <= 8'd0;
					pc[gwp*16 + 8 +: 8] <= 8'd0;
				end else begin
					if (clr_lo)
						pc[gwp*16 +: 8] <= 8'd0;
					else if (fetch_lo)
						pc[gwp*16 +: 8] <= pc_p1[gwp*16 +: 8];
					else if (wc_lo)
						pc[gwp*16 +: 8] <= wc_pc[7:0];

					if (clr_hi)
						pc[gwp*16 + 8 +: 8] <= 8'd0;
					else if (fetch_hi)
						pc[gwp*16 + 8 +: 8] <= pc_p1[gwp*16 + 8 +: 8];
					else if (wc_hi)
						pc[gwp*16 + 8 +: 8] <= wc_pc[15:8];
				end
			end
		end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin : g_prim_rst
			integer gp_i;
			for (gp_i = 0; gp_i < NWARPS; gp_i = gp_i + 1)
				prim_id_slot[gp_i] <= 15'd0;
		end else if (fl_go) begin
			prim_id_slot[fl_s] <= fl_info[63:49];
		end
	end

	wire unused_ok = &{1'b0, wk[3], lanes_r[23:9], rot1[8], slot_rdy_nogap,
		w_fa_co_unused, wdata_m1_bo_unused, ix_lo_co_unused, iy_lo_co_unused, iz_lo_co_unused,
		ix_hi_co_unused, iy_hi_co_unused, iz_hi_co_unused,
		rot_co_unused, unused_fsel_mux, unused_sel_ctl, rr, pt_ok, (NSU != 0),
		en_post_r0[11], en_post_r1[7:4], en_post_r1[15:13], en_post_r2[15:14],
		en_post_r3[15:13], en_post_r3[7:4], en_post_r4[15:4], en_post_r5[15:11],
		en_post_r7[15], en_post_r7[11:4], en_post_r7[3:1], en_post_r8[15:4], en_post_r9[15:4],
		en_post_r3[3:2], vl_go_info[3:2],
		en_post_fl, en_post_vl, en_post_cs, en_post_cs2, fl_go_hi, fix_mux_pc_un, cand_sel_pc_un, vl_go_l_unused_check,
		vl_wait_fa, fl_wait_fa, vl_s_info, fl_s_info, pt_ok_fa_unused,
		w_faddr_dirty, slot_rdy_or_fetch};
endmodule

`default_nettype wire
