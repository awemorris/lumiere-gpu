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
	parameter SHARED_PT = 0,	/* 1: shared Spine PT; ignore local pt_ok */
	parameter ENABLE_DISPATCH_BASE = 0,	/* 1: add base_group_{x,y,z} into ATG_WI_WG{X,Y,Z} */
	parameter ENABLE_ZERO_INIT_WG_MEM = 0	/* 1: scrub LDS before compute WG launch when S_ZERO_INIT_WG[0] is set */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	input wire abort_drain_busy,
	output wire lds_zero_scrub,
	input wire lds_scrub_busy,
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
	input wire [95:0] fl_info,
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
	output wire [47:0] q_ext,
	output wire init_valid,
	output wire [WARP_W-1:0] init_warp,
	output wire [31:0] init_mask,
	output wire fl_init_valid,
	output wire [WARP_W-1:0] fl_init_warp,
	output wire [31:0] fl_init_mask,
	input wire pt_ok,
	input wire xr_valid,
	input wire [WARP_W-1:0] xr_warp,
`ifdef CFG_HAS_STG
	input wire wg_valid,
	input wire wg_mesh,
	input wire [47:0] wg_id,
	input wire [NWARPS-1:0] wg_slot_mask,
	output reg wg_done,
`endif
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
	localparam [8:0] S_BASE_GROUP_X = 9'h02F;
	localparam [8:0] S_BASE_GROUP_Y = 9'h1F4;
	localparam [8:0] S_BASE_GROUP_Z = 9'h1F5;
	localparam [8:0] S_ZERO_INIT_WG = 9'h1F8;
	localparam [1:0] Z_IDLE = 2'd0, Z_PULSE = 2'd1, Z_WAIT = 2'd2, Z_DONE = 2'd3;

	wire rst_p = !rst_n;

	/* STATE: program bases, WG_SIZE, the DISPATCH grid, base_group, zero_init_wg. */
	reg [31:0] vs_base, fs_base, cs_base;
	reg [7:0] wg_x, wg_y, wg_z;
	reg [15:0] grid_x, grid_y, grid_z;
	reg [15:0] grid_x_m1, grid_y_m1, grid_z_m1;
	reg [15:0] base_gx_r, base_gy_r, base_gz_r;
	reg zero_init_wg_r;
	reg [1:0] zero_st;
	wire [15:0] st_wdata_m1;
	wire wdata_m1_bo_unused;
	am_sub #(.W(16)) u_wdata_m1 (.a(st_wdata[15:0]), .b(16'd0), .bi(1'b1), .d(st_wdata_m1), .bo(wdata_m1_bo_unused));
	wire we_vs_lo = st_we && (st_idx == GHCI_S_VS_BASE);
	wire we_vs_hi = st_we && (st_idx == GHCI_S_VS_BASE);
	wire we_fs_lo = st_we && (st_idx == GHCI_S_FS_BASE);
	wire we_fs_hi = st_we && (st_idx == GHCI_S_FS_BASE);
	wire we_cs_lo = st_we && (st_idx == GHCI_S_CS_BASE);
	wire we_cs_hi = st_we && (st_idx == GHCI_S_CS_BASE);
	wire we_wg_x  = st_we && (st_idx == GHCI_S_WG_SIZE);
	wire we_wg_y  = st_we && (st_idx == GHCI_S_WG_SIZE);
	wire we_wg_z  = st_we && (st_idx == GHCI_S_WG_SIZE);
	wire we_gx    = st_we && (st_idx == GHCI_S_GRID_X);
	wire we_gx_m1 = st_we && (st_idx == GHCI_S_GRID_X);
	wire we_gy    = st_we && (st_idx == GHCI_S_GRID_Y);
	wire we_gy_m1 = st_we && (st_idx == GHCI_S_GRID_Y);
	wire we_gz    = st_we && (st_idx == GHCI_S_GRID_Z);
	wire we_gz_m1 = st_we && (st_idx == GHCI_S_GRID_Z);
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			{vs_base, fs_base, cs_base} <= 96'd0;
			{vs_base_hi, fs_base_hi, cs_base_hi} <= 96'd0;
			{wg_x, wg_y, wg_z} <= {8'd1, 8'd1, 8'd1};
			{grid_x, grid_y, grid_z} <= {16'd1, 16'd1, 16'd1};
			{grid_x_m1, grid_y_m1, grid_z_m1} <= {16'd0, 16'd0, 16'd0};
			{base_gx_r, base_gy_r, base_gz_r} <= 48'd0;
			zero_init_wg_r <= 1'b0;
		end else begin
			if (we_vs_lo) vs_base[15:0]  <= st_wdata[15:0];
			if (we_vs_hi) vs_base[31:16] <= st_wdata[31:16];
			if (we_fs_lo) fs_base[15:0]  <= st_wdata[15:0];
			if (we_fs_hi) fs_base[31:16] <= st_wdata[31:16];
			if (we_cs_lo) cs_base[15:0]  <= st_wdata[15:0];
			if (we_cs_hi) cs_base[31:16] <= st_wdata[31:16];
			if (st_we && (st_idx == GHCI_S_VS_BASE_HI)) vs_base_hi <= st_wdata;
			if (st_we && (st_idx == GHCI_S_FS_BASE_HI)) fs_base_hi <= st_wdata;
			if (st_we && (st_idx == GHCI_S_CS_BASE_HI)) cs_base_hi <= st_wdata;
			if (we_wg_x)  wg_x           <= st_wdata[7:0];
			if (we_wg_y)  wg_y           <= st_wdata[15:8];
			if (we_wg_z)  wg_z           <= st_wdata[23:16];
			if (we_gx)    grid_x    <= st_wdata[15:0];
			if (we_gx_m1) grid_x_m1 <= st_wdata_m1;
			if (we_gy)    grid_y    <= st_wdata[15:0];
			if (we_gy_m1) grid_y_m1 <= st_wdata_m1;
			if (we_gz)    grid_z    <= st_wdata[15:0];
			if (we_gz_m1) grid_z_m1 <= st_wdata_m1;
			if (ENABLE_DISPATCH_BASE != 0) begin
				if (st_we && (st_idx == S_BASE_GROUP_X)) base_gx_r <= st_wdata[15:0];
				if (st_we && (st_idx == S_BASE_GROUP_Y)) base_gy_r <= st_wdata[15:0];
				if (st_we && (st_idx == S_BASE_GROUP_Z)) base_gz_r <= st_wdata[15:0];
			end
			if (ENABLE_ZERO_INIT_WG_MEM != 0) begin
				if (st_we && (st_idx == S_ZERO_INIT_WG)) zero_init_wg_r <= st_wdata[0];
			end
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
	reg [NWARPS-1:0] st_free_r;
	reg [NWARPS-1:0] st_rdy_r;
	reg [NWARPS-1:0] st_rof_r;
	reg [NWARPS*16-1:0] pc;
	reg [NWARPS*GAP_W-1:0] gap;
	reg [NWARPS-1:0] gap_z_r;
	wire [NWARPS*160-1:0] info;
	reg [NWARPS*4-1:0] tag;	/* workgroup of a compute warp (barriers) */

	/* Compute launch: the next workgroup id, its warps, and whose it is. */
	reg cs_act, cs_is_mesh;
	reg [15:0] id_x, id_y, id_z;
	reg [7:0] rot;	/* linear id % NSU */
	reg [3:0] wg_tag;
	reg [3:0] wk;	/* next warp of the workgroup being launched */
	reg launching;
	(* shreg_extract = "no" *) reg [1:0] launching_info_r;
	(* shreg_extract = "no" *) reg [2*WARP_W-1:0] free_slot_info_r;
	/* Compute workgroup size pipelined over 7 cycles (u_lxy LAT=3 + u_lanes LAT=2 + reg + output reg) */
	reg [7:0] wg_z_r1, wg_z_r2, wg_z_r3;
	wire [8:0] wg_x_eff = (wg_x == 8'd0) ? 9'd256 : {1'b0, wg_x};
	wire [8:0] wg_y_eff = (wg_y == 8'd0) ? 9'd256 : {1'b0, wg_y};
	wire [17:0] lanes_xy;
	wire [23:0] lanes_p_w;
	reg  [23:0] lanes_p_r;
	wire [23:0] lanes = lanes_p_r;
	reg [23:0] lanes_r;
	am_mul_us #(.AW(9),  .BW(9), .LAT(3)) u_lxy   (.clk(clk), .en(1'b1), .a(wg_x_eff),       .b(wg_y_eff), .p(lanes_xy));
	am_mul_us #(.AW(16), .BW(8), .LAT(2)) u_lanes (.clk(clk), .en(1'b1), .a(lanes_xy[15:0]), .b(wg_z_r3),  .p(lanes_p_w));
	/* Pure-LUT ceil(lanes_r / 32) clamped to NWARPS (0 CARRY4s, <= 3 LUTs) */
	wire [3:0] q_lanes = lanes_r[8:5];
	wire       rem_nz  = |lanes_r[4:0];
	reg        hi_nz_r;
	wire       hi_nz   = hi_nz_r;
	wire [3:0] q_p1    = {q_lanes[3] ^ (&q_lanes[2:0]), q_lanes[2] ^ (&q_lanes[1:0]), q_lanes[1] ^ q_lanes[0], ~q_lanes[0]};
	wire [3:0] nw_cand = rem_nz ? q_p1 : q_lanes;
	wire       nw_ovf  = hi_nz || (rem_nz && (&q_lanes)) || ({28'd0, nw_cand} > NWARPS);
	wire [3:0] nw_nxt  = nw_ovf ? NWARPS[3:0] : nw_cand;
	wire [3:0] nw_m1_w = {nw_nxt[3] ^ (~|nw_nxt[2:0]), nw_nxt[2] ^ (~|nw_nxt[1:0]), nw_nxt[1] ^ (~nw_nxt[0]), ~nw_nxt[0]};
	reg [3:0] nw, nw_m1_r;
	reg       nw_nz_r;
	reg [31:0] lmask_w, lmask_r;
	integer li_r;
	always @(*) begin
		for (li_r = 0; li_r < 32; li_r = li_r + 1)
			lmask_w[li_r] = li_r < {27'd0, lanes[4:0]};
	end
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wg_z_r1   <= 8'd1;
			wg_z_r2   <= 8'd1;
			wg_z_r3   <= 8'd1;
			lanes_p_r <= 24'd0;
			lanes_r   <= 24'd1;
			hi_nz_r   <= 1'b0;
			lmask_r   <= 32'd1;
			nw        <= 4'd1;
			nw_m1_r   <= 4'd0;
			nw_nz_r   <= 1'b1;
		end else begin
			wg_z_r1   <= wg_z;
			wg_z_r2   <= wg_z_r1;
			wg_z_r3   <= wg_z_r2;
			lanes_p_r <= lanes_p_w;
			lanes_r   <= lanes;
			hi_nz_r   <= |lanes[23:9];
			lmask_r   <= lmask_w;
			nw        <= nw_nxt;
			nw_m1_r   <= nw_m1_w;
			nw_nz_r   <= |nw_nxt;
		end
	end
	reg mine_wg_r;
	wire mine_wg = mine_wg_r;
	wire [15:0] id_x1, id_y1, id_z1;
	wire ix_co_unused, iy_co_unused, iz_co_unused;
	am_add #(.W(16)) u_idx1 (.a(id_x), .b(16'd0), .ci(1'b1), .s(id_x1), .co(ix_co_unused));
	am_add #(.W(16)) u_idy1 (.a(id_y), .b(16'd0), .ci(1'b1), .s(id_y1), .co(iy_co_unused));
	am_add #(.W(16)) u_idz1 (.a(id_z), .b(16'd0), .ci(1'b1), .s(id_z1), .co(iz_co_unused));
	wire id_x_last = (id_x == grid_x_m1);
	wire id_y_last = (id_y == grid_y_m1);
	wire id_z_last = (id_z == grid_z_m1);
	wire last_id = id_x_last && id_y_last && id_z_last;

	/* Free slots directly from registered 1-bit flags st_free_r. */
	wire [NWARPS-1:0] slot_free = st_free_r;
	wire any_free = |slot_free;
	wire [WARP_W-1:0] free_slot;
	wire [4:0] n_free;
	wire n_free_ge_nw;
	wire n_free_gt_frag;
	generate
		if (NWARPS == 4) begin : g_nfree4
			assign free_slot = slot_free[0] ? 2'd0 : slot_free[1] ? 2'd1 : slot_free[2] ? 2'd2 : 2'd3;
			assign n_free[0] = ^slot_free;
			assign n_free[1] = (slot_free[0] & slot_free[1]) ^ (slot_free[2] & slot_free[3]) ^
			                   ((slot_free[0] ^ slot_free[1]) & (slot_free[2] ^ slot_free[3]));
			assign n_free[2] = &slot_free;
			assign n_free[4:3] = 2'b00;
			wire [2:0] nf3 = n_free[2:0];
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
			end else begin : g_fs_gen
				reg [WARP_W-1:0] fs_r;
				integer fi;
				always @(*) begin
					fs_r = {WARP_W{1'b0}};
					for (fi = NWARPS - 1; fi >= 0; fi = fi - 1) begin
						if (slot_free[fi])
							fs_r = fi[WARP_W-1:0];
					end
				end
				assign free_slot = fs_r;
			end
			assign n_free_ge_nw   = ({1'b0, n_free} >= {2'b00, nw});
			assign n_free_gt_frag = ({27'd0, n_free} > FRAG_RESERVE);
		end
	endgenerate

	/* Register slot_free-derived allocation triggers. */
	reg [WARP_W-1:0] free_slot_r;
`ifdef CFG_HAS_STG
	reg [NWARPS-1:0] wg_slot_mask_r;
	reg [WARP_W-1:0] cs_slot_comb;
	integer csi;
	always @(*) begin
		cs_slot_comb = {WARP_W{1'b0}};
		for (csi = NWARPS - 1; csi >= 0; csi = csi - 1)
			if (wg_slot_mask_r[csi])
				cs_slot_comb = csi[WARP_W-1:0];
	end
	wire [WARP_W-1:0] cs_slot_w = cs_slot_comb;
`else
	wire [WARP_W-1:0] cs_slot_w = free_slot_r;
`endif
	reg any_free_r, n_free_ge_nw_r, n_free_gt_frag_r;
	reg alloc_cool_r;

	/* Grants (one outstanding per source); compute launches hold them off. */
	reg vl_wait, fl_wait;
	reg vl_gnt_r, fl_gnt_r;
	reg [WARP_W-1:0] vl_s, fl_s;
	(* shreg_extract = "no" *) reg [2*WARP_W-1:0] vl_s_info, fl_s_info;
	wire need_zero_lds = (ENABLE_ZERO_INIT_WG_MEM != 0) && zero_init_wg_r;
	wire zero_lds_ok   = !need_zero_lds || (zero_st == Z_DONE);
	wire cs_try_raw    = !sess_abort && cs_act && !launching && mine_wg && !alloc_cool_r && n_free_ge_nw_r;
	wire cs_try        = cs_try_raw && zero_lds_ok;
	wire cs_skip       = !sess_abort && cs_act && !launching && !mine_wg;
	wire cs_busy_blk   = !sess_abort && cs_act && mine_wg && !alloc_cool_r && n_free_ge_nw_r;
	wire fl_req_can    = !sess_abort && (HAS_GFX != 0) && fl_req && !fl_wait && !alloc_cool_r && any_free_r;
	wire vl_req_can    = !sess_abort && (HAS_GFX != 0) && vl_req && !vl_wait && (SHARED_PT != 0 ? 1'b1 : pt_ok) && !alloc_cool_r && n_free_gt_frag_r;
	wire fl_g          = fl_req_can && !launching && !cs_busy_blk;
	wire vl_g          = vl_req_can && !fl_req_can && !launching && !cs_busy_blk;
	wire any_fl_vl     = fl_g || vl_g;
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
			vl_avail_r <= !sess_abort && (HAS_GFX != 0) && !vl_wait && (SHARED_PT != 0 ? 1'b1 : pt_ok) &&
				!alloc_cool_r && n_free_gt_frag_r && !vl_g && !launching && !cs_try_raw;
			fl_avail_r <= !sess_abort && (HAS_GFX != 0) && !fl_wait && !alloc_cool_r && any_free_r && !fl_g && !launching && !cs_try_raw;
		end
	end
	assign vl_avail = vl_avail_r;
	assign fl_avail = fl_avail_r;

	/* Zero-init workgroup shared memory scrub FSM (before launching first warp of WG). */
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			zero_st <= Z_IDLE;
		end else if (sess_abort || !need_zero_lds) begin
			zero_st <= Z_IDLE;
		end else begin
			case (zero_st)
			Z_IDLE:  if (cs_try_raw) zero_st <= Z_PULSE;
			Z_PULSE: zero_st <= Z_WAIT;
			Z_WAIT:  if (!lds_scrub_busy) zero_st <= Z_DONE;
			Z_DONE:  if (cs_try || !cs_act) zero_st <= Z_IDLE;
			default: zero_st <= Z_IDLE;
			endcase
		end
	end
	assign lds_zero_scrub = (ENABLE_ZERO_INIT_WG_MEM != 0) && (zero_st == Z_PULSE) && !sess_abort;

	/* Initial EXEC: vertex/fragment go, else the next compute warp. */
	wire [31:0] lmask = lmask_r;	/* (1 << lanes_r[4:0]) - 1 */
	wire wl_ge32 = hi_nz || (q_lanes > wk);
	wire [31:0] cmask = wl_ge32 ? 32'hFFFFFFFF : lmask;
	assign init_mask     = vl_go ? vl_mask : cmask;
	wire cs_launch       = !sess_abort && launching && !vl_go && !fl_go && !alloc_cool_r && any_free_r;
	wire [1:0] cs_launch_info = {
		!sess_abort && launching_info_r[1] && !vl_go && !fl_go && !alloc_cool_r && any_free_r,
		!sess_abort && launching_info_r[0] && !vl_go && !fl_go && !alloc_cool_r && any_free_r
	};
	assign init_valid    = !sess_abort && (vl_go || cs_launch);
	assign init_warp     = vl_go ? vl_s : cs_slot_w;
	assign fl_init_valid = !sess_abort && fl_go;
	assign fl_init_warp  = fl_s;
	assign fl_init_mask  = fl_mask;

	/*
	 * The LDS is one RAM of the SU that every workgroup addresses from 0:
	 * with shared memory (GHCI_S_LDS_BYTES != 0) or zero-init enabled, a compute
	 * workgroup starts only when every warp slot is free, one workgroup in flight at a time.
	 * Reset as nonzero (the CP writes the state before each dispatch).
	 */
	reg lds_nz_r;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p)
			lds_nz_r <= 1'b1;
		else if (st_we && (st_idx == GHCI_S_LDS_BYTES))
			lds_nz_r <= (st_wdata != 32'd0);
	end
	wire n_free_ge_nw_nxt = n_free_ge_nw && (!(lds_nz_r || need_zero_lds) || (&slot_free));
	wire alloc_cool_nxt = cs_launch || fl_g || vl_g;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			free_slot_r      <= {WARP_W{1'b0}};
			free_slot_info_r <= {(2*WARP_W){1'b0}};
			any_free_r       <= 1'b1;
			n_free_ge_nw_r   <= 1'b1;
			n_free_gt_frag_r <= (NWARPS > FRAG_RESERVE);
			alloc_cool_r     <= 1'b0;
		end else begin
			free_slot_r      <= free_slot;
			free_slot_info_r <= {cs_slot_w, cs_slot_w};
			any_free_r       <= any_free;
			n_free_ge_nw_r   <= n_free_ge_nw_nxt;
			n_free_gt_frag_r <= n_free_gt_frag;
			alloc_cool_r     <= alloc_cool_nxt;
		end
	end

	/* Candidates: slots that are READY, out of gap, clean f_addr, and warp_ready from scoreboard */
	wire [NWARPS-1:0] w_faddr_dirty;
	reg [NWARPS-1:0] w_faddr_clean_r;
	wire [NWARPS-1:0] cand = st_rdy_r & gap_z_r & warp_ready & w_faddr_clean_r;
	genvar gc;

	/* Selection: GTO (Greedy-Then-Oldest) or Round-Robin */
	reg [WARP_W-1:0] rr;
	reg [NWARPS-1:0] rr_ge_r;
	reg [WARP_W-1:0] last_warp;
	reg [NWARPS-1:0] last_warp_oh;
	reg active_valid;
	reg hold_v;
	reg [WARP_W-1:0] hold_w;
	reg [NWARPS-1:0] hold_oh;

	wire [WARP_W-1:0] fsel;
	wire [NWARPS-1:0] fsel_oh;
	wire              fsel_v;

	generate
		if (GTO != 0 && NWARPS == 4) begin : g_sel_gto4
			/* Registered pairwise relative ages for GTO Oldest policy */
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
			wire s_active_live = active_valid && |(last_warp_oh & cand);
			wire s_use_fixed   = hold_v || s_active_live;
			wire w0_win = cand[0] && !(cand[3] && cmp03_r) && !(cand[1] && cmp01_r) && !(cand[2] && cmp02_r);
			wire w1_win = cand[1] && !(cand[3] && cmp13_r) && !(cand[0] && !cmp01_r) && !(cand[2] && cmp12_r);
			wire w2_win = cand[2] && !(cand[3] && cmp23_r) && !(cand[0] && !cmp02_r) && !(cand[1] && !cmp12_r);
			wire w3_win = cand[3] && !(cand[0] && !cmp03_r) && !(cand[1] && !cmp13_r) && !(cand[2] && !cmp23_r);
			wire [3:0] fix_oh  = hold_v ? hold_oh : last_warp_oh;
			wire [WARP_W-1:0] fixed_w = hold_v ? hold_w : last_warp;
			wire [3:0] gto_oh  = {w3_win, w2_win, w1_win, w0_win};
			assign fsel    = s_use_fixed ? fixed_w : {(!w0_win && !w1_win), (!w0_win && !w2_win)};
			assign fsel_v  = hold_v || (|cand);
			assign fsel_oh = s_use_fixed ? fix_oh : gto_oh;
		end else begin : g_sel_rr
			wire [NWARPS-1:0] cand_hi = cand & rr_ge_r;
			wire [NWARPS-1:0] win_lo_1h, win_hi_1h;
			assign win_lo_1h[0] = cand[0];
			assign win_hi_1h[0] = cand_hi[0];
			genvar grr, gpb;
			for (grr = 1; grr < NWARPS; grr = grr + 1) begin : g_pe
				assign win_lo_1h[grr] = cand[grr]    && !(|cand[grr-1:0]);
				assign win_hi_1h[grr] = cand_hi[grr] && !(|cand_hi[grr-1:0]);
			end
			wire [NWARPS-1:0] win_rr_1h = (|cand_hi) ? win_hi_1h : win_lo_1h;
			wire [NWARPS-1:0] s_foh     = hold_v ? hold_oh : win_rr_1h;
			assign fsel_oh = s_foh;
			for (gpb = 0; gpb < WARP_W; gpb = gpb + 1) begin : g_bin
				wire [NWARPS-1:0] bmask;
				for (grr = 0; grr < NWARPS; grr = grr + 1) begin : g_bm
					assign bmask[grr] = s_foh[grr] && grr[gpb];
				end
				assign fsel[gpb] = |bmask;
			end
			assign fsel_v = hold_v || (|cand);
		end
	endgenerate
	wire [NWARPS-1:0] next_rr_ge;
	assign next_rr_ge[0] = fsel_oh[NWARPS - 1];
	generate
		genvar gnge;
		for (gnge = 1; gnge < NWARPS; gnge = gnge + 1) begin : g_nrr_ge
			assign next_rr_ge[gnge] = fsel_oh[NWARPS - 1] || (|fsel_oh[gnge-1:0]);
		end
	endgenerate
	wire [159:0] q_info_out;
	reg [31:0] prim_id_slot [0:NWARPS-1];
	assign q_ext = {prim_id_slot[q_warp], wg_y, wg_x};
	genvar gqi;
	generate
		for (gqi = 0; gqi < 14; gqi = gqi + 1) begin : g_qinfo_sl
			localparam integer QB0 = gqi * 12;
			localparam integer QBW = (QB0 + 12 <= 160) ? 12 : (160 - QB0);
			wire [WARP_W-1:0] q_warp_in = USE_QW_REP ? q_warp_rep[((gqi * 4) / 14) * WARP_W +: WARP_W] : q_warp;
			wire [WARP_W-1:0] q_warp_sl = q_warp_in;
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
	assign q_info = q_info_out;

	/* Precompute and register fetch address per warp independently from selection */
	reg [NWARPS-1:0] st_fetch_fa_r, st_wc_fa_r;

	reg [NWARPS*32-1:0] w_f_addr_r;
	reg [NWARPS*32-1:0] w_f_addr_p8_r;
	reg [NWARPS*32-1:0] w_base_r;
	reg [NWARPS*2-1:0]  w_faddr_dirty_r;
	reg [NWARPS-1:0]    w_fa_cy_r;
	reg [NWARPS-1:0]    w_faddr_hi_cy_r, w_faddr_p8_cy_r;
	genvar g_fa;
	generate
		for (g_fa = 0; g_fa < NWARPS; g_fa = g_fa + 1) begin : g_faddr
			assign w_faddr_dirty[g_fa] = |w_faddr_dirty_r[g_fa*2 +: 2];

			/* +8 incrementer from registered w_f_addr_r (single CARRY8 chain) */
			wire [28:0] fa_x = w_f_addr_r[g_fa*32 + 3 +: 29];
			wire [28:0] p8_s;
			wire        p8_co_hi;
			am_add #(.W(29)) u_p8 (.a(fa_x), .b(29'd0), .ci(1'b1), .s(p8_s), .co(p8_co_hi));
			wire [31:0] w_f_addr_p8 = {p8_s, w_f_addr_r[g_fa*32 +: 3]};

			/* 2-cycle fetch-address compute (11b low on state 2, 21b high on state 1) */
			wire [7:0]  fa_lo8_s;
			wire        fa_lo11_co;
			am_add #(.W(8)) u_fa_lo (
				.a(w_base_r[g_fa*32 + 3 +: 8]),
				.b(pc[g_fa*16 +: 8]),
				.ci(1'b0),
				.s(fa_lo8_s),
				.co(fa_lo11_co)
			);
			wire [10:0] fa_lo11_s = {fa_lo8_s, w_base_r[g_fa*32 +: 3]};

			wire [20:0] fa_hi21_s;
			wire        fa_co_hi;
			am_add #(.W(21)) u_fa_hi (
				.a(w_base_r[g_fa*32 + 11 +: 21]),
				.b({13'd0, pc[g_fa*16 + 8 +: 8]}),
				.ci(w_fa_cy_r[g_fa]),
				.s(fa_hi21_s),
				.co(fa_co_hi)
			);

			wire [1:0] fa_d_cur = w_faddr_dirty_r[g_fa*2 +: 2];
			wire fs_hit = (cs_slot_w == g_fa[WARP_W-1:0]);
			wire fa_any = (cs_launch && fs_hit) || (any_fl_vl && (free_slot_r == g_fa[WARP_W-1:0]));
			wire fa_cs  = cs_launch && fs_hit;
			wire fa_fl  = fl_g && fs_hit;
			wire fa_wc  = st_wc_fa_r[g_fa] && wc_valid && (wc_warp == g_fa[WARP_W-1:0]);
			wire fa_ft  = st_fetch_fa_r[g_fa] && fb_valid &&
				(fb_warp == g_fa[WARP_W-1:0]) && (fb_kind == 2'd0);
			wire [31:0] fa_go_base = fa_cs ? cs_base : (fa_fl ? fs_base : vs_base);
			wire nxt_fa_clean = fa_any || (!fa_wc && (fa_d_cur != 2'd2));

			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					w_f_addr_r[g_fa*32 +: 32]    <= 32'd0;
					w_f_addr_p8_r[g_fa*32 +: 32] <= 32'd0;
					w_base_r[g_fa*32 +: 32]      <= 32'd0;
					w_faddr_dirty_r[g_fa*2 +: 2] <= 2'd0;
					w_fa_cy_r[g_fa]              <= 1'b0;
					w_faddr_hi_cy_r[g_fa]        <= 1'b0;
					w_faddr_p8_cy_r[g_fa]        <= 1'b0;
					w_faddr_clean_r[g_fa]        <= 1'b1;
				end else if (sess_abort) begin
					w_faddr_dirty_r[g_fa*2 +: 2] <= 2'd0;
					w_faddr_clean_r[g_fa]        <= 1'b1;
				end else begin
					w_f_addr_p8_r[g_fa*32 +: 32] <= w_f_addr_p8;
					w_faddr_p8_cy_r[g_fa]        <= w_faddr_hi_cy_r[g_fa] ^ p8_co_hi;
					if (fa_any) begin
						w_base_r[g_fa*32 +: 32]   <= fa_go_base;
						w_f_addr_r[g_fa*32 +: 32] <= fa_go_base;
						w_faddr_hi_cy_r[g_fa]     <= 1'b0;
					end else if (!fa_wc) begin
						if (fa_d_cur == 2'd2) begin
							w_f_addr_r[g_fa*32 +: 11] <= fa_lo11_s;
						end else if (fa_d_cur == 2'd1) begin
							w_f_addr_r[g_fa*32 + 11 +: 21] <= fa_hi21_s;
							w_faddr_hi_cy_r[g_fa]          <= fa_co_hi;
						end else if (fa_ft) begin
							w_f_addr_r[g_fa*32 +: 32] <= w_f_addr_p8_r[g_fa*32 +: 32];
							w_faddr_hi_cy_r[g_fa]     <= w_faddr_p8_cy_r[g_fa];
						end
					end

					w_faddr_clean_r[g_fa] <= nxt_fa_clean;
					if (fa_any) begin
						w_faddr_dirty_r[g_fa*2 +: 2] <= 2'd0;
					end else if (fa_wc) begin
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

	assign f_valid = !sess_abort && fsel_v;
	assign f_warp  = fsel;
	reg [15:0] f_pc_oh;
	reg [31:0] f_addr_oh;
	integer gfo;
	always @(*) begin
		f_pc_oh   = 16'd0;
		f_addr_oh = 32'd0;
		for (gfo = 0; gfo < NWARPS; gfo = gfo + 1) begin
			if (fsel_oh[gfo]) begin
				f_pc_oh   = f_pc_oh   | pc[gfo*16 +: 16];
				f_addr_oh = f_addr_oh | w_f_addr_r[gfo*32 +: 32];
			end
		end
	end
	assign f_pc      = f_pc_oh;
	assign f_addr    = f_addr_oh;
	assign f_addr_cy = w_faddr_hi_cy_r[f_warp];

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
	wire [NWARPS-1:0] w_bar_blk;
	generate
		for (gc = 0; gc < NWARPS; gc = gc + 1) begin : g_bar_blk
			assign w_bar_blk[gc] = (info[gc*160 + ATG_WI_KIND +: 2] == K_COMP) &&
				!st_free_r[gc] && (st[gc*3 +: 3] != S_BAR) && (st[gc*3 +: 3] != S_ENDED);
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

	assign busy = cs_act || launching || (!(&slot_free)) || (zero_st != Z_IDLE);
	assign cs_is_mesh_act = cs_is_mesh;

	wire [15:0] wg_id_x_sum, wg_id_y_sum, wg_id_z_sum;
	wire wg_bx_co_unused, wg_by_co_unused, wg_bz_co_unused;
	am_add #(.W(16)) u_wg_bx (.a(id_x), .b(base_gx_r), .ci(1'b0), .s(wg_id_x_sum), .co(wg_bx_co_unused));
	am_add #(.W(16)) u_wg_by (.a(id_y), .b(base_gy_r), .ci(1'b0), .s(wg_id_y_sum), .co(wg_by_co_unused));
	am_add #(.W(16)) u_wg_bz (.a(id_z), .b(base_gz_r), .ci(1'b0), .s(wg_id_z_sum), .co(wg_bz_co_unused));
	wire [15:0] wg_id_x = (ENABLE_DISPATCH_BASE != 0) ? wg_id_x_sum : id_x;
	wire [15:0] wg_id_y = (ENABLE_DISPATCH_BASE != 0) ? wg_id_y_sum : id_y;
	wire [15:0] wg_id_z = (ENABLE_DISPATCH_BASE != 0) ? wg_id_z_sum : id_z;

	wire [159:0] wi_vl = wi(48'd0, 48'd0, 8'd0, K_VERT, 1'b0, 16'd0, vl_mask);
	wire [159:0] wi_fl = wi(48'd0, 48'd0, 8'd0, K_FRAG, fl_info[48], fl_info[47:32], fl_info[31:0]);
	wire [159:0] wi_cs = wi({wg_id_z, wg_id_y, wg_id_x}, {grid_z, grid_y, grid_x}, {wk[2:0], 5'd0}, K_COMP, 1'b0, 16'd0, cmask);
	genvar gwi, gws;
	generate
	for (gwi = 0; gwi < NWARPS; gwi = gwi + 1) begin : g_info_w
		wire [1:0] vl_we_g, fl_we_g, cs_we_g;
		genvar gwe;
		for (gwe = 0; gwe < 2; gwe = gwe + 1) begin : g_we_buf
			assign vl_we_g[gwe] = vl_go && (vl_s_info[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0]);
			assign fl_we_g[gwe] = fl_go && (fl_s_info[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0]);
			assign cs_we_g[gwe] = cs_launch_info[gwe] && (free_slot_info_r[gwe*WARP_W +: WARP_W] == gwi[WARP_W-1:0]);
		end
		for (gws = 0; gws < 2; gws = gws + 1) begin : g_info_sl
			(* shreg_extract = "no" *) reg [79:0] info_sl_r;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p)
					info_sl_r <= 80'd0;
				else if (cs_we_g[gws])
					info_sl_r <= wi_cs[gws*80 +: 80];
				else if (fl_we_g[gws])
					info_sl_r <= wi_fl[gws*80 +: 80];
				else if (vl_we_g[gws])
					info_sl_r <= wi_vl[gws*80 +: 80];
			end
			assign info[gwi*160 + gws*80 +: 80] = info_sl_r;
		end
	end
	endgenerate

	/* Level-pinned state transitions per warp (direct rdy/rof bypasses 3-bit equality) */
	wire [NWARPS-1:0] s_rdy_free;
	wire [NWARPS-1:0] s_alloc_free;
	wire [NWARPS-1:0] take_free_v;
	wire [NWARPS*3-1:0] nxt_st_nonfree;
	wire [NWARPS-1:0] nf_rdy_v, nf_rof_v;
	wire [2:0] wc_nxt_op_w = (wc_op == 2'd3) ? S_FREE : (wc_op == 2'd1) ? S_ENDED : (wc_op == 2'd2) ? S_BAR : S_READY;
	wire       wc_op_is_0  = (wc_op == 2'd0);
	wire       wc_op_is_3  = (wc_op == 2'd3);
	wire [NWARPS-1:0] wc_mine_free_v;
	generate
		for (gc = 0; gc < NWARPS; gc = gc + 1) begin : g_nxt_st
			wire fs_hit_gc = (free_slot_r == gc[WARP_W-1:0]);
			wire cs_hit_gc = (cs_slot_w == gc[WARP_W-1:0]);
			wire vl_hit_gc = vl_go && (vl_s == gc[WARP_W-1:0]);
			wire fl_hit_gc = fl_go && (fl_s == gc[WARP_W-1:0]);
			assign s_rdy_free[gc] = (cs_launch && cs_hit_gc) || vl_hit_gc || fl_hit_gc;
			assign s_alloc_free[gc] = !s_rdy_free[gc] && (fl_g || vl_g) && fs_hit_gc;
			assign take_free_v[gc] = (cs_launch && cs_hit_gc) || ((fl_g || vl_g) && fs_hit_gc) || vl_hit_gc || fl_hit_gc;

			wire [2:0] cur_st = st[gc*3 +: 3];
			wire is_vl_or_fl = vl_hit_gc || fl_hit_gc;
			wire is_fb_mine  = fb_valid && (fb_warp == gc[WARP_W-1:0]);
			wire is_wc_mine  = wc_valid && (wc_warp == gc[WARP_W-1:0]);
			assign wc_mine_free_v[gc] = is_wc_mine && wc_op_is_3;
			wire rdy_from_other =
				((cur_st == S_ALLOC)  && is_vl_or_fl) ||
				((cur_st == S_FETCH)  && is_fb_mine && ((fb_kind == 2'd0) || ((fb_kind != 2'd1) && wake[gc]))) ||
				((cur_st == S_REPLAY) && wake[gc]) ||
				((cur_st == S_WC)     && is_wc_mine && wc_op_is_0) ||
				((cur_st == S_BAR)    && bar_go[gc]);
			assign nf_rdy_v[gc] = st_rdy_r[gc] ? !(f_ready && fsel_oh[gc]) : rdy_from_other;
			assign nf_rof_v[gc] = st_rdy_r[gc] || ((cur_st == S_FETCH) && !is_fb_mine) || rdy_from_other;

			wire st_is_alloc  = (cur_st == S_ALLOC);
			wire st_is_fetch  = (cur_st == S_FETCH);
			wire st_is_replay = (cur_st == S_REPLAY);
			wire st_is_wc     = (cur_st == S_WC);
			wire st_is_bar    = (cur_st == S_BAR);
			wire st_is_ended  = (cur_st == S_ENDED);
			wire [2:0] alloc_nxt  = {1'b0, is_vl_or_fl, ~is_vl_or_fl};
			wire [2:0] fetch_nxt  = is_fb_mine ? ((fb_kind == 2'd0) ? S_READY : (fb_kind == 2'd1) ? S_WC : (wake[gc] ? S_READY : S_REPLAY)) : S_FETCH;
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
			wire f_go_gc = f_ready && fsel_oh[gc];
			assign nxt_st_nonfree[gc*3 + 0] = st_rdy_r[gc] ? f_go_gc : nf_st_nonrdy[0];
			assign nxt_st_nonfree[gc*3 + 1] = st_rdy_r[gc] ? 1'b1    : nf_st_nonrdy[1];
			assign nxt_st_nonfree[gc*3 + 2] = st_rdy_r[gc] ? 1'b0    : nf_st_nonrdy[2];
		end
	endgenerate

	reg wk_is_last_r;
	wire cs_adv_id = cs_skip || (cs_launch && wk_is_last_r);
	wire cs_launch_wk = cs_launch && wk_is_last_r;
	wire up_rr_ce = fsel_v && f_ready;
	wire rot_step_en = cs_try || cs_skip;
	wire nxt_mine_wg = rot_last ? (SU_INDEX == 32'd0) : ({24'd0, rot1[7:0]} == SU_INDEX);

	wire [NWARPS*3-1:0] nxt_st_v;
	wire [NWARPS-1:0] nxt_free_v, nxt_rdy_v, nxt_gz_v, nxt_fetch_v, nxt_wc_v;
	generate
		for (gc = 0; gc < NWARPS; gc = gc + 1) begin : g_nxt_vec
			assign nxt_gz_v[gc] = (fsel_v && f_ready && fsel_oh[gc]) ? (GAP_INIT == {GAP_W{1'b0}}) :
				(!gap_z_r[gc]) ? (gap[gc*GAP_W +: GAP_W] == 3'd1) : gap_z_r[gc];
			assign nxt_st_v[gc*3 +: 3] = st_free_r[gc] ? {1'b0, s_rdy_free[gc], s_alloc_free[gc]} : nxt_st_nonfree[gc*3 +: 3];
			assign nxt_free_v[gc] = (st_free_r[gc] && !take_free_v[gc]) ||
				((st[gc*3 +: 3] == S_WC) && wc_mine_free_v[gc]) ||
				((st[gc*3 +: 3] == S_ENDED) && xr_valid && (xr_warp == gc[WARP_W-1:0]));
			assign nxt_rdy_v[gc] = st_free_r[gc] ? s_rdy_free[gc] : nf_rdy_v[gc];
			assign nxt_fetch_v[gc] = st_free_r[gc] ? 1'b0 :
				(st_rdy_r[gc] ? (f_ready && fsel_oh[gc]) :
				(st_fetch_fa_r[gc] && !(fb_valid && (fb_warp == gc[WARP_W-1:0]))));
			assign nxt_wc_v[gc] = st_free_r[gc] ? 1'b0 :
				(!st_rdy_r[gc] && ((st_fetch_fa_r[gc] && fb_valid && (fb_warp == gc[WARP_W-1:0]) && (fb_kind == 2'd1)) ||
				(st_wc_fa_r[gc] && !(wc_valid && (wc_warp == gc[WARP_W-1:0])))));
		end
	endgenerate

	integer w;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st            <= {NWARPS{S_FREE}};
			st_free_r     <= {NWARPS{1'b1}};
			st_fetch_fa_r <= {NWARPS{1'b0}};
			st_wc_fa_r    <= {NWARPS{1'b0}};
			st_rdy_r      <= {NWARPS{1'b0}};
			st_rof_r      <= {NWARPS{1'b0}};
			gap           <= {(NWARPS*GAP_W){1'b0}};
			gap_z_r       <= {NWARPS{1'b1}};
			tag           <= {(NWARPS*4){1'b0}};
			{rr, hold_v, hold_w} <= {(2*WARP_W+1){1'b0}};
			rr_ge_r       <= {NWARPS{1'b1}};
			hold_oh       <= {{(NWARPS-1){1'b0}}, 1'b1};
			last_warp     <= {WARP_W{1'b0}};
			last_warp_oh  <= {{(NWARPS-1){1'b0}}, 1'b1};
			active_valid  <= 1'b0;
			{vl_wait, fl_wait, vl_s, fl_s} <= {(2*WARP_W+2){1'b0}};
			vl_s_info     <= {(2*WARP_W){1'b0}};
			fl_s_info     <= {(2*WARP_W){1'b0}};
			{vl_gnt_r, fl_gnt_r} <= 2'b00;
			{cs_act, cs_is_mesh, launching} <= 3'b000;
			launching_info_r <= 2'd0;
			{id_x, id_y, id_z} <= 48'd0;
			rot           <= 8'd0;
			rot_last_r    <= (NSU_M1 == 32'd0);
			mine_wg_r     <= (SU_INDEX == 32'd0);
			wg_tag        <= 4'd0;
			wk            <= 4'd0;
			wk_is_last_r  <= 1'b1;
`ifdef CFG_HAS_STG
			wg_done       <= 1'b0;
			wg_slot_mask_r <= {NWARPS{1'b0}};
`endif
		end else if (sess_abort) begin
			for (w = 0; w < NWARPS; w = w + 1) begin
				gap[w*GAP_W +: GAP_W] <= {GAP_W{1'b0}};
				gap_z_r[w]       <= 1'b1;
				st_fetch_fa_r[w] <= 1'b0;
				st_wc_fa_r[w]    <= 1'b0;
				st_rdy_r[w]      <= 1'b0;
				st_rof_r[w]      <= 1'b0;
				if (st_free_r[w] || !abort_drain_busy) begin
					st[(w)*3 +: 3] <= S_FREE;
					st_free_r[w]   <= 1'b1;
				end else begin
					st[(w)*3 +: 3] <= S_ENDED;
					st_free_r[w]   <= 1'b0;
				end
			end
			hold_v           <= 1'b0;
			active_valid     <= 1'b0;
			vl_wait          <= 1'b0;
			fl_wait          <= 1'b0;
			vl_gnt_r         <= 1'b0;
			fl_gnt_r         <= 1'b0;
			cs_act           <= 1'b0;
			cs_is_mesh       <= 1'b0;
			launching        <= 1'b0;
			launching_info_r <= 2'd0;
`ifdef CFG_HAS_STG
			wg_done          <= 1'b0;
			wg_slot_mask_r   <= {NWARPS{1'b0}};
`endif
		end else begin
			for (w = 0; w < NWARPS; w = w + 1) begin
				if (fsel_v && f_ready && fsel_oh[w])
					gap[w*GAP_W +: GAP_W] <= GAP_INIT;
				else if (!gap_z_r[w])
					gap[w*GAP_W +: GAP_W] <= gap_m1[w*GAP_W +: GAP_W];
				gap_z_r[w]       <= nxt_gz_v[w];
				st[w*3 +: 3]     <= nxt_st_v[w*3 +: 3];
				st_free_r[w]     <= nxt_free_v[w];
				st_fetch_fa_r[w] <= nxt_fetch_v[w];
				st_wc_fa_r[w]    <= nxt_wc_v[w];
				st_rdy_r[w]      <= nxt_rdy_v[w];
				st_rof_r[w]      <= st_free_r[w] ? s_rdy_free[w] : nf_rof_v[w];

				if (st_free_r[w])
					tag[w*4 +: 4] <= wg_tag;
			end
			hold_v  <= fsel_v && !f_ready;
			hold_w  <= fsel;
			hold_oh <= fsel_oh;
			if (up_rr_ce) begin
				rr           <= rr_next;
				rr_ge_r      <= next_rr_ge;
				last_warp    <= fsel;
				last_warp_oh <= fsel_oh;
				active_valid <= 1'b1;
			end
			/* Vertex and fragment slots. */
			vl_gnt_r <= vl_g;
			fl_gnt_r <= fl_g;
			if (vl_g) begin
				vl_s      <= free_slot_r;
				vl_s_info <= {free_slot_r, free_slot_r};
				vl_wait   <= 1'b1;
			end
			if (fl_g) begin
				fl_s      <= free_slot_r;
				fl_s_info <= {free_slot_r, free_slot_r};
				fl_wait   <= 1'b1;
			end
			if (vl_go)
				vl_wait <= 1'b0;
			if (fl_go)
				fl_wait <= 1'b0;
			/* Compute. */
`ifdef CFG_HAS_STG
			wg_done <= 1'b0;
			if (wg_valid && !cs_act) begin
				cs_act     <= 1'b1;
				cs_is_mesh <= wg_mesh;
				{id_z, id_y, id_x} <= wg_id;
				wg_slot_mask_r <= wg_slot_mask;
				rot        <= 8'd0;
				rot_last_r <= 1'b1;
				mine_wg_r  <= 1'b1;
			end
`else
			if (cs_kick && !cs_act) begin
				cs_act     <= 1'b1;
				cs_is_mesh <= cs_mesh;
				{id_x, id_y, id_z} <= 48'd0;
				rot        <= 8'd0;
				rot_last_r <= (NSU_M1 == 32'd0);
				mine_wg_r  <= (SU_INDEX == 32'd0);
			end
`endif
			if (cs_try) begin
				launching        <= 1'b1;
				launching_info_r <= 2'b11;
				wk               <= 4'd0;
				wk_is_last_r     <= (nw == 4'd1);
			end
`ifndef CFG_HAS_STG
			if (rot_step_en) begin
				rot        <= rot_last ? 8'd0 : rot1[7:0];
				rot_last_r <= rot_last ? (NSU_M1 == 32'd0) : ({23'd0, rot1} == NSU_M1);
				mine_wg_r  <= nxt_mine_wg;
				if (last_id)
					cs_act <= 1'b0;
			end
			if (cs_adv_id) id_x <= id_x_last ? 16'd0 : id_x1;
			if (cs_adv_id && id_x_last) id_y <= id_y_last ? 16'd0 : id_y1;
			if (cs_adv_id && id_x_last && id_y_last) id_z <= id_z1;
`endif
			if (cs_launch) begin
				wk           <= wk1;
				wk_is_last_r <= nw_nz_r && (wk1 == nw_m1_r);
`ifdef CFG_HAS_STG
				wg_slot_mask_r[cs_slot_w] <= 1'b0;
`endif
			end
			if (cs_launch_wk) begin
				launching        <= 1'b0;
				launching_info_r <= 2'b00;
				wg_tag           <= tag1;
`ifdef CFG_HAS_STG
				cs_act           <= 1'b0;
				wg_done          <= 1'b1;
`endif
			end
		end
	end

	genvar gwp;
	generate
		for (gwp = 0; gwp < NWARPS; gwp = gwp + 1) begin : g_pc_ctrl
			wire clr_pc   = (st_free_r[gwp] || (st[gwp*3 +: 3] == S_ALLOC));
			wire fetch_pc = st_fetch_fa_r[gwp] && fb_valid && (fb_warp == gwp[WARP_W-1:0]) && (fb_kind == 2'd0);
			wire wc_pc_en = st_wc_fa_r[gwp] && wc_valid && (wc_warp == gwp[WARP_W-1:0]);
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					pc[gwp*16 +: 16] <= 16'd0;
				end else begin
					if (clr_pc)
						pc[gwp*16 +: 16] <= 16'd0;
					else if (fetch_pc)
						pc[gwp*16 +: 16] <= pc_p1[gwp*16 +: 16];
					else if (wc_pc_en)
						pc[gwp*16 +: 16] <= wc_pc;
				end
			end
		end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin : g_prim_rst
			integer gp_i;
			for (gp_i = 0; gp_i < NWARPS; gp_i = gp_i + 1)
				prim_id_slot[gp_i] <= 32'd0;
		end else if (fl_go) begin
			prim_id_slot[fl_s] <= fl_info[92:61];
		end
	end

	wire unused_ok = &{1'b0, fl_info[95:93], fl_info[60:49], lds_scrub_busy,
		wg_bx_co_unused, wg_by_co_unused, wg_bz_co_unused,
		base_gx_r, base_gy_r, base_gz_r, zero_init_wg_r,
		wk[3], lanes_xy[17:16], lanes_r[23:9], rot1[8],
		wdata_m1_bo_unused, ix_co_unused, iy_co_unused, iz_co_unused,
		rot_co_unused, rr, pt_ok, (NSU != 0),
		w_faddr_dirty, st_rof_r, last_warp, last_warp_oh, active_valid, hold_w};
endmodule

`default_nettype wire
