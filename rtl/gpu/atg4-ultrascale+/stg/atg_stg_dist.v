/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_stg_dist: STG Distributor at the FPC end of the STG Fabric (spec/atg4.md §8.10).
 *
 * - Tracks free vertex/fragment warp slots per STC (up to 4 STCs).
 * - Enforces FRAG_RESERVE on STC 0 so vertex warps cannot starve fragments.
 * - Grants Link (1) and Link (2) requests immediately when any STC has a free
 *   slot (no round-trip grant latency) and streams beats onto Lanes 1 & 2.
 * - Tracks STG busy from kick entry until the far-end status lane reports idle.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_stg_dist #(
	parameter NSTC = 2,
	parameter NWARPS = 4,
	parameter WARP_W = (NWARPS <= 2) ? 1 : ((NWARPS <= 4) ? 2 : 3),
	parameter FRAG_RESERVE = 1,
	parameter NPHYS = 4,
	parameter BEAT_W = 32
) (
	input wire clk,
	input wire rst_n,

	/* Link (1): Vertex warps from VF */
	input wire vl_req,
	output wire vl_gnt,
	output wire [WARP_W-1:0] vl_slot,
	output wire [7:0] vl_ptbase,
	output wire vl_avail,
	input wire vl_we,
	input wire [5:0] vl_reg,
	input wire [4:0] vl_lane,
	input wire [NPHYS-1:0] vl_lmask,
	input wire [BEAT_W-1:0] vl_data,
	input wire vl_go,
	input wire [31:0] vl_mask,
	input wire [7:0] vl_go_ptbase,

	/* Link (2): Fragment warps from RX */
	input wire fl_req,
	output wire fl_gnt,
	output wire [WARP_W-1:0] fl_slot,
	output wire fl_avail,
	input wire fl_we,
	input wire [5:0] fl_reg,
	input wire [4:0] fl_lane,
	input wire [NPHYS-1:0] fl_lmask,
	input wire [BEAT_W-1:0] fl_data,
	input wire fl_pw_we,
	input wire [11:0] fl_pw_addr,
	input wire [3:0] fl_pw_wmask,
	input wire [127:0] fl_pw_data,
	input wire fl_go,
	input wire [31:0] fl_mask,
	input wire [95:0] fl_info,

	/* Control from CP */
	input wire sess_abort,
	input wire st_we,
	input wire [9:0] st_idx,
	input wire [31:0] st_wdata,
	input wire cs_kick,
	input wire cs_mesh,
	input wire lc_kick,
	input wire [15:0] chunk_gx,
	input wire [15:0] chunk_gy,
	input wire [15:0] chunk_gz,
	input wire [15:0] chunk_cnt,
	output wire dist_cs_act,

	/* Lane 7 WG dispatch out (to node 0) */
	output reg l7_wg_valid,
	output reg [1:0] l7_wg_stc,
	output reg l7_wg_mesh,
	output reg [47:0] l7_wg_id,
	output reg [NWARPS-1:0] l7_wg_slot_mask,

	/* Lane 1 out (to node 0) */
	output reg l1_valid,
	output reg [1:0] l1_stc,
	output reg [WARP_W-1:0] l1_slot,
	output reg l1_we,
	output reg [5:0] l1_reg,
	output reg [4:0] l1_lane,
	output reg [NPHYS-1:0] l1_lmask,
	output reg [BEAT_W-1:0] l1_data,
	output reg l1_go,
	output reg [31:0] l1_mask,
	output reg [7:0] l1_ptbase,

	/* Lane 2 out (to node 0) */
	output reg l2_valid,
	output reg [1:0] l2_stc,
	output reg [WARP_W-1:0] l2_slot,
	output reg l2_we,
	output reg [5:0] l2_reg,
	output reg [4:0] l2_lane,
	output reg [NPHYS-1:0] l2_lmask,
	output reg [BEAT_W-1:0] l2_data,
	output reg l2_pw_we,
	output reg [11:0] l2_pw_addr,
	output reg [3:0] l2_pw_wmask,
	output reg [127:0] l2_pw_data,
	output reg l2_go,
	output reg [31:0] l2_mask,
	output reg [95:0] l2_info,

	/* Lane 8 in (status / slot returns from node 0) */
	input wire l8_ret_valid,
	input wire [1:0] l8_ret_stc,
	input wire [WARP_W-1:0] l8_ret_slot,
	input wire l8_wg_done_valid,
	input wire [1:0] l8_wg_done_stc,
	input wire l8_busy,

	output wire stg_busy
);
`include "ghci_regs.vh"
`include "atg1_regs.vh"
	localparam CNT_W = WARP_W + 1;
	localparam [8:0] S_ZERO_INIT_WG = 9'h1F8;
	/* Per-STC warp slot bitmasks (1 = free) */
	reg [NWARPS-1:0] slot_free [0:NSTC-1];
	reg [WARP_W:0]   free_cnt  [0:NSTC-1];
	reg [NSTC-1:0]   wg_busy;
	reg              lds_nz_r, zero_init_wg_r, gfx_active_r;
	reg [2:0]        wg_calc_cnt;

	/* Snooped grid & workgroup size for STG workgroup distribution (§8.5, §8.10) */
	reg [7:0]  wg_x, wg_y, wg_z;
	reg [15:0] grid_x, grid_y, grid_z;
	wire [8:0] wg_x_eff = (wg_x == 8'd0) ? 9'd256 : {1'b0, wg_x};
	wire [8:0] wg_y_eff = (wg_y == 8'd0) ? 9'd256 : {1'b0, wg_y};
	wire [17:0] wg_lanes_xy;
	wire [23:0] wg_lanes_w;
	reg [7:0] wg_z_r1, wg_z_r2, wg_z_r3;
	reg [23:0] wg_lanes_r;
	am_mul_us #(.AW(9),  .BW(9), .LAT(3)) u_wg_lxy   (.clk(clk), .en(1'b1), .a(wg_x_eff),          .b(wg_y_eff), .p(wg_lanes_xy));
	am_mul_us #(.AW(16), .BW(8), .LAT(2)) u_wg_lanes (.clk(clk), .en(1'b1), .a(wg_lanes_xy[15:0]), .b(wg_z_r3),  .p(wg_lanes_w));

	wire [3:0] wg_ql = wg_lanes_r[8:5];
	wire       wg_rz = |wg_lanes_r[4:0];
	wire       wg_hz = |wg_lanes_r[23:9];
	wire [3:0] wg_qp1 = {wg_ql[3] ^ (&wg_ql[2:0]), wg_ql[2] ^ (&wg_ql[1:0]), wg_ql[1] ^ wg_ql[0], ~wg_ql[0]};
	wire [4:0] wg_nc  = wg_rz ? (wg_ql == 4'hF ? 5'd16 : {1'b0, wg_qp1}) : {1'b0, wg_ql};
	wire       wg_ovf = wg_hz || ({27'd0, wg_nc} > NWARPS);
	wire [4:0] wg_nw_nxt = wg_ovf ? NWARPS[4:0] : (wg_nc == 5'd0 ? 5'd1 : wg_nc);
	reg  [4:0] wg_nw;

	reg        cs_act, cs_is_mesh_r, chunk_mode_r;
	reg [15:0] gx, gy, gz, chunk_rem;
	wire [15:0] gx_p1, gy_p1, gz_p1, chunk_rem_m1;
	wire [2:0] g_co_unused;
	wire       chunk_rem_bo_unused;
	am_add #(.W(16)) u_gx_p1 (.a(gx), .b(16'd0), .ci(1'b1), .s(gx_p1), .co(g_co_unused[0]));
	am_add #(.W(16)) u_gy_p1 (.a(gy), .b(16'd0), .ci(1'b1), .s(gy_p1), .co(g_co_unused[1]));
	am_add #(.W(16)) u_gz_p1 (.a(gz), .b(16'd0), .ci(1'b1), .s(gz_p1), .co(g_co_unused[2]));
	am_sub #(.W(16)) u_chunk_rem_m1 (.a(chunk_rem), .b(16'd1), .bi(1'b0), .d(chunk_rem_m1), .bo(chunk_rem_bo_unused));
	wire grid_zero = (grid_x == 16'd0) || (grid_y == 16'd0) || (grid_z == 16'd0);
	wire gx_last = (gx_p1 == grid_x);
	wire gy_last = (gy_p1 == grid_y);
	wire gz_last = (gz_p1 == grid_z);
	wire wg_grid_last = gx_last && gy_last && gz_last;
	wire wg_chunk_last = chunk_mode_r ? (chunk_rem == 16'd1) : wg_grid_last;
	assign dist_cs_act = cs_act;

	reg [1:0] v_cur_stc, f_cur_stc;
	reg [WARP_W-1:0] v_cur_slot, f_cur_slot;

	/* Combinational availability per STC */
	wire [NSTC-1:0] v_stc_ok, f_stc_ok, wg_stc_ok;
	wire [NSTC*WARP_W-1:0] stc_first_slot_flat;
	genvar gs;
	wire [WARP_W:0] free_cnt_nxt [0:NSTC-1];
	wire [NSTC-1:0] free_cnt_co;
	generate
	for (gs = 0; gs < NSTC; gs = gs + 1) begin : g_avail
		localparam [WARP_W:0] V_MIN = (gs == 0) ? FRAG_RESERVE[WARP_W:0] : {(WARP_W+1){1'b0}};
		wire take_v_w  = vl_gnt && (v_pick_stc == gs[1:0]);
		wire take_f_w  = fl_gnt && (f_pick_stc == gs[1:0]);
		wire take_wg_w = wg_fire && (wg_pick_stc == gs[1:0]);
		wire ret_s_w   = l8_ret_valid && (l8_ret_stc == gs[1:0]);
		wire [NWARPS-1:0] sf_gs = slot_free[gs];
		reg [WARP_W-1:0] first_slot_gs;
		integer wj;
		always @(*) begin
			first_slot_gs = {WARP_W{1'b0}};
			for (wj = NWARPS - 1; wj >= 0; wj = wj - 1)
				if (sf_gs[wj])
					first_slot_gs = wj[WARP_W-1:0];
		end
		assign stc_first_slot_flat[gs*WARP_W +: WARP_W] = first_slot_gs;

		reg [WARP_W:0] delta_vf, delta_w;
		wire [CNT_W-1:0] wg_nw_cnt = wg_nw[CNT_W-1:0];
		wire [CNT_W-1:0] wg_nw_neg;
		wire wg_neg_co;
		am_sub #(.W(CNT_W)) u_wg_neg (.a({CNT_W{1'b0}}), .b(wg_nw_cnt), .bi(1'b0), .d(wg_nw_neg), .bo(wg_neg_co));
		always @(*) begin
			case ({take_v_w, take_f_w, ret_s_w})
			3'b110:  delta_vf = {{(WARP_W-1){1'b1}}, 2'b10}; /* -2 */
			3'b100,
			3'b010,
			3'b111:  delta_vf = {CNT_W{1'b1}};               /* -1 */
			3'b001:  delta_vf = {{WARP_W{1'b0}}, 1'b1};      /* +1 */
			default: delta_vf = {CNT_W{1'b0}};               /*  0 */
			endcase
		end
		am_add #(.W(CNT_W)) u_delta_wg (
			.a(delta_vf), .b(take_wg_w ? wg_nw_neg : {CNT_W{1'b0}}), .ci(1'b0),
			.s(delta_w), .co()
		);
		am_add #(.W(CNT_W)) u_cnt_add (
			.a(free_cnt[gs]), .b(delta_w), .ci(1'b0),
			.s(free_cnt_nxt[gs]), .co(free_cnt_co[gs])
		);
		wire [CNT_W:0] wg_req_cnt;
		wire wg_req_co;
		am_add #(.W(CNT_W+1)) u_wg_req (
			.a({1'b0, wg_nw_cnt}),
			.b((gs == 0 && gfx_active_r) ? {1'b0, V_MIN} : {(CNT_W+1){1'b0}}),
			.ci(1'b0), .s(wg_req_cnt), .co(wg_req_co)
		);
		wire wg_lds_ok = !(lds_nz_r || zero_init_wg_r) || (&slot_free[gs]);
		assign v_stc_ok[gs]  = (free_cnt[gs] > V_MIN);
		assign f_stc_ok[gs]  = (free_cnt[gs] != {CNT_W{1'b0}});
		assign wg_stc_ok[gs] = !wg_busy[gs] && wg_lds_ok && ({1'b0, free_cnt[gs]} >= wg_req_cnt);
	end
	endgenerate

	assign vl_avail = |v_stc_ok;
	assign fl_avail = |f_stc_ok;
	wire wg_avail = |wg_stc_ok;
	wire wg_fire  = cs_act && (wg_calc_cnt == 3'd0) && wg_avail;

	function [4:0] dec5;
		input [4:0] x;
		case (x)
		5'd16: dec5 = 5'd15; 5'd15: dec5 = 5'd14; 5'd14: dec5 = 5'd13; 5'd13: dec5 = 5'd12;
		5'd12: dec5 = 5'd11; 5'd11: dec5 = 5'd10; 5'd10: dec5 = 5'd9;  5'd9:  dec5 = 5'd8;
		5'd8:  dec5 = 5'd7;  5'd7:  dec5 = 5'd6;  5'd6:  dec5 = 5'd5;  5'd5:  dec5 = 5'd4;
		5'd4:  dec5 = 5'd3;  5'd3:  dec5 = 5'd2;  5'd2:  dec5 = 5'd1;  default: dec5 = 5'd0;
		endcase
	endfunction

	reg [1:0] v_pick_stc, f_pick_stc, wg_pick_stc;
	reg [WARP_W-1:0] v_pick_slot, f_pick_slot;
	reg [NWARPS-1:0] wg_pick_slot_mask;
	integer si, sbi;
	reg [4:0] sb_rem;
	always @(*) begin
		v_pick_stc  = 2'd0;
		v_pick_slot = {WARP_W{1'b0}};
		for (si = NSTC - 1; si >= 0; si = si - 1) begin
			if (v_stc_ok[si]) begin
				v_pick_stc  = si[1:0];
				v_pick_slot = stc_first_slot_flat[si*WARP_W +: WARP_W];
			end
		end
		f_pick_stc  = 2'd0;
		f_pick_slot = {WARP_W{1'b0}};
		for (si = NSTC - 1; si >= 0; si = si - 1) begin
			if (f_stc_ok[si]) begin
				f_pick_stc  = si[1:0];
				f_pick_slot = stc_first_slot_flat[si*WARP_W +: WARP_W];
			end
		end
		wg_pick_stc = 2'd0;
		for (si = NSTC - 1; si >= 0; si = si - 1) begin
			if (wg_stc_ok[si])
				wg_pick_stc = si[1:0];
		end
		wg_pick_slot_mask = {NWARPS{1'b0}};
		sb_rem = wg_nw;
		for (sbi = 0; sbi < NWARPS; sbi = sbi + 1) begin
			if (slot_free[wg_pick_stc][sbi] && (sb_rem != 5'd0)) begin
				wg_pick_slot_mask[sbi] = 1'b1;
				sb_rem = dec5(sb_rem);
			end
		end
	end

	assign vl_gnt    = vl_req && vl_avail;
	assign vl_slot   = v_pick_slot;
	assign vl_ptbase = {v_pick_stc, {(6-WARP_W){1'b0}}, v_pick_slot};

	assign fl_gnt  = fl_req && fl_avail;
	assign fl_slot = f_pick_slot;

	/* Hold busy across the pipeline delay from kick entry until status returns */
	reg [4:0] kick_hold_r;
	wire any_kick = cs_kick || lc_kick || vl_go || fl_go || wg_fire;
	assign stg_busy = (kick_hold_r != 5'd0) || any_kick || cs_act || (|wg_busy) || l8_busy || l1_valid || l2_valid;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (si = 0; si < NSTC; si = si + 1) begin
				slot_free[si] <= {NWARPS{1'b1}};
				free_cnt[si]  <= NWARPS[WARP_W:0];
			end
			v_cur_stc  <= 2'd0;
			f_cur_stc  <= 2'd0;
			v_cur_slot <= {WARP_W{1'b0}};
			f_cur_slot <= {WARP_W{1'b0}};
			l1_valid   <= 1'b0;
			l1_stc     <= 2'd0;
			l1_slot    <= {WARP_W{1'b0}};
			l1_we      <= 1'b0;
			l1_reg     <= 6'd0;
			l1_lane    <= 5'd0;
			l1_lmask   <= {NPHYS{1'b0}};
			l1_data    <= {BEAT_W{1'b0}};
			l1_go      <= 1'b0;
			l1_mask    <= 32'd0;
			l1_ptbase  <= 8'd0;
			l2_valid   <= 1'b0;
			l2_stc     <= 2'd0;
			l2_slot    <= {WARP_W{1'b0}};
			l2_we      <= 1'b0;
			l2_reg     <= 6'd0;
			l2_lane    <= 5'd0;
			l2_lmask   <= {NPHYS{1'b0}};
			l2_data    <= {BEAT_W{1'b0}};
			l2_pw_we   <= 1'b0;
			l2_pw_addr <= 12'd0;
			l2_pw_wmask <= 4'd0;
			l2_pw_data <= 128'd0;
			l2_go      <= 1'b0;
			l2_mask    <= 32'd0;
			l2_info    <= 96'd0;
			kick_hold_r <= 5'd0;
			wg_busy    <= {NSTC{1'b0}};
			lds_nz_r   <= 1'b1;
			zero_init_wg_r <= 1'b0;
			gfx_active_r <= 1'b0;
			wg_calc_cnt <= 3'd0;
			wg_x       <= 8'd1;
			wg_y       <= 8'd1;
			wg_z       <= 8'd1;
			wg_z_r1    <= 8'd1;
			wg_z_r2    <= 8'd1;
			wg_z_r3    <= 8'd1;
			wg_lanes_r <= 24'd1;
			wg_nw      <= 5'd1;
			grid_x     <= 16'd1;
			grid_y     <= 16'd1;
			grid_z     <= 16'd1;
			cs_act     <= 1'b0;
			cs_is_mesh_r <= 1'b0;
			chunk_mode_r <= 1'b0;
			chunk_rem  <= 16'd0;
			gx         <= 16'd0;
			gy         <= 16'd0;
			gz         <= 16'd0;
			l7_wg_valid <= 1'b0;
			l7_wg_stc  <= 2'd0;
			l7_wg_mesh <= 1'b0;
			l7_wg_id   <= 48'd0;
			l7_wg_slot_mask <= {NWARPS{1'b0}};
		end else if (sess_abort) begin
			for (si = 0; si < NSTC; si = si + 1) begin
				slot_free[si] <= {NWARPS{1'b1}};
				free_cnt[si]  <= NWARPS[WARP_W:0];
			end
			l1_valid    <= 1'b0;
			l1_we       <= 1'b0;
			l1_go       <= 1'b0;
			l2_valid    <= 1'b0;
			l2_we       <= 1'b0;
			l2_pw_we    <= 1'b0;
			l2_go       <= 1'b0;
			kick_hold_r <= 5'd0;
			wg_busy     <= {NSTC{1'b0}};
			gfx_active_r <= 1'b0;
			cs_act      <= 1'b0;
			cs_is_mesh_r <= 1'b0;
			chunk_mode_r <= 1'b0;
			chunk_rem   <= 16'd0;
			l7_wg_valid <= 1'b0;
			l7_wg_slot_mask <= {NWARPS{1'b0}};
		end else begin
			/* Snooped STATE & WG size pipeline */
			if (st_we && (st_idx[8:0] == GHCI_S_WG_SIZE)) begin
				wg_x <= st_wdata[7:0];
				wg_y <= st_wdata[15:8];
				wg_z <= st_wdata[23:16];
				wg_calc_cnt <= 3'd6;
			end else if (wg_calc_cnt != 3'd0) begin
				case (wg_calc_cnt)
				3'd6: wg_calc_cnt <= 3'd5; 3'd5: wg_calc_cnt <= 3'd4;
				3'd4: wg_calc_cnt <= 3'd3; 3'd3: wg_calc_cnt <= 3'd2;
				3'd2: wg_calc_cnt <= 3'd1; default: wg_calc_cnt <= 3'd0;
				endcase
			end
			if (st_we && (st_idx[8:0] == GHCI_S_GRID_X)) grid_x <= st_wdata[15:0];
			if (st_we && (st_idx[8:0] == GHCI_S_GRID_Y)) grid_y <= st_wdata[15:0];
			if (st_we && (st_idx[8:0] == GHCI_S_GRID_Z)) grid_z <= st_wdata[15:0];
			if (st_we && (st_idx[8:0] == GHCI_S_LDS_BYTES)) lds_nz_r <= (st_wdata != 32'd0);
			if (st_we && (st_idx[8:0] == S_ZERO_INIT_WG))   zero_init_wg_r <= st_wdata[0];
			wg_z_r1 <= wg_z;
			wg_z_r2 <= wg_z_r1;
			wg_z_r3 <= wg_z_r2;
			wg_lanes_r <= wg_lanes_w;
			wg_nw <= wg_nw_nxt;

			if (vl_gnt || fl_gnt)
				gfx_active_r <= 1'b1;
			else if (!l8_busy && !l1_valid && !l2_valid)
				gfx_active_r <= 1'b0;

			/* Workgroup distribution across free STCs */
			l7_wg_valid <= 1'b0;
			if (l8_wg_done_valid)
				wg_busy[l8_wg_done_stc] <= 1'b0;
			if (cs_kick && !cs_act) begin
				if (!grid_zero) begin
					cs_act <= 1'b1;
					cs_is_mesh_r <= cs_mesh;
					if (chunk_cnt != 16'd0) begin
						chunk_mode_r <= 1'b1;
						chunk_rem <= chunk_cnt;
						gx <= chunk_gx;
						gy <= chunk_gy;
						gz <= chunk_gz;
					end else begin
						chunk_mode_r <= 1'b0;
						chunk_rem <= 16'd0;
						gx <= 16'd0;
						gy <= 16'd0;
						gz <= 16'd0;
					end
				end
			end else if (wg_fire) begin
				l7_wg_valid     <= 1'b1;
				l7_wg_stc       <= wg_pick_stc;
				l7_wg_mesh      <= cs_is_mesh_r;
				l7_wg_id        <= {gz, gy, gx};
				l7_wg_slot_mask <= wg_pick_slot_mask;
				wg_busy[wg_pick_stc] <= 1'b1;
				if (wg_chunk_last) begin
					cs_act <= 1'b0;
					chunk_mode_r <= 1'b0;
				end else begin
					if (chunk_mode_r)
						chunk_rem <= chunk_rem_m1;
					gx <= gx_last ? 16'd0 : gx_p1;
					if (gx_last)
						gy <= gy_last ? 16'd0 : gy_p1;
					if (gx_last && gy_last)
						gz <= gz_p1;
				end
			end
			/* Kick hold counter (covers max 1-hop chain round-trip) */
			if (any_kick)
				kick_hold_r <= 5'd16;
			else if (kick_hold_r != 5'd0)
				case (kick_hold_r)
				5'd1:  kick_hold_r <= 5'd0;
				5'd2:  kick_hold_r <= 5'd1;
				5'd3:  kick_hold_r <= 5'd2;
				5'd4:  kick_hold_r <= 5'd3;
				5'd5:  kick_hold_r <= 5'd4;
				5'd6:  kick_hold_r <= 5'd5;
				5'd7:  kick_hold_r <= 5'd6;
				5'd8:  kick_hold_r <= 5'd7;
				5'd9:  kick_hold_r <= 5'd8;
				5'd10: kick_hold_r <= 5'd9;
				5'd11: kick_hold_r <= 5'd10;
				5'd12: kick_hold_r <= 5'd11;
				5'd13: kick_hold_r <= 5'd12;
				5'd14: kick_hold_r <= 5'd13;
				5'd15: kick_hold_r <= 5'd14;
				default: kick_hold_r <= 5'd15;
				endcase

			/* Slot allocation & return */
			for (si = 0; si < NSTC; si = si + 1) begin : b_slot_upd
				reg take_v, take_f, take_wg, ret_s;
				take_v  = vl_gnt && (v_pick_stc == si[1:0]);
				take_f  = fl_gnt && (f_pick_stc == si[1:0]);
				take_wg = wg_fire && (wg_pick_stc == si[1:0]);
				ret_s   = l8_ret_valid && (l8_ret_stc == si[1:0]);
				if (take_v)
					slot_free[si][v_pick_slot] <= 1'b0;
				if (take_f)
					slot_free[si][f_pick_slot] <= 1'b0;
				if (take_wg)
					slot_free[si] <= (slot_free[si] & ~wg_pick_slot_mask) |
						((ret_s ? ({{(NWARPS-1){1'b0}}, 1'b1} << l8_ret_slot) : {NWARPS{1'b0}}));
				else if (ret_s)
					slot_free[si][l8_ret_slot] <= 1'b1;
				free_cnt[si] <= free_cnt_nxt[si];
			end

			if (vl_gnt) begin
				v_cur_stc  <= v_pick_stc;
				v_cur_slot <= v_pick_slot;
			end
			if (fl_gnt) begin
				f_cur_stc  <= f_pick_stc;
				f_cur_slot <= f_pick_slot;
			end

			/* Lane 1: Vertex warp stream */
			l1_valid  <= vl_gnt || vl_we || vl_go;
			l1_stc    <= vl_gnt ? v_pick_stc  : v_cur_stc;
			l1_slot   <= vl_gnt ? v_pick_slot : v_cur_slot;
			l1_we     <= vl_we;
			l1_reg    <= vl_reg;
			l1_lane   <= vl_lane;
			l1_lmask  <= vl_lmask;
			l1_data   <= vl_data;
			l1_go     <= vl_go;
			l1_mask   <= vl_mask;
			l1_ptbase <= vl_go_ptbase;

			/* Lane 2: Fragment warp stream */
			l2_valid   <= fl_gnt || fl_we || fl_pw_we || fl_go;
			l2_stc     <= fl_gnt ? f_pick_stc  : f_cur_stc;
			l2_slot    <= fl_gnt ? f_pick_slot : f_cur_slot;
			l2_we      <= fl_we;
			l2_reg     <= fl_reg;
			l2_lane    <= fl_lane;
			l2_lmask   <= fl_lmask;
			l2_data    <= fl_data;
			l2_pw_we   <= fl_pw_we;
			l2_pw_addr <= fl_pw_addr;
			l2_pw_wmask <= fl_pw_wmask;
			l2_pw_data <= fl_pw_data;
			l2_go      <= fl_go;
			l2_mask    <= fl_mask;
			l2_info    <= fl_info;
		end
	end
	wire unused_ok = &{1'b0, free_cnt_co, g_co_unused, chunk_rem_bo_unused};
endmodule

`default_nettype wire
