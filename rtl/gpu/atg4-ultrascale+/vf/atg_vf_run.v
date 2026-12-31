/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_run: Divides each draw into runs and assigns them round-robin across
 * NGPC GPCs (spec/atg4.md §8.5, C = 32 primitives).
 *
 * - Resets run_owner to 0 on rst_n or sess_abort; persists across draws.
 * - List without primitive restart and > 32 primitives/instance (> 96 indices):
 *   chunks of 96 indices (32 primitives) of 1 instance.
 * - Any other draw (strips, fans, primitive restart, short lists <= 32 prims):
 *   1, 2, 4, ..., or 128 whole instances, as many as stay within 32 primitives
 *   (at least 1 instance).
 * - DRAW_RAW (raw_kick): whole draw is 1 run (advances run_owner by 1).
 * - Count == 0 or InstanceCount == 0: 0 runs.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_run #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter [GPC_W-1:0] GPC_ID = {GPC_W{1'b0}},
	parameter RUN_PRIMS = 32
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* Snooped STATE writes */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,

	/* Draw kicks */
	input wire draw_kick,
	input wire raw_kick,
	input wire vf_pipe_busy,

	/* Run interface to atg_vf_index */
	output reg run_kick,
	output reg own_raw_kick,
	output reg [31:0] run_first,
	output reg [31:0] run_count,
	output reg [31:0] run_finst,
	output reg [31:0] run_icount,
	output reg [31:0] run_prim_base,
	output reg vf_run_inc,
	output wire busy
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	localparam [31:0] C_IDX = RUN_PRIMS * 3; /* 96 indices for 32 triangle-list prims */

	reg [31:0] s_first, s_count, s_icount, s_finst;
	reg [2:0]  s_topo;
	reg        s_restart;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			s_first   <= 32'd0;
			s_count   <= 32'd0;
			s_icount  <= 32'd1;
			s_finst   <= 32'd0;
			s_topo    <= 3'd0;
			s_restart <= 1'b0;
		end else begin
			if (st_we && (st_idx == GHCI_S_FIRST))          s_first   <= st_wdata;
			if (st_we && (st_idx == GHCI_S_COUNT))          s_count   <= st_wdata;
			if (st_we && (st_idx == GHCI_S_INSTANCE_COUNT)) s_icount  <= st_wdata;
			if (st_we && (st_idx == GHCI_S_FIRST_INSTANCE)) s_finst   <= st_wdata;
			if (st_we && (st_idx == GHCI_S_TOPOLOGY))       s_topo    <= st_wdata[2:0];
			if (st_we && (st_idx == GHCI_S_PRIM_RESTART))   s_restart <= st_wdata[0];
		end
	end

	/* Topology encoding matches GHCI / atg_vf_asm:
	 * 0: POINT_LIST, 1: LINE_LIST, 2: LINE_STRIP, 3: TRIANGLE_LIST, 4: TRIANGLE_STRIP, 5: TRIANGLE_FAN */
	wire is_point_list = (s_topo == 3'd0) && !s_restart;
	wire is_line_list  = (s_topo == 3'd1) && !s_restart;
	wire is_tri_list   = (s_topo == 3'd3) && !s_restart;
	wire is_long_list  = (is_point_list && (s_count >  32'd32)) ||
	                     (is_line_list  && (s_count >= 32'd66)) ||
	                     (is_tri_list   && (s_count >= 32'd99));

	wire [31:0] list_chunk_idx = (s_topo == 3'd0) ? 32'd32 :
	                             (s_topo == 3'd1) ? 32'd64 : 32'd96;

	/* Prims per instance upper bound (for <= 32 prims, we only need exact/safe cap up to 33) */
	wire [31:0] cnt_m2, cnt_m1;
	wire cm2_bo, cm1_bo;
	am_sub #(.W(32)) u_cm2 (.a(s_count), .b(32'd2), .bi(1'b0), .d(cnt_m2), .bo(cm2_bo));
	am_sub #(.W(32)) u_cm1 (.a(s_count), .b(32'd1), .bi(1'b0), .d(cnt_m1), .bo(cm1_bo));

	reg [5:0] ppi_cap;
	always @(*) begin
		case (s_topo)
		3'd0: begin /* POINT_LIST: n */
			ppi_cap = (s_count > 32'd32) ? 6'd33 : s_count[5:0];
		end
		3'd1: begin /* LINE_LIST: floor(n/2) */
			ppi_cap = (s_count >= 32'd66) ? 6'd33 : s_count[6:1];
		end
		3'd2: begin /* LINE_STRIP: max(0, n-1) */
			ppi_cap = (s_count >= 32'd34) ? 6'd33 : ((s_count >= 32'd2) ? cnt_m1[5:0] : 6'd0);
		end
		3'd3: begin /* TRIANGLE_LIST: floor(n/3) */
			if      (s_count <  32'd3)  ppi_cap = 6'd0;
			else if (s_count <= 32'd5)  ppi_cap = 6'd1;
			else if (s_count <= 32'd8)  ppi_cap = 6'd2;
			else if (s_count <= 32'd14) ppi_cap = 6'd4;
			else if (s_count <= 32'd26) ppi_cap = 6'd8;
			else if (s_count <= 32'd50) ppi_cap = 6'd16;
			else if (s_count <= 32'd98) ppi_cap = 6'd32;
			else                        ppi_cap = 6'd33;
		end
		default: begin /* TRIANGLE_STRIP (4) / TRIANGLE_FAN (5): max(0, n-2) */
			ppi_cap = (s_count >= 32'd35) ? 6'd33 : ((s_count >= 32'd3) ? cnt_m2[5:0] : 6'd0);
		end
		endcase
	end

	/* Largest power-of-2 instances (1..128) with inst * ppi_cap <= 32 */
	reg [7:0] max_inst_pow2;
	always @(*) begin
		if      (ppi_cap == 6'd0)  max_inst_pow2 = 8'd128;
		else if (ppi_cap == 6'd1)  max_inst_pow2 = 8'd32;
		else if (ppi_cap <= 6'd2)  max_inst_pow2 = 8'd16;
		else if (ppi_cap <= 6'd4)  max_inst_pow2 = 8'd8;
		else if (ppi_cap <= 6'd8)  max_inst_pow2 = 8'd4;
		else if (ppi_cap <= 6'd16) max_inst_pow2 = 8'd2;
		else                       max_inst_pow2 = 8'd1;
	end

	localparam [1:0] R_IDLE = 2'd0, R_STEP = 2'd1, R_WAIT_IX = 2'd2;
	reg [1:0] r_st;
	reg [GPC_W-1:0] run_owner;
	reg [31:0] cur_off, cur_inst, cur_prim;
	reg        long_mode_r;
	reg [7:0]  inst_chunk_cfg;

	localparam [GPC_W:0] NGPC_M1 = NGPC[GPC_W:0] - {{GPC_W{1'b0}}, 1'b1};
	wire [GPC_W-1:0] owner_p1;
	wire own_co;
	am_add #(.W(GPC_W)) u_own_p1 (.a(run_owner), .b({GPC_W{1'b0}}), .ci(1'b1), .s(owner_p1), .co(own_co));
	wire [GPC_W-1:0] nxt_owner = ({1'b0, run_owner} == NGPC_M1) ?
		{GPC_W{1'b0}} : owner_p1;

	wire [31:0] rem_idx, rem_inst;
	wire ri_bo, rinst_bo;
	am_sub #(.W(32)) u_rem_idx  (.a(s_count),  .b(cur_off),  .bi(1'b0), .d(rem_idx),  .bo(ri_bo));
	am_sub #(.W(32)) u_rem_inst (.a(s_icount), .b(cur_inst), .bi(1'b0), .d(rem_inst), .bo(rinst_bo));

	wire [31:0] cur_off_p_c, cur_first_w, cur_finst_w, cur_inst_p1, cur_inst_p_chk, cur_prim_p_c;
	wire [5:0]  add_co_unused;
	wire [31:0] chunk_inst_w = (rem_inst >= {24'd0, inst_chunk_cfg}) ? {24'd0, inst_chunk_cfg} : rem_inst;
	wire [31:0] chunk_idx_w  = (rem_idx  >= list_chunk_idx) ? list_chunk_idx : rem_idx;

	am_add #(.W(32)) u_off_p  (.a(cur_off),  .b(chunk_idx_w),      .ci(1'b0), .s(cur_off_p_c),    .co(add_co_unused[0]));
	am_add #(.W(32)) u_fst_w  (.a(s_first),  .b(cur_off),          .ci(1'b0), .s(cur_first_w),    .co(add_co_unused[1]));
	am_add #(.W(32)) u_fin_w  (.a(s_finst),  .b(cur_inst),         .ci(1'b0), .s(cur_finst_w),    .co(add_co_unused[2]));
	am_add #(.W(32)) u_ip1    (.a(cur_inst), .b(32'd1),            .ci(1'b0), .s(cur_inst_p1),    .co(add_co_unused[3]));
	am_add #(.W(32)) u_ichk   (.a(cur_inst), .b(chunk_inst_w),     .ci(1'b0), .s(cur_inst_p_chk), .co(add_co_unused[4]));
	am_add #(.W(32)) u_prim_p (.a(cur_prim), .b(RUN_PRIMS[31:0]),  .ci(1'b0), .s(cur_prim_p_c),   .co(add_co_unused[5]));

	wire is_last_long_off  = (cur_off_p_c >= s_count);
	wire is_last_long_run  = is_last_long_off && (cur_inst_p1 >= s_icount);
	wire is_last_short_run = (cur_inst_p_chk >= s_icount);
	wire is_last_run = long_mode_r ? is_last_long_run : is_last_short_run;

	reg wait_ix_seen;
	assign busy = (r_st != R_IDLE) || run_kick || own_raw_kick;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_st          <= R_IDLE;
			run_owner     <= {GPC_W{1'b0}};
			run_kick      <= 1'b0;
			own_raw_kick  <= 1'b0;
			run_first     <= 32'd0;
			run_count     <= 32'd0;
			run_finst     <= 32'd0;
			run_icount    <= 32'd0;
			run_prim_base <= 32'd0;
			vf_run_inc    <= 1'b0;
			cur_off       <= 32'd0;
			cur_inst      <= 32'd0;
			cur_prim      <= 32'd0;
			long_mode_r   <= 1'b0;
			inst_chunk_cfg <= 8'd1;
			wait_ix_seen  <= 1'b0;
		end else if (sess_abort) begin
			r_st         <= R_IDLE;
			run_owner    <= {GPC_W{1'b0}};
			run_kick     <= 1'b0;
			own_raw_kick <= 1'b0;
			vf_run_inc   <= 1'b0;
			wait_ix_seen <= 1'b0;
		end else begin
			run_kick     <= 1'b0;
			own_raw_kick <= 1'b0;
			vf_run_inc   <= 1'b0;

			case (r_st)
			R_IDLE: begin
				if (raw_kick) begin
					if (run_owner == GPC_ID)
						own_raw_kick <= 1'b1;
					run_owner  <= nxt_owner;
					vf_run_inc <= 1'b1;
				end else if (draw_kick && (s_count != 32'd0) && (s_icount != 32'd0)) begin
					cur_off        <= 32'd0;
					cur_inst       <= 32'd0;
					cur_prim       <= 32'd0;
					long_mode_r    <= is_long_list;
					inst_chunk_cfg <= max_inst_pow2;
					r_st           <= R_STEP;
				end
			end

			R_STEP: begin
				vf_run_inc <= 1'b1;
				run_owner  <= nxt_owner;
				if (run_owner == GPC_ID) begin
					run_kick      <= 1'b1;
					run_first     <= long_mode_r ? cur_first_w : s_first;
					run_count     <= long_mode_r ? chunk_idx_w : s_count;
					run_finst     <= cur_finst_w;
					run_icount    <= long_mode_r ? 32'd1 : chunk_inst_w;
					run_prim_base <= long_mode_r ? cur_prim : 32'd0;
					wait_ix_seen  <= 1'b0;
					r_st          <= R_WAIT_IX;
				end else begin
					if (is_last_run) begin
						r_st <= R_IDLE;
					end else if (long_mode_r) begin
						if (is_last_long_off) begin
							cur_off  <= 32'd0;
							cur_prim <= 32'd0;
							cur_inst <= cur_inst_p1;
						end else begin
							cur_off  <= cur_off_p_c;
							cur_prim <= cur_prim_p_c;
						end
					end else begin
						cur_inst <= cur_inst_p_chk;
					end
				end
			end

			R_WAIT_IX: begin
				if (vf_pipe_busy)
					wait_ix_seen <= 1'b1;
				if (!run_kick && !vf_pipe_busy && (wait_ix_seen || (run_count == 32'd0))) begin
					if (is_last_run) begin
						r_st <= R_IDLE;
					end else begin
						if (long_mode_r) begin
							if (is_last_long_off) begin
								cur_off  <= 32'd0;
								cur_prim <= 32'd0;
								cur_inst <= cur_inst_p1;
							end else begin
								cur_off  <= cur_off_p_c;
								cur_prim <= cur_prim_p_c;
							end
						end else begin
							cur_inst <= cur_inst_p_chk;
						end
						r_st <= R_STEP;
					end
				end
			end

			default: r_st <= R_IDLE;
			endcase
		end
	end

	wire unused_ok = &{1'b0, cm2_bo, cm1_bo, cnt_m1, own_co, ri_bo, rinst_bo, add_co_unused};
endmodule

`default_nettype wire
