/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mmu_node: Top-level fabric node wrapper for atg_mmu (spec/atg4.md §4.2).
 *
 * Implements the four MMU fabric messages:
 *   (a) MC -> MMU miss read (tlb_mmu_req_* -> tlb_mmu_rsp_*)
 *   (b) MMU -> MC page-table walk read (physical AMB client on atg_top_fabric)
 *   (c) RV32 -> MMU reg write (cp_pt_root_*, cp_flush_*) -> MC TLB flush
 *   (d) MMU -> CP fault mailbox write (mb_valid/mb_ready) before answering MC
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mmu_node #(
	parameter VA_BITS = 32,
	parameter PA_BITS = 40,
	parameter PPN_BITS = PA_BITS - 12,
	parameter VRAM_AW = PA_BITS,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5
) (
	input wire clk,
	input wire rst_n,

	/* (a) Miss / permission-violation channel from/to atg_mc_tlb */
	input wire tlb_mmu_req_valid,
	input wire [3:0] tlb_mmu_req_session,
	input wire [VA_BITS-1:0] tlb_mmu_req_va,
	input wire [1:0] tlb_mmu_req_type,
	input wire [7:0] tlb_mmu_req_client,
	input wire tlb_mmu_req_perm_viol,
	output wire tlb_mmu_req_ready,
	output reg tlb_mmu_rsp_valid,
	output reg [PPN_BITS-1:0] tlb_mmu_rsp_ppn,
	output reg [5:0] tlb_mmu_rsp_flags,
	output reg tlb_mmu_rsp_coherent,
	output reg tlb_mmu_rsp_fault,

	/* (b) Physical AMB read port on atg_top_fabric for page-table walks */
	output wire fab_req_valid,
	input wire fab_req_ready,
	output wire fab_req_write,
	output wire [VRAM_AW-LINE_SHIFT-1:0] fab_req_line,
	output wire [LINE_BYTES-1:0] fab_req_be,
	output wire [LINE_BYTES*8-1:0] fab_req_wdata,
	output wire [7:0] fab_req_tag,
	output wire fab_req_virt,
	input wire fab_rsp_valid,
	input wire fab_rsp_write,
	input wire [7:0] fab_rsp_tag,
	input wire [LINE_BYTES*8-1:0] fab_rsp_rdata,
	input wire fab_rsp_error,

	/* (c) RV32 -> MMU register writes & MMU -> MC TLB flush */
	input wire cp_pt_root_we,
	input wire [3:0] cp_pt_root_session,
	input wire [PPN_BITS-1:0] cp_pt_root_base,
	input wire cp_flush_trigger,
	input wire cp_flush_all,
	input wire [3:0] cp_flush_session,
	output reg tlb_flush_valid,
	output reg tlb_flush_all,
	output reg [3:0] tlb_flush_session,
	input wire tlb_flush_done,
	output wire cp_flush_busy,

	/* (d) MMU -> CP fault mailbox write (acked before MC fault response) */
	output reg mb_valid,
	input wire mb_ready,
	output reg [3:0] mb_kind,
	output reg [3:0] mb_session,
	output reg [7:0] mb_client,
	output reg [VA_BITS-1:0] mb_addr,
	output reg mb_write
);
	localparam [3:0] FAULT_PERM_VIOLATION = 4'd10;
	localparam OFF_W = LINE_SHIFT - 3;
	localparam LINE_BITS = LINE_BYTES * 8;

	/* Internal atg_mmu (1 client port driven by FSM) */
	reg mmu_c_req_valid;
	reg [3:0] mmu_c_req_session;
	reg [VA_BITS-1:0] mmu_c_req_va;
	reg [1:0] mmu_c_req_type;
	wire mmu_c_ack;
	wire [PA_BITS-1:0] mmu_c_pa;
	wire [6:0] mmu_c_flags;
	wire mmu_c_fault;

	wire mmu_f_valid;
	wire [3:0] mmu_f_kind;
	wire [3:0] mmu_f_sess;
	wire [0:0] mmu_f_client;
	wire [VA_BITS-1:0] mmu_f_addr;
	wire mmu_f_write;

	wire walker_mem_req_valid;
	wire [PA_BITS-1:0] walker_mem_req_addr;
	wire walker_mem_req_ready;
	reg walker_mem_rsp_valid;
	reg [63:0] walker_mem_rsp_data;
	reg walker_mem_rsp_error;

	atg_mmu #(
		.NUM_CLIENTS(1),
		.MAX_SESSIONS(16),
		.VA_BITS(VA_BITS),
		.PA_BITS(PA_BITS),
		.FC_W(1)
	) u_mmu (
		.clk(clk),
		.rst_n(rst_n),
		.client_req_valid(mmu_c_req_valid),
		.client_req_session(mmu_c_req_session),
		.client_req_va(mmu_c_req_va),
		.client_req_type(mmu_c_req_type),
		.client_ack(mmu_c_ack),
		.client_pa(mmu_c_pa),
		.client_flags(mmu_c_flags),
		.client_fault(mmu_c_fault),
		.mem_req_fire(1'b0),
		.mem_rsp_fire(1'b0),
		.inflight_count(),
		.cp_pt_root_we(cp_pt_root_we),
		.cp_pt_root_session(cp_pt_root_session),
		.cp_pt_root_base(cp_pt_root_base),
		.cp_flush_trigger(cp_flush_trigger),
		.cp_flush_all(cp_flush_all),
		.cp_flush_session(cp_flush_session),
		.fault_valid(mmu_f_valid),
		.fault_kind(mmu_f_kind),
		.fault_session(mmu_f_sess),
		.fault_client(mmu_f_client),
		.fault_addr(mmu_f_addr),
		.fault_write(mmu_f_write),
		.walker_mem_req_valid(walker_mem_req_valid),
		.walker_mem_req_addr(walker_mem_req_addr),
		.walker_mem_req_ready(walker_mem_req_ready),
		.walker_mem_rsp_valid(walker_mem_rsp_valid),
		.walker_mem_rsp_data(walker_mem_rsp_data),
		.walker_mem_rsp_error(walker_mem_rsp_error)
	);

	/* (b) Walker -> Fabric physical AMB read bridge */
	reg walk_pend_r;
	reg [OFF_W-1:0] walk_off_r;

	assign fab_req_valid = walker_mem_req_valid && !walk_pend_r;
	assign walker_mem_req_ready = fab_req_ready && !walk_pend_r;
	assign fab_req_write = 1'b0;
	assign fab_req_line = walker_mem_req_addr[VRAM_AW-1:LINE_SHIFT];
	assign fab_req_be = {LINE_BYTES{1'b0}};
	assign fab_req_wdata = {LINE_BITS{1'b0}};
	assign fab_req_tag = 8'd0;
	assign fab_req_virt = 1'b0;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			walk_pend_r <= 1'b0;
			walk_off_r <= {OFF_W{1'b0}};
			walker_mem_rsp_valid <= 1'b0;
			walker_mem_rsp_data <= 64'd0;
			walker_mem_rsp_error <= 1'b0;
		end else begin
			walker_mem_rsp_valid <= 1'b0;
			if (fab_req_valid && fab_req_ready) begin
				walk_pend_r <= 1'b1;
				walk_off_r <= walker_mem_req_addr[LINE_SHIFT-1:3];
			end else if (fab_rsp_valid && walk_pend_r) begin
				walk_pend_r <= 1'b0;
				walker_mem_rsp_valid <= 1'b1;
				walker_mem_rsp_data <= fab_rsp_rdata[walk_off_r*64 +: 64];
				walker_mem_rsp_error <= fab_rsp_error;
			end
		end
	end

	/* (c) Forward CP TLB flush to atg_mc_tlb.
	 * cp_flush_busy stays asserted until both L2 TLB (atg_mmu) and L1 TLB
	 * (atg_mc_tlb, via tlb_flush_done) have completed invalidation (spec §4.2 (c)). */
	reg flush_pend_r;
	assign cp_flush_busy = flush_pend_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			tlb_flush_valid <= 1'b0;
			tlb_flush_all <= 1'b0;
			tlb_flush_session <= 4'd0;
			flush_pend_r <= 1'b0;
		end else begin
			if (cp_flush_trigger) begin
				tlb_flush_valid <= 1'b1;
				tlb_flush_all <= cp_flush_all;
				tlb_flush_session <= cp_flush_session;
				flush_pend_r <= 1'b1;
			end else if (flush_pend_r) begin
				tlb_flush_valid <= 1'b0;
				if (tlb_flush_done)
					flush_pend_r <= 1'b0;
			end
		end
	end

	/* (a) + (d) Request FSM */
	localparam [1:0] N_IDLE = 2'd0, N_LOOKUP = 2'd1, N_MB_WAIT = 2'd2;
	reg [1:0] n_state;
	reg [7:0] req_client_r;
	reg [3:0] req_sess_r;
	reg [VA_BITS-1:0] req_va_r;
	reg [1:0] req_type_r;

	wire ack_perm_ok = mmu_c_flags[0] &&
		((req_type_r != 2'b01) || mmu_c_flags[1]) &&
		((req_type_r != 2'b10) || mmu_c_flags[2]);

	assign tlb_mmu_req_ready = (n_state == N_IDLE) && !flush_pend_r && !cp_flush_trigger;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			n_state <= N_IDLE;
			req_client_r <= 8'd0;
			req_sess_r <= 4'd0;
			req_va_r <= {VA_BITS{1'b0}};
			req_type_r <= 2'd0;
			mmu_c_req_valid <= 1'b0;
			mmu_c_req_session <= 4'd0;
			mmu_c_req_va <= {VA_BITS{1'b0}};
			mmu_c_req_type <= 2'd0;
			tlb_mmu_rsp_valid <= 1'b0;
			tlb_mmu_rsp_ppn <= {PPN_BITS{1'b0}};
			tlb_mmu_rsp_flags <= 6'd0;
			tlb_mmu_rsp_coherent <= 1'b0;
			tlb_mmu_rsp_fault <= 1'b0;
			mb_valid <= 1'b0;
			mb_kind <= 4'd0;
			mb_session <= 4'd0;
			mb_client <= 8'd0;
			mb_addr <= {VA_BITS{1'b0}};
			mb_write <= 1'b0;
		end else begin
			tlb_mmu_rsp_valid <= 1'b0;
			case (n_state)
			N_IDLE: begin
				if (tlb_mmu_req_valid && tlb_mmu_req_ready) begin
					req_client_r <= tlb_mmu_req_client;
					req_sess_r <= tlb_mmu_req_session;
					req_va_r <= tlb_mmu_req_va;
					req_type_r <= tlb_mmu_req_type;
					if (tlb_mmu_req_perm_viol) begin
						/* L1 perm violation -> write mailbox first */
						mb_valid <= 1'b1;
						mb_kind <= FAULT_PERM_VIOLATION;
						mb_session <= tlb_mmu_req_session;
						mb_client <= tlb_mmu_req_client;
						mb_addr <= tlb_mmu_req_va;
						mb_write <= (tlb_mmu_req_type == 2'b01);
						n_state <= N_MB_WAIT;
					end else begin
						mmu_c_req_valid <= 1'b1;
						mmu_c_req_session <= tlb_mmu_req_session;
						mmu_c_req_va <= tlb_mmu_req_va;
						mmu_c_req_type <= tlb_mmu_req_type;
						n_state <= N_LOOKUP;
					end
				end
			end

			N_LOOKUP: begin
				if (mmu_c_ack) begin
					mmu_c_req_valid <= 1'b0;
					if (ack_perm_ok) begin
						tlb_mmu_rsp_valid <= 1'b1;
						tlb_mmu_rsp_ppn <= mmu_c_pa[PA_BITS-1:12];
						tlb_mmu_rsp_flags <= mmu_c_flags[5:0];
						tlb_mmu_rsp_coherent <= mmu_c_flags[3];
						tlb_mmu_rsp_fault <= 1'b0;
						n_state <= N_IDLE;
					end else begin
						mb_valid <= 1'b1;
						mb_kind <= FAULT_PERM_VIOLATION;
						mb_session <= req_sess_r;
						mb_client <= req_client_r;
						mb_addr <= req_va_r;
						mb_write <= (req_type_r == 2'b01);
						n_state <= N_MB_WAIT;
					end
				end else if (mmu_c_fault) begin
					mmu_c_req_valid <= 1'b0;
					mb_valid <= 1'b1;
					mb_kind <= mmu_f_valid ? mmu_f_kind : FAULT_PERM_VIOLATION;
					mb_session <= req_sess_r;
					mb_client <= req_client_r;
					mb_addr <= req_va_r;
					mb_write <= (req_type_r == 2'b01);
					n_state <= N_MB_WAIT;
				end
			end

			N_MB_WAIT: begin
				if (mb_valid && mb_ready) begin
					mb_valid <= 1'b0;
					tlb_mmu_rsp_valid <= 1'b1;
					tlb_mmu_rsp_ppn <= {PPN_BITS{1'b0}};
					tlb_mmu_rsp_flags <= 6'd0;
					tlb_mmu_rsp_coherent <= 1'b0;
					tlb_mmu_rsp_fault <= 1'b1;
					n_state <= N_IDLE;
				end
			end

			default: n_state <= N_IDLE;
			endcase
		end
	end

	wire unused_ok = &{1'b0, fab_rsp_write, fab_rsp_tag, mmu_c_pa[11:0], mmu_c_flags[6],
		mmu_f_sess, mmu_f_client, mmu_f_addr, mmu_f_write};
endmodule

`default_nettype wire
