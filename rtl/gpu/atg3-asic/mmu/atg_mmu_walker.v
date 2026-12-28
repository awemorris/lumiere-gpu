/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mmu_walker: 2-level hardware page table walker for 4 KiB paging.
 * Resolves a GPU virtual address (VPN) to a Physical Frame Number (PFN)
 * and permission flags by walking Page Directory (PDE) and Page Table (PTE)
 * entries directly from memory.
 * See spec/gpu/mmu/atg_mmu.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mmu_walker #(
	parameter VA_BITS = 32,
	parameter PA_BITS = 32,
	parameter VPN_BITS = VA_BITS - 12,
	parameter PPN_BITS = PA_BITS - 12,
	parameter ENTRY_SHIFT = (PA_BITS > 32) ? 3 : 2
) (
	input wire clk,
	input wire rst_active,

	/* Start request from MMU / L2 TLB miss */
	input wire start_fsm,
	input wire start_meta,
	input wire [3:0] session_id,
	input wire [VPN_BITS-1:0] vpn,
	input wire [1:0] access_type,		/* 0=Read, 1=Write, 2=Exec */
	input wire [PPN_BITS-1:0] root_pt,	/* Root Page Directory base [PA_BITS-1:12] */

	/* Status & Results */
	output wire busy,
	(* max_fanout = 16 *) output reg done,
	(* max_fanout = 16 *) output reg fault,
	(* max_fanout = 16 *) output reg [3:0] fault_kind,		/* 9=Page Fault, 10=Perm Violation */
	(* max_fanout = 16 *) output reg [PPN_BITS-1:0] out_pfn,
	(* max_fanout = 16 *) output reg [6:0] out_flags,

	/* Memory Read Master interface */
	(* max_fanout = 16 *) output reg req_valid,
	(* max_fanout = 16 *) output reg [PA_BITS-1:0] req_addr,
	input wire req_ready,
	input wire rsp_valid,
	input wire [63:0] rsp_data,
	input wire rsp_error
);
	(* keep = "true" *) wire clk_wlk = clk;
	(* keep = "true" *) wire rst_wlk_int = rst_active;

	/* Number of page table walk levels (strictly <= 4 KiB per table):
	 * - PA_BITS <= 32 (4B entries): 2 levels (10 + 10 bits)
	 * - PA_BITS >  32 (8B entries, 9 bits/page): 2 (VA<=30), 3 (VA 31..39), 4 (VA 40) */
	localparam LEVELS = (ENTRY_SHIFT == 2) ? 2 : ((VPN_BITS <= 18) ? 2 : ((VPN_BITS <= 27) ? 3 : 4));
	localparam [1:0] LAST_LVL = (LEVELS == 2) ? 2'd1 : ((LEVELS == 3) ? 2'd2 : 2'd3);

	localparam integer N_BASE_SL = (PPN_BITS + 5) / 6;
	localparam integer N_REQ_SL  = (PA_BITS + 11) / 12;
	localparam integer N_OUT_SL  = (PPN_BITS + 11) / 12;

	/* 2-level registered reset tree (every leaf drives <= 14 FFs across VA=30..40, PA=32..48) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0]          r_rst_s0;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0]          r_rst_rsp;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_REQ_SL-1:0] r_rst_req;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_OUT_SL:0]   r_rst_out;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0]          r_rst_misc;
	always @(posedge clk_wlk or posedge rst_wlk_int) begin
		if (rst_wlk_int) r_rst_s0 <= 3'h7;
		else             r_rst_s0 <= 3'h0;
	end
	always @(posedge clk_wlk or posedge r_rst_s0[0]) begin
		if (r_rst_s0[0]) r_rst_rsp <= 5'h1F;
		else             r_rst_rsp <= 5'h00;
	end
	always @(posedge clk_wlk or posedge r_rst_s0[1]) begin
		if (r_rst_s0[1]) begin
			r_rst_req <= {N_REQ_SL{1'b1}};
			r_rst_out <= {(N_OUT_SL+1){1'b1}};
		end else begin
			r_rst_req <= {N_REQ_SL{1'b0}};
			r_rst_out <= {(N_OUT_SL+1){1'b0}};
		end
	end
	always @(posedge clk_wlk or posedge r_rst_s0[2]) begin
		if (r_rst_s0[2]) r_rst_misc <= 8'hFF;
		else             r_rst_misc <= 8'h00;
	end

	localparam [3:0] FAULT_NONE           = 4'd0;
	localparam [3:0] FAULT_AXI_ERROR      = 4'd5;
	localparam [3:0] FAULT_PAGE_FAULT     = 4'd9;
	localparam [3:0] FAULT_PERM_VIOLATION = 4'd10;

	localparam [2:0] ST_IDLE     = 3'd0;
	localparam [2:0] ST_READ     = 3'd1;
	localparam [2:0] ST_WAIT     = 3'd2;
	localparam [2:0] ST_DONE     = 3'd5;
	localparam [2:0] ST_FAULT    = 3'd6;

	(* max_fanout = 16 *) reg [2:0] st;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] st_d0, st_d1;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_busy;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_idle_at;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_idle_lo;
	(* keep = "true", equivalent_register_removal = "no" *) reg r_idle_hi;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] r_idle_idx;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_REQ_SL-1:0] r_idle_ce;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_REQ_SL-1:0] r_wait_ce;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_OUT_SL:0]   r_wait_out;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_BASE_SL-1:0] r_idle_base;
	(* max_fanout = 16 *) reg [1:0] r_lvl;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] r_lvl_lo, r_lvl_hi;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [1:0] r_access_type;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg [1:0] r_access_type_f;
	localparam integer VPN_MID = VPN_BITS / 2;
	(* keep = "true", max_fanout = 12 *) reg [VPN_MID-1:0] r_vpn_lo;
	(* keep = "true", max_fanout = 12 *) reg [VPN_BITS-1:VPN_MID] r_vpn_hi;
	wire [VPN_BITS-1:0] r_vpn = {r_vpn_hi, r_vpn_lo};
	(* keep = "true" *) wire start_meta_lo = start_meta;
	(* keep = "true" *) wire start_meta_hi = start_meta;
	(* keep = "true" *) wire start_meta_at = start_meta;

	assign busy = r_busy;

	/* Input register stage for memory response to decouple bus fanout */
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg r_rsp_valid;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg r_rsp_valid_d;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg r_rsp_error;
	(* keep = "true", equivalent_register_removal = "no", max_fanout = 16 *) reg r_rsp_error_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] r_rsp_d0, r_rsp_d1, r_rsp_d2, r_rsp_d3;
	wire [63:0] r_rsp_data = {r_rsp_d3, r_rsp_d2, r_rsp_d1, r_rsp_d0};

	always @(posedge clk_wlk or posedge r_rst_rsp[4]) begin
		if (r_rst_rsp[4]) begin
			r_rsp_valid   <= 1'b0;
			r_rsp_valid_d <= 1'b0;
			r_rsp_error   <= 1'b0;
			r_rsp_error_d <= 1'b0;
		end else begin
			r_rsp_valid   <= rsp_valid;
			r_rsp_valid_d <= rsp_valid;
			r_rsp_error   <= rsp_error;
			r_rsp_error_d <= rsp_error;
		end
	end
	always @(posedge clk_wlk or posedge r_rst_rsp[0]) begin
		if (r_rst_rsp[0]) r_rsp_d0 <= 16'd0; else r_rsp_d0 <= rsp_data[15:0];
	end
	always @(posedge clk_wlk or posedge r_rst_rsp[1]) begin
		if (r_rst_rsp[1]) r_rsp_d1 <= 16'd0; else r_rsp_d1 <= rsp_data[31:16];
	end
	always @(posedge clk_wlk or posedge r_rst_rsp[2]) begin
		if (r_rst_rsp[2]) r_rsp_d2 <= 16'd0; else r_rsp_d2 <= rsp_data[47:32];
	end
	always @(posedge clk_wlk or posedge r_rst_rsp[3]) begin
		if (r_rst_rsp[3]) r_rsp_d3 <= 16'd0; else r_rsp_d3 <= rsp_data[63:48];
	end

	/* 64-bit PTE / 32-bit legacy parsing (replicated bit-2 select keeps FO <= 16 on 32-bit PA) */
	wire pte_data_is_64 = (PA_BITS > 32);
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] r_req_b2;
	wire [31:0] rsp_word32;
	genvar gw32;
	generate
		for (gw32 = 0; gw32 < 4; gw32 = gw32 + 1) begin : g_rw32
			assign rsp_word32[gw32*8 +: 8] = r_req_b2[gw32] ? r_rsp_data[32 + gw32*8 +: 8] : r_rsp_data[gw32*8 +: 8];
		end
	endgenerate
	wire [63:0] pte_data = pte_data_is_64 ? r_rsp_data : {32'd0, rsp_word32};
	wire pte_v     = pte_data[0];
	wire pte_local = pte_data[1];
	wire pte_w     = pte_data[2];
	wire pte_x     = pte_data[3];
	wire pte_prot  = (PA_BITS > 32) ? pte_data[56] : 1'b0;
	wire [PPN_BITS-1:0] pte_ppn = pte_data[PPN_BITS+11:12];

	/* PDE parsing */
	wire pde_v = pte_data[0];
	wire [PPN_BITS-1:0] pde_ppn = pte_data[PPN_BITS+11:12];

	/* Zero-padded VPN for uniform slice selection across VA_BITS = 30..40 */
	wire [35:0] vpn_pad   = {{(36-VPN_BITS){1'b0}}, vpn};
	wire [35:0] r_vpn_pad = {{(36-VPN_BITS){1'b0}}, r_vpn};

	/* Level index extraction (split into <=5-bit slices for ff_fo <= 10) */
	reg [4:0] top_idx32_lo, top_idx32_hi;
	reg [4:0] cur_idx64_lo;
	reg [3:0] cur_idx64_hi;
	always @(*) begin
		top_idx32_lo = 5'd0;
		top_idx32_hi = 5'd0;
		cur_idx64_lo = 5'd0;
		cur_idx64_hi = 4'd0;
		if (ENTRY_SHIFT == 2) begin
			top_idx32_lo = r_idle_idx[0] ? vpn_pad[14:10] : r_vpn_pad[4:0];
			top_idx32_hi = r_idle_idx[1] ? vpn_pad[19:15] : r_vpn_pad[9:5];
		end else begin
			if (r_idle_idx[0]) begin
				if (LEVELS == 2)
					cur_idx64_lo = vpn_pad[13:9];
				else if (LEVELS == 3)
					cur_idx64_lo = vpn_pad[22:18];
				else
					cur_idx64_lo = vpn_pad[31:27];
			end else begin
				if (LEVELS == 2)
					cur_idx64_lo = r_vpn_pad[4:0];
				else if (LEVELS == 3)
					cur_idx64_lo = (r_lvl_lo == 2'd0) ? r_vpn_pad[13:9] : r_vpn_pad[4:0];
				else
					cur_idx64_lo = (r_lvl_lo == 2'd0) ? r_vpn_pad[22:18] : ((r_lvl_lo == 2'd1) ? r_vpn_pad[13:9] : r_vpn_pad[4:0]);
			end
			if (r_idle_idx[1]) begin
				if (LEVELS == 2)
					cur_idx64_hi = vpn_pad[17:14];
				else if (LEVELS == 3)
					cur_idx64_hi = vpn_pad[26:23];
				else
					cur_idx64_hi = vpn_pad[35:32];
			end else begin
				if (LEVELS == 2)
					cur_idx64_hi = r_vpn_pad[8:5];
				else if (LEVELS == 3)
					cur_idx64_hi = (r_lvl_hi == 2'd0) ? r_vpn_pad[17:14] : r_vpn_pad[8:5];
				else
					cur_idx64_hi = (r_lvl_hi == 2'd0) ? r_vpn_pad[26:23] : ((r_lvl_hi == 2'd1) ? r_vpn_pad[17:14] : r_vpn_pad[8:5]);
			end
		end
	end
	wire [9:0] top_idx32 = {top_idx32_hi, top_idx32_lo};
	wire [8:0] cur_idx64 = {cur_idx64_hi, cur_idx64_lo};

	wire [PPN_BITS-1:0] addr_base;
	genvar gb;
	generate
		for (gb = 0; gb < N_BASE_SL; gb = gb + 1) begin : g_abase
			localparam integer BB = gb * 6;
			localparam integer BW = (BB + 6 <= PPN_BITS) ? 6 : (PPN_BITS - BB);
			assign addr_base[BB +: BW] = r_idle_base[gb] ? root_pt[BB +: BW] : pde_ppn[BB +: BW];
		end
	endgenerate
	wire [PA_BITS-1:0] next_req_addr = (ENTRY_SHIFT == 3) ?
		{addr_base, cur_idx64, 3'b000} :
		{addr_base, top_idx32, 2'b00};
	wire is_last_lvl = (r_lvl == LAST_LVL);

	/* Dedicated address register stage with decoupled <=12-bit enables (<= 16 fanout) */
	genvar grq;
	generate
		for (grq = 0; grq < N_REQ_SL; grq = grq + 1) begin : g_req_sl
			localparam integer RB = grq * 12;
			localparam integer RW = (RB + 12 <= PA_BITS) ? 12 : (PA_BITS - RB);
			wire ce_req_sl = (r_idle_ce[grq] && start_fsm) || (r_wait_ce[grq] && r_rsp_valid_d && !r_rsp_error_d && pde_v && !is_last_lvl);
			(* keep = "true", equivalent_register_removal = "no" *) reg [RW-1:0] r_req_sl;
			always @(posedge clk_wlk or posedge r_rst_req[grq]) begin
				if (r_rst_req[grq])
					r_req_sl <= {RW{1'b0}};
				else if (ce_req_sl)
					r_req_sl <= next_req_addr[RB +: RW];
			end
			always @(*) req_addr[RB +: RW] = r_req_sl;
		end
	endgenerate

	wire ce_req_b2 = (r_idle_ce[0] && start_fsm) || (r_wait_ce[0] && r_rsp_valid_d && !r_rsp_error_d && pde_v && !is_last_lvl);
	always @(posedge clk_wlk or posedge r_rst_req[0]) begin
		if (r_rst_req[0])
			r_req_b2 <= 4'd0;
		else if (ce_req_b2)
			r_req_b2 <= {4{next_req_addr[2]}};
	end

	/* Dedicated output register stage (<= 12 fanout per slice) */
	wire perm_ok_wlk = !((r_access_type == 2'd0 && !pte_local) || (r_access_type == 2'd1 && !pte_w) || (r_access_type == 2'd2 && !pte_x));
	genvar gpo;
	generate
		for (gpo = 0; gpo < N_OUT_SL; gpo = gpo + 1) begin : g_out_pfn_sl
			localparam integer OB = gpo * 12;
			localparam integer OW = (OB + 12 <= PPN_BITS) ? 12 : (PPN_BITS - OB);
			wire ce_out_pfn = (r_wait_out[gpo] && is_last_lvl && r_rsp_valid_d && !r_rsp_error_d && pte_v && perm_ok_wlk);
			(* keep = "true", equivalent_register_removal = "no" *) reg [OW-1:0] r_out_sl;
			always @(posedge clk_wlk or posedge r_rst_out[gpo]) begin
				if (r_rst_out[gpo])
					r_out_sl <= {OW{1'b0}};
				else if (ce_out_pfn)
					r_out_sl <= pte_ppn[OB +: OW];
			end
			always @(*) out_pfn[OB +: OW] = r_out_sl;
		end
	endgenerate

	wire ce_out_flg = (r_wait_out[N_OUT_SL] && is_last_lvl && r_rsp_valid_d && !r_rsp_error_d && pte_v && perm_ok_wlk);
	always @(posedge clk_wlk or posedge r_rst_out[N_OUT_SL]) begin
		if (r_rst_out[N_OUT_SL])
			out_flags <= 7'd0;
		else if (ce_out_flg)
			out_flags <= {pte_prot, pte_data[5:0]};
	end

	wire [1:0] next_lvl = (r_lvl == 2'd0) ? 2'd1 : ((r_lvl == 2'd1) ? 2'd2 : 2'd3);

	always @(posedge clk_wlk or posedge r_rst_misc[0]) begin
		if (r_rst_misc[0]) begin
			r_access_type   <= 2'd0;
			r_access_type_f <= 2'd0;
		end else if (r_idle_at && start_meta_at) begin
			r_access_type   <= access_type;
			r_access_type_f <= access_type;
		end
	end

	always @(posedge clk_wlk or posedge r_rst_misc[1]) begin
		if (r_rst_misc[1])
			r_vpn_lo <= {VPN_MID{1'b0}};
		else if (r_idle_lo && start_meta_lo)
			r_vpn_lo <= vpn[VPN_MID-1:0];
	end

	always @(posedge clk_wlk or posedge r_rst_misc[2]) begin
		if (r_rst_misc[2])
			r_vpn_hi <= {(VPN_BITS-VPN_MID){1'b0}};
		else if (r_idle_hi && start_meta_hi)
			r_vpn_hi <= vpn[VPN_BITS-1:VPN_MID];
	end

	/* Decoupled FSM control-replica FFs (<= 14 FFs per reset leaf, <= 14 fanout per control net) */
	wire st0_leave_idle = (st_d0 == ST_IDLE) && start_meta;
	wire st0_to_idle    = (st_d0 == ST_DONE) || (st_d0 == ST_FAULT);
	wire st1_leave_idle = (st_d1 == ST_IDLE) && start_meta;
	wire st1_to_idle    = (st_d1 == ST_DONE) || (st_d1 == ST_FAULT);
	wire st1_to_wait    = (st_d1 == ST_READ) && req_valid && req_ready;
	wire st1_leave_wait = (st_d1 == ST_WAIT) && r_rsp_valid_d;

	always @(posedge clk_wlk or posedge r_rst_misc[3]) begin
		if (r_rst_misc[3]) begin
			r_idle_at   <= 1'b1;
			r_idle_lo   <= 1'b1;
			r_idle_hi   <= 1'b1;
			r_idle_idx  <= 2'b11;
			r_idle_ce   <= {N_REQ_SL{1'b1}};
		end else if (st0_leave_idle) begin
			r_idle_at   <= 1'b0;
			r_idle_lo   <= 1'b0;
			r_idle_hi   <= 1'b0;
			r_idle_idx  <= 2'b00;
			r_idle_ce   <= {N_REQ_SL{1'b0}};
		end else if (st0_to_idle) begin
			r_idle_at   <= 1'b1;
			r_idle_lo   <= 1'b1;
			r_idle_hi   <= 1'b1;
			r_idle_idx  <= 2'b11;
			r_idle_ce   <= {N_REQ_SL{1'b1}};
		end
	end

	always @(posedge clk_wlk or posedge r_rst_misc[4]) begin
		if (r_rst_misc[4]) begin
			r_idle_base <= {N_BASE_SL{1'b1}};
			r_wait_ce   <= {N_REQ_SL{1'b0}};
		end else begin
			if (st1_leave_idle)
				r_idle_base <= {N_BASE_SL{1'b0}};
			else if (st1_to_idle)
				r_idle_base <= {N_BASE_SL{1'b1}};
			if (st1_to_wait)
				r_wait_ce <= {N_REQ_SL{1'b1}};
			else if (st1_leave_wait || st1_leave_idle)
				r_wait_ce <= {N_REQ_SL{1'b0}};
		end
	end

	always @(posedge clk_wlk or posedge r_rst_misc[5]) begin
		if (r_rst_misc[5]) begin
			r_wait_out <= {(N_OUT_SL+1){1'b0}};
		end else begin
			if (st1_to_wait)
				r_wait_out <= {(N_OUT_SL+1){1'b1}};
			else if (st1_leave_wait || st1_leave_idle)
				r_wait_out <= {(N_OUT_SL+1){1'b0}};
		end
	end

	always @(posedge clk_wlk or posedge r_rst_misc[7]) begin
		if (r_rst_misc[7]) begin
			st_d0    <= ST_IDLE;
			st_d1    <= ST_IDLE;
			r_lvl_lo <= 2'd0;
			r_lvl_hi <= 2'd0;
		end else begin
			case (st_d0)
			ST_IDLE: begin
				if (start_meta) begin
					st_d0    <= ST_READ;
					st_d1    <= ST_READ;
					r_lvl_lo <= 2'd0;
					r_lvl_hi <= 2'd0;
				end
			end
			ST_READ: begin
				if (req_valid && req_ready) begin
					st_d0 <= ST_WAIT;
					st_d1 <= ST_WAIT;
				end
			end
			ST_WAIT: begin
				if (r_rsp_valid_d) begin
					if (r_rsp_error_d) begin
						st_d0 <= ST_FAULT;
						st_d1 <= ST_FAULT;
					end else if (!is_last_lvl) begin
						if (!pde_v) begin
							st_d0 <= ST_FAULT;
							st_d1 <= ST_FAULT;
						end else begin
							st_d0    <= ST_READ;
							st_d1    <= ST_READ;
							r_lvl_lo <= next_lvl;
							r_lvl_hi <= next_lvl;
						end
					end else begin
						if (!pte_v) begin
							st_d0 <= ST_FAULT;
							st_d1 <= ST_FAULT;
						end else if (!perm_ok_wlk) begin
							st_d0 <= ST_FAULT;
							st_d1 <= ST_FAULT;
						end else begin
							st_d0 <= ST_DONE;
							st_d1 <= ST_DONE;
						end
					end
				end
			end
			ST_DONE, ST_FAULT: begin
				st_d0 <= ST_IDLE;
				st_d1 <= ST_IDLE;
			end
			default: begin
				st_d0 <= ST_IDLE;
				st_d1 <= ST_IDLE;
			end
			endcase
		end
	end

	always @(posedge clk_wlk or posedge r_rst_misc[6]) begin
		if (r_rst_misc[6]) begin
			done       <= 1'b0;
			fault      <= 1'b0;
			st         <= ST_IDLE;
			r_busy     <= 1'b0;
			r_lvl      <= 2'd0;
			req_valid  <= 1'b0;
			fault_kind <= FAULT_NONE;
		end else begin
			done  <= 1'b0;
			fault <= 1'b0;
			case (st)
			ST_IDLE: begin
				if (start_fsm) begin
					req_valid <= 1'b1;
					r_lvl     <= 2'd0;
					st        <= ST_READ;
					r_busy    <= 1'b1;
				end
			end

			ST_READ: begin
				if (req_valid && req_ready) begin
					req_valid <= 1'b0;
					st        <= ST_WAIT;
				end
			end

			ST_WAIT: begin
				if (r_rsp_valid) begin
					if (r_rsp_error) begin
						fault_kind <= FAULT_AXI_ERROR;
						st         <= ST_FAULT;
					end else if (!is_last_lvl) begin
						if (!pde_v) begin
							fault_kind <= FAULT_PAGE_FAULT;
							st         <= ST_FAULT;
						end else begin
							r_lvl     <= next_lvl;
							req_valid <= 1'b1;
							st        <= ST_READ;
						end
					end else begin
						if (!pte_v) begin
							fault_kind <= FAULT_PAGE_FAULT;
							st         <= ST_FAULT;
						end else if ((r_access_type_f == 2'd0 && !pte_local) ||
						             (r_access_type_f == 2'd1 && !pte_w) ||
						             (r_access_type_f == 2'd2 && !pte_x)) begin
							fault_kind <= FAULT_PERM_VIOLATION;
							st         <= ST_FAULT;
						end else begin
							st <= ST_DONE;
						end
					end
				end
			end

			ST_DONE: begin
				done   <= 1'b1;
				st     <= ST_IDLE;
				r_busy <= 1'b0;
			end

			ST_FAULT: begin
				fault  <= 1'b1;
				st     <= ST_IDLE;
				r_busy <= 1'b0;
			end

			default: begin
				st     <= ST_IDLE;
				r_busy <= 1'b0;
			end
			endcase
		end
	end

	wire unused_ok = &{1'b0, session_id, pte_local, rsp_data, pte_data, vpn_pad, r_vpn_pad};
endmodule

`default_nettype wire
