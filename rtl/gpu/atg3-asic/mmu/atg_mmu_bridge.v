/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mmu_bridge: ASIC flop-to-flop virtual-to-physical AMB translation bridge
 * for gpu-v003 (GHCI 1.1 / Vulkan 1.3).
 *
 * Extended from am_mmu_bridge with:
 *   - 7-bit mmu_flags ([0]=V, [1]=R, [2]=W, [3]=X, [4]=C, [5]=WC, [6]=P)
 *   - COHERENT (nocache) request/response propagation (m_req_nocache, m_rsp_nocache -> u_rsp_nocache)
 *   - Protected memory (HAS_PMEM) session/page checking and m_req_prot tagging
 *   - Atomic write-equivalence (IS_ATOM) for protected-memory checks
 *   - ASIC fanout-clean (FO <= 16, Depth <= 12, FT = 0) capture & response pipelines
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mmu_bridge #(
	parameter UNIT_ADDR_W = 32,
	parameter MC_ADDR_W = 40,
	parameter VA_BITS = 32,
	parameter PA_BITS = 40,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter CHECK_PERM = 1,
	parameter HAS_PMEM = 0,
	parameter IS_ATOM = 0
) (
	input wire clk,
	input wire rst_n,

	/* Upstream AMB unit port (VA space) */
	input wire u_req_valid,
	output reg u_req_ready,
	input wire u_req_write,
	input wire u_req_exec,
	input wire [UNIT_ADDR_W-LINE_SHIFT-1:0] u_req_line,
	input wire [LINE_BYTES-1:0] u_req_be,
	input wire [LINE_BYTES*8-1:0] u_req_wdata,
	input wire [7:0] u_req_tag,
	input wire [3:0] u_req_session,
	input wire u_req_chk,
	input wire u_req_tbl,
	input wire [5:0] u_req_slot,
	output reg u_rsp_valid,
	output reg u_rsp_write,
	output reg [7:0] u_rsp_tag,
	output reg [LINE_BYTES*8-1:0] u_rsp_rdata,
	output reg u_rsp_error,
	output reg u_rsp_nocache,

	/* To/from one client slice of atg_mmu */
	output reg mmu_req_valid,
	output wire [3:0] mmu_req_session,
	output wire [VA_BITS-1:0] mmu_req_va,
	output wire [1:0] mmu_req_type,
	input wire mmu_ack,
	input wire [PA_BITS-1:0] mmu_pa,
	input wire [6:0] mmu_flags,
	input wire mmu_fault,

	/* Per-session protected flags from atg_cp_mmu */
	input wire [15:0] sess_protected,

	/* Downstream AMB port (PA space -> MC / NoC) */
	output reg m_req_valid,
	input wire m_req_ready,
	output wire m_req_write,
	output wire [MC_ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BYTES*8-1:0] m_req_wdata,
	output wire [7:0] m_req_tag,
	output wire m_req_chk,
	output wire m_req_tbl,
	output wire [5:0] m_req_slot,
	output wire [3:0] m_req_session,
	output wire [1:0] m_req_exec_type,
	output wire m_req_nocache,
	output wire m_req_prot,
	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [7:0] m_rsp_tag,
	input wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input wire m_rsp_error,
	input wire m_rsp_nocache,

	/* L1/L2 cached hit permission fault reporting & exact in-flight counter */
	output reg perm_fault_valid,
	output wire [3:0] perm_fault_session,
	output wire [VA_BITS-1:0] perm_fault_addr,
	output reg perm_fault_write,
	output wire [7:0] inflight_cnt
);
	localparam UNIT_LA_W = UNIT_ADDR_W - LINE_SHIFT;
	localparam MC_LA_W   = MC_ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;

	/* Slice sizing: every internal control/enable net keeps fanout <= 14 */
	localparam integer N_WD_SL  = LINE_BYTES;                      /* 8b wdata + 1b be = 9 FFs/slice */
	localparam integer N_WD_GRP = (N_WD_SL + 12) / 13;             /* <= 13 slices/group (5 for 64B, 3 for 32B) */
	localparam integer N_VA_SL  = (VA_BITS + 9) / 10;              /* <= 10b/slice (4 for 40b) */
	localparam integer N_PA_SL  = (MC_LA_W + 10) / 11;             /* <= 11b/slice (4 for 42b) */
	localparam integer N_RD_SL  = LINE_BYTES;                      /* 8b rdata/slice */
	localparam integer N_RD_GRP = (N_RD_SL + 7) / 8;               /* 8 slices/group (8 for 64B, 4 for 32B) */

	localparam [2:0] ST_IDLE    = 3'd0;
	localparam [2:0] ST_XLAT0   = 3'd1; /* 1st cycle in XLAT while wdata pipeline advances */
	localparam [2:0] ST_XLAT    = 3'd2;
	localparam [2:0] ST_MC_WAIT = 3'd3; /* Wait 1 cycle for q_wdata capture after 1-cycle L1 hit */
	localparam [2:0] ST_MC_REQ  = 3'd4;
	localparam [2:0] ST_ERR_RSP = 3'd5;

	reg [2:0] st;

	/* Latched upstream request */
	reg q_write;
	reg q_exec;
	reg [VA_BITS-1:0] q_va;
	reg [LINE_BYTES-1:0] q_be;
	reg [LINE_BITS-1:0] q_wdata;
	reg [7:0] q_tag;
	reg [3:0] q_sess;
	reg q_chk;
	reg q_tbl;
	reg [5:0] q_slot;
	reg [MC_LA_W-1:0] q_pa_line;
	reg q_nocache;
	reg q_prot;
	reg [3:0] r_sp_nib;

	/* 2-stage zero-fanout capture pipeline for wide write data / be / misc meta */
	reg [LINE_BITS-1:0]  r0_wdata, r1_wdata;
	reg [LINE_BYTES-1:0] r0_be,    r1_be;
	reg [7:0]            r0_misc,  r1_misc; /* {u_req_chk, u_req_tbl, u_req_slot[5:0]} */
	(* keep = "true", dont_touch = "true" *) reg [N_WD_GRP-1:0] r0_take_g;
	(* keep = "true", dont_touch = "true" *) reg [N_WD_SL-1:0]  r1_take_sl;
	(* keep = "true", dont_touch = "true" *) reg                r1_take_misc;

	/* Low-fanout ready/capture flags for VA, small metadata, and PA */
	(* keep = "true", dont_touch = "true" *) reg [N_VA_SL-1:0]  u_rdy_va;
	(* keep = "true", dont_touch = "true" *) reg                u_rdy_meta_a;
	(* keep = "true", dont_touch = "true" *) reg                u_rdy_meta_b;
	(* keep = "true", dont_touch = "true" *) reg [N_PA_SL-1:0]  r_cap_pa;
	(* keep = "true", dont_touch = "true" *) reg                r_in_xlat;
	(* keep = "true", dont_touch = "true" *) reg                r_in_xlat_b;
	(* keep = "true", dont_touch = "true" *) reg                r_in_err;
	(* keep = "true", dont_touch = "true" *) reg                r_in_err_pa;
	(* keep = "true", dont_touch = "true" *) reg                r_in_err_tlo;
	(* keep = "true", dont_touch = "true" *) reg                r_in_err_thi;
	(* keep = "true", dont_touch = "true" *) reg                r_in_err_ctl;
	(* keep = "true", dont_touch = "true" *) reg                r_in_mcreq;
	(* keep = "true", dont_touch = "true" *) reg                r_in_mcreq_pa;

	/* 2-stage fanout-clean response pipeline (real MC response > synthetic error) */
	(* keep = "true", dont_touch = "true" *) reg                r1_m_valid;
	(* keep = "true", dont_touch = "true" *) reg                r1_m_valid_pa;
	(* keep = "true", dont_touch = "true" *) reg                r1_m_valid_tlo;
	(* keep = "true", dont_touch = "true" *) reg                r1_m_valid_thi;
	(* keep = "true", dont_touch = "true" *) reg                r1_m_valid_ctl;
	reg                  r1_m_write;
	reg [7:0]            r1_m_tag;
	reg                  r1_m_error;
	reg                  r1_m_nocache;
	reg [LINE_BITS-1:0]  r1_m_rdata;
	reg [LINE_BITS-1:0]  u_rsp_rdata_raw;
	(* keep = "true", dont_touch = "true" *) reg [N_RD_GRP-1:0] r1_m_v_g;
	(* keep = "true", dont_touch = "true" *) reg [N_RD_GRP-1:0] r_err_g;
	(* keep = "true", dont_touch = "true" *) reg [N_RD_SL-1:0]  u_rsp_zero_sl;
	(* keep = "true", dont_touch = "true" *) reg                u_rsp_valid_sub;

	wire [63:0] u_line64 = {{(64-UNIT_LA_W){1'b0}}, u_req_line};
	wire [63:0] mmu_pa64 = {{(64-PA_BITS){1'b0}}, mmu_pa};
	wire [VA_BITS-1:0] next_va = {u_line64[VA_BITS-LINE_SHIFT-1:0], {LINE_SHIFT{1'b0}}};

	wire [1:0] q_exec_type = q_exec ? 2'd2 : (q_write ? 2'd1 : 2'd0);

	/* flags: [0]=V, [1]=R, [2]=W, [3]=X, [4]=C (COHERENT), [5]=WC, [6]=P (PROTECTED) */
	wire rwx_ok = (((q_write || q_exec) || mmu_flags[1]) &&
		(!q_write || mmu_flags[2]) &&
		(!q_exec || mmu_flags[3]));
	wire [3:0] next_sp_nib = (HAS_PMEM == 0) ? 4'd0 :
		(u_req_session[3:2] == 2'd0) ? sess_protected[3:0] :
		(u_req_session[3:2] == 2'd1) ? sess_protected[7:4] :
		(u_req_session[3:2] == 2'd2) ? sess_protected[11:8] :
		                               sess_protected[15:12];
	wire sess_p  = (HAS_PMEM != 0) ? r_sp_nib[q_sess[1:0]] : 1'b0;
	wire page_p  = (HAS_PMEM != 0) ? mmu_flags[6] : 1'b0;
	wire eff_wr  = q_write || (IS_ATOM != 0);
	wire pmem_ok = (HAS_PMEM == 0) || ((!page_p || sess_p) && (!sess_p || !eff_wr || page_p));
	wire perm_ok = (CHECK_PERM == 0) || (rwx_ok && pmem_ok);

	assign mmu_req_session = q_sess;
	assign mmu_req_va      = q_va;
	assign mmu_req_type    = q_exec_type;

	assign m_req_write     = q_write;
	assign m_req_line      = q_pa_line;
	assign m_req_be        = q_be;
	assign m_req_wdata     = q_wdata;
	assign m_req_tag       = q_tag;
	assign m_req_chk       = q_chk;
	assign m_req_tbl       = q_tbl;
	assign m_req_slot      = q_slot;
	assign m_req_session   = q_sess;
	assign m_req_exec_type = q_exec_type;
	assign m_req_nocache   = q_nocache;
	assign m_req_prot      = q_prot;

	assign perm_fault_session = q_sess;
	assign perm_fault_addr    = q_va;

	/* Handshake & FSM transition helpers */
	wire u_take       = u_req_valid && u_req_ready;
	wire send_err     = r_in_err && !r1_m_valid;
	wire send_err_pa  = r_in_err_pa && !r1_m_valid_pa;
	wire send_err_tlo = r_in_err_tlo && !r1_m_valid_tlo;
	wire send_err_thi = r_in_err_thi && !r1_m_valid_thi;
	wire send_err_ctl = r_in_err_ctl && !r1_m_valid_ctl;
	wire clr_idle     = (r_in_mcreq && m_req_ready) || send_err;
	wire clr_idle_pa  = (r_in_mcreq_pa && m_req_ready) || send_err_pa;
	wire xlat_end     = r_in_xlat && (mmu_fault || mmu_ack);
	wire xlat_err_a   = r_in_xlat && (mmu_fault || (mmu_ack && !perm_ok));
	wire xlat_err_b   = r_in_xlat_b && (mmu_fault || (mmu_ack && !perm_ok));

	/* Exact single-port in-flight counter (accepted u_req to delivered u_rsp) */
	reg [7:0] r_inflight;
	wire u_rsp_next_v = r1_m_valid || send_err;
	wire cnt_en  = u_take ^ u_rsp_valid_sub;
	wire cnt_sub = u_rsp_valid_sub;
	wire [7:0] inf_p1, inf_m1;
	wire unused_cp_co, unused_cm_bo;
	am_add #(.W(8)) u_cnt_p1 (.a(r_inflight), .b(8'd1), .ci(1'b0), .s(inf_p1), .co(unused_cp_co));
	am_sub #(.W(8)) u_cnt_m1 (.a(r_inflight), .b(8'd1), .bi(1'b0), .d(inf_m1), .bo(unused_cm_bo));
	wire [7:0] next_inflight = cnt_sub ? inf_m1 : inf_p1;
	assign inflight_cnt = r_inflight;

	/* Sliced wide capture (q_wdata, q_be, q_va, q_pa_line) & sliced response output */
	genvar gi, gj;
	generate
		for (gi = 0; gi < N_WD_GRP; gi = gi + 1) begin : g_wd_grp
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					r0_take_g[gi] <= 1'b0;
				else
					r0_take_g[gi] <= u_take;
			end
		end

		for (gi = 0; gi < N_WD_SL; gi = gi + 1) begin : g_wd_sl
			localparam integer GIDX = gi / 13;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					r1_take_sl[gi]        <= 1'b0;
					r0_wdata[gi*8 +: 8]   <= 8'd0;
					r1_wdata[gi*8 +: 8]   <= 8'd0;
					q_wdata[gi*8 +: 8]    <= 8'd0;
					r0_be[gi]             <= 1'b0;
					r1_be[gi]             <= 1'b0;
					q_be[gi]              <= 1'b0;
				end else begin
					r1_take_sl[gi]      <= r0_take_g[GIDX];
					r0_wdata[gi*8 +: 8] <= u_req_wdata[gi*8 +: 8];
					r1_wdata[gi*8 +: 8] <= r0_wdata[gi*8 +: 8];
					r0_be[gi]           <= u_req_be[gi];
					r1_be[gi]           <= r0_be[gi];
					if (r1_take_sl[gi]) begin
						q_wdata[gi*8 +: 8] <= r1_wdata[gi*8 +: 8];
						q_be[gi]           <= r1_be[gi];
					end
				end
			end
		end

		for (gi = 0; gi < N_VA_SL; gi = gi + 1) begin : g_va_sl
			localparam integer VB = gi * 10;
			localparam integer VW = (VB + 10 <= VA_BITS) ? 10 : (VA_BITS - VB);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					u_rdy_va[gi]       <= 1'b1;
					q_va[VB +: VW]     <= {VW{1'b0}};
				end else begin
					if (u_rdy_va[gi]) begin
						q_va[VB +: VW] <= next_va[VB +: VW];
						if (u_req_valid)
							u_rdy_va[gi] <= 1'b0;
					end else if (clr_idle) begin
						u_rdy_va[gi] <= 1'b1;
					end
				end
			end
		end

		for (gi = 0; gi < N_PA_SL; gi = gi + 1) begin : g_pa_sl
			localparam integer PB = gi * 11;
			localparam integer PW = (PB + 11 <= MC_LA_W) ? 11 : (MC_LA_W - PB);
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					r_cap_pa[gi]        <= 1'b1;
					q_pa_line[PB +: PW] <= {PW{1'b0}};
				end else begin
					if (r_cap_pa[gi]) begin
						q_pa_line[PB +: PW] <= mmu_pa64[LINE_SHIFT + PB +: PW];
						if (xlat_end)
							r_cap_pa[gi] <= 1'b0;
					end else if (clr_idle_pa) begin
						r_cap_pa[gi] <= 1'b1;
					end
				end
			end
		end

		for (gi = 0; gi < N_RD_GRP; gi = gi + 1) begin : g_rd_grp
			wire xe_g = (gi < (N_RD_GRP / 2)) ? xlat_err_a : xlat_err_b;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					r1_m_v_g[gi] <= 1'b0;
					r_err_g[gi]  <= 1'b0;
				end else begin
					r1_m_v_g[gi] <= m_rsp_valid;
					if (xe_g)
						r_err_g[gi] <= 1'b1;
					else if (r_err_g[gi] && !r1_m_v_g[gi])
						r_err_g[gi] <= 1'b0;
				end
			end
		end

		for (gj = 0; gj < N_RD_SL; gj = gj + 1) begin : g_rd_sl
			localparam integer RG = gj / 8;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					r1_m_rdata[gj*8 +: 8]      <= 8'd0;
					u_rsp_rdata_raw[gj*8 +: 8] <= 8'd0;
					u_rsp_zero_sl[gj]          <= 1'b0;
				end else begin
					r1_m_rdata[gj*8 +: 8]      <= m_rsp_rdata[gj*8 +: 8];
					u_rsp_rdata_raw[gj*8 +: 8] <= r1_m_rdata[gj*8 +: 8];
					u_rsp_zero_sl[gj]          <= !r1_m_v_g[RG] && r_err_g[RG];
				end
			end
			always @(*)
				u_rsp_rdata[gj*8 +: 8] = u_rsp_zero_sl[gj] ? 8'd0 : u_rsp_rdata_raw[gj*8 +: 8];
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st               <= ST_IDLE;
			u_req_ready      <= 1'b1;
			u_rdy_meta_a     <= 1'b1;
			u_rdy_meta_b     <= 1'b1;
			r_in_xlat        <= 1'b0;
			r_in_xlat_b      <= 1'b0;
			r_in_err         <= 1'b0;
			r_in_err_pa      <= 1'b0;
			r_in_err_tlo     <= 1'b0;
			r_in_err_thi     <= 1'b0;
			r_in_err_ctl     <= 1'b0;
			r_in_mcreq       <= 1'b0;
			r_in_mcreq_pa    <= 1'b0;
			mmu_req_valid    <= 1'b0;
			m_req_valid      <= 1'b0;
			perm_fault_valid <= 1'b0;
			perm_fault_write <= 1'b0;
			q_write          <= 1'b0;
			q_exec           <= 1'b0;
			q_tag            <= 8'd0;
			q_sess           <= 4'd0;
			r_sp_nib         <= 4'd0;
			r0_misc          <= 8'd0;
			r1_misc          <= 8'd0;
			r1_take_misc     <= 1'b0;
			q_chk            <= 1'b0;
			q_tbl            <= 1'b0;
			q_slot           <= 6'd0;
			q_nocache        <= 1'b0;
			q_prot           <= 1'b0;
			r1_m_valid       <= 1'b0;
			r1_m_valid_pa    <= 1'b0;
			r1_m_valid_tlo   <= 1'b0;
			r1_m_valid_thi   <= 1'b0;
			r1_m_valid_ctl   <= 1'b0;
			r1_m_write       <= 1'b0;
			r1_m_tag         <= 8'd0;
			r1_m_error       <= 1'b0;
			r1_m_nocache     <= 1'b0;
			u_rsp_valid      <= 1'b0;
			u_rsp_valid_sub  <= 1'b0;
			u_rsp_write      <= 1'b0;
			u_rsp_tag        <= 8'd0;
			u_rsp_error      <= 1'b0;
			u_rsp_nocache    <= 1'b0;
			r_inflight       <= 8'd0;
		end else begin
			perm_fault_valid <= 1'b0;

			if (cnt_en)
				r_inflight <= next_inflight;

			/* Misc request metadata pipeline (aligned with q_wdata) */
			r0_misc      <= {u_req_chk, u_req_tbl, u_req_slot};
			r1_misc      <= r0_misc;
			r1_take_misc <= r0_take_g[0];
			if (r1_take_misc) begin
				q_chk  <= r1_misc[7];
				q_tbl  <= r1_misc[6];
				q_slot <= r1_misc[5:0];
			end

			/* Small early metadata (split into two <= 10-bit slices for FO <= 12) */
			if (u_rdy_meta_a) begin
				q_write  <= u_req_write;
				q_exec   <= u_req_exec;
				q_sess   <= u_req_session;
				r_sp_nib <= next_sp_nib;
				if (u_req_valid)
					u_rdy_meta_a <= 1'b0;
			end else if (clr_idle) begin
				u_rdy_meta_a <= 1'b1;
			end
			if (u_rdy_meta_b) begin
				q_tag <= u_req_tag;
				if (u_req_valid)
					u_rdy_meta_b <= 1'b0;
			end else if (clr_idle) begin
				u_rdy_meta_b <= 1'b1;
			end

			/* Response Stage 1 */
			r1_m_valid     <= m_rsp_valid;
			r1_m_valid_pa  <= m_rsp_valid;
			r1_m_valid_tlo <= m_rsp_valid;
			r1_m_valid_thi <= m_rsp_valid;
			r1_m_valid_ctl <= m_rsp_valid;
			r1_m_write     <= m_rsp_write;
			r1_m_tag       <= m_rsp_tag;
			r1_m_error     <= m_rsp_error;
			r1_m_nocache   <= m_rsp_nocache;

			/* Response Stage 2: real MC response beats synthetic error response (<= 4b per mux select) */
			u_rsp_valid     <= u_rsp_next_v;
			u_rsp_valid_sub <= u_rsp_next_v;
			if (r1_m_valid_tlo)
				u_rsp_tag[3:0] <= r1_m_tag[3:0];
			else if (send_err_tlo)
				u_rsp_tag[3:0] <= q_tag[3:0];
			if (r1_m_valid_thi)
				u_rsp_tag[7:4] <= r1_m_tag[7:4];
			else if (send_err_thi)
				u_rsp_tag[7:4] <= q_tag[7:4];
			if (r1_m_valid_ctl) begin
				u_rsp_write   <= r1_m_write;
				u_rsp_error   <= r1_m_error;
				u_rsp_nocache <= r1_m_nocache;
			end else if (send_err_ctl) begin
				u_rsp_write   <= q_write;
				u_rsp_error   <= 1'b1;
				u_rsp_nocache <= 1'b0;
			end

			case (st)
			ST_IDLE: begin
				if (u_take) begin
					u_req_ready   <= 1'b0;
					mmu_req_valid <= 1'b1;
					r_in_xlat     <= 1'b1;
					r_in_xlat_b   <= 1'b1;
					st            <= ST_XLAT0;
				end
			end

			ST_XLAT0: begin
				if (mmu_fault) begin
					mmu_req_valid <= 1'b0;
					r_in_xlat     <= 1'b0;
					r_in_xlat_b   <= 1'b0;
					r_in_err      <= 1'b1;
					r_in_err_pa   <= 1'b1;
					r_in_err_tlo  <= 1'b1;
					r_in_err_thi  <= 1'b1;
					r_in_err_ctl  <= 1'b1;
					st            <= ST_ERR_RSP;
				end else if (mmu_ack) begin
					mmu_req_valid <= 1'b0;
					r_in_xlat     <= 1'b0;
					r_in_xlat_b   <= 1'b0;
					if (!perm_ok) begin
						perm_fault_valid <= 1'b1;
						perm_fault_write <= eff_wr;
						r_in_err         <= 1'b1;
						r_in_err_pa      <= 1'b1;
						r_in_err_tlo     <= 1'b1;
						r_in_err_thi     <= 1'b1;
						r_in_err_ctl     <= 1'b1;
						st               <= ST_ERR_RSP;
					end else begin
						q_nocache <= mmu_flags[4];
						q_prot    <= sess_p;
						st        <= ST_MC_WAIT;
					end
				end else begin
					st <= ST_XLAT;
				end
			end

			ST_XLAT: begin
				if (mmu_fault) begin
					mmu_req_valid <= 1'b0;
					r_in_xlat     <= 1'b0;
					r_in_xlat_b   <= 1'b0;
					r_in_err      <= 1'b1;
					r_in_err_pa   <= 1'b1;
					r_in_err_tlo  <= 1'b1;
					r_in_err_thi  <= 1'b1;
					r_in_err_ctl  <= 1'b1;
					st            <= ST_ERR_RSP;
				end else if (mmu_ack) begin
					mmu_req_valid <= 1'b0;
					r_in_xlat     <= 1'b0;
					r_in_xlat_b   <= 1'b0;
					if (!perm_ok) begin
						perm_fault_valid <= 1'b1;
						perm_fault_write <= eff_wr;
						r_in_err         <= 1'b1;
						r_in_err_pa      <= 1'b1;
						r_in_err_tlo     <= 1'b1;
						r_in_err_thi     <= 1'b1;
						r_in_err_ctl     <= 1'b1;
						st               <= ST_ERR_RSP;
					end else begin
						q_nocache     <= mmu_flags[4];
						q_prot        <= sess_p;
						m_req_valid   <= 1'b1;
						r_in_mcreq    <= 1'b1;
						r_in_mcreq_pa <= 1'b1;
						st            <= ST_MC_REQ;
					end
				end
			end

			ST_MC_WAIT: begin
				m_req_valid   <= 1'b1;
				r_in_mcreq    <= 1'b1;
				r_in_mcreq_pa <= 1'b1;
				st            <= ST_MC_REQ;
			end

			ST_MC_REQ: begin
				if (m_req_valid && m_req_ready) begin
					m_req_valid   <= 1'b0;
					r_in_mcreq    <= 1'b0;
					r_in_mcreq_pa <= 1'b0;
					u_req_ready   <= 1'b1;
					st            <= ST_IDLE;
				end
			end

			ST_ERR_RSP: begin
				if (!r1_m_valid) begin
					r_in_err     <= 1'b0;
					r_in_err_pa  <= 1'b0;
					r_in_err_tlo <= 1'b0;
					r_in_err_thi <= 1'b0;
					r_in_err_ctl <= 1'b0;
					u_req_ready  <= 1'b1;
					st           <= ST_IDLE;
				end
			end

			default: begin
				r_in_xlat     <= 1'b0;
				r_in_xlat_b   <= 1'b0;
				r_in_err      <= 1'b0;
				r_in_err_pa   <= 1'b0;
				r_in_err_tlo  <= 1'b0;
				r_in_err_thi  <= 1'b0;
				r_in_err_ctl  <= 1'b0;
				r_in_mcreq    <= 1'b0;
				r_in_mcreq_pa <= 1'b0;
				st            <= ST_IDLE;
			end
			endcase
		end
	end

	wire unused_ok = &{1'b0, unused_cp_co, unused_cm_bo, mmu_flags[6:5], mmu_flags[1:0], sess_protected, u_line64, mmu_pa64};
endmodule

`default_nettype wire
