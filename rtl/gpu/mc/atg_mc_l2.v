/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_l2: 256 KiB 16-way set-associative write-back / write-allocate Last
 * Level Cache (LLC) for the memory controller (atg_mc).
 *
 * Sits on the root AMB request path between atg_mc_prot (grant) and
 * am_axi_master.
 *
 * Cache geometry (default 64-byte line):
 *   Capacity: 256 KiB
 *   Line size: LINE_BYTES = 64 bytes (LINE_BITS = 512)
 *   Total lines: 4096
 *   Associativity: 16 ways
 *   Sets: 256 sets (SET_W = 8)
 *   Tag width: TAG_W = LA_W - SET_W
 *
 * Storage:
 *   Data: 16 ways of synchronous dual-port Block RAM (RAMB36E1 inferable).
 *   Tag: 16 ways of tag + valid + dirty bits.
 *   Replacement: 15-bit Tree-PLRU per set.
 *
 * Policies:
 *   Hit: Read in 1-2 cycles; Write updates cache and marks dirty.
 *   Miss: Write-allocate; evicts dirty victim line to AXI master before refill.
 *   Bypass / NC: Passes directly to AXI master without allocating.
 *   DC Priority: Requests with s_req_high or ROOT_CLIENT get prioritized access.
 *   Invalidate / Clean: Line, range, or full cache flush with set-parallel scanning.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_l2 #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter UW = 21,
	parameter LA_W = ADDR_W - LINE_SHIFT,
	parameter LINE_BITS = LINE_BYTES * 8,
	parameter WAYS = 16,
	parameter SET_W = 8,
	parameter NSETS = 1 << SET_W,
	parameter TAG_W = LA_W - SET_W
) (
	input wire clk,
	input wire rst_n,
	input wire flush,
	input wire quiesce,

	/* Upstream request (from atg_mc_prot grant) */
	input wire s_req_valid,
	output wire s_req_ready,
	input wire s_req_write,
	input wire [LA_W-1:0] s_req_line,
	input wire [LINE_BYTES-1:0] s_req_be,
	input wire [LINE_BITS-1:0] s_req_wdata,
	input wire [UW-1:0] s_req_user,
	input wire s_req_id,
	input wire s_req_nc,
	input wire s_req_high,

	/* Upstream response (to atg_mc response router) */
	output reg s_rsp_valid,
	output reg s_rsp_write,
	output reg [UW-1:0] s_rsp_user,
	output reg [LINE_BITS-1:0] s_rsp_rdata,
	output reg s_rsp_error,

	/* Downstream AXI master request (to am_axi_master) */
	output reg m_req_valid,
	input wire m_req_ready,
	output reg m_req_write,
	output reg [LA_W-1:0] m_req_line,
	output reg [LINE_BYTES-1:0] m_req_be,
	output reg [LINE_BITS-1:0] m_req_wdata,
	output reg [UW-1:0] m_req_user,
	output reg m_req_id,
	output reg [7:0] m_req_key,

	/* Downstream AXI master response (from am_axi_master) */
	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [UW-1:0] m_rsp_user,
	input wire [LINE_BITS-1:0] m_rsp_rdata,
	input wire m_rsp_error,

	/* Range Invalidate / Clean control */
	input wire ctrl_inv_valid,
	input wire ctrl_inv_clean,
	input wire ctrl_inv_range,
	input wire [LA_W-1:0] ctrl_inv_base,
	input wire [LA_W-1:0] ctrl_inv_limit,
	output reg ctrl_inv_done,

	/* Diagnostics and status */
	output wire idle,
	output wire [3:0] fsm
);

	localparam [SET_W-1:0] MAX_SET = {SET_W{1'b1}};

	/* FSM states */
	localparam S_IDLE         = 4'd0;
	localparam S_LOOKUP       = 4'd1;
	localparam S_EVICT_REQ    = 4'd2;
	localparam S_EVICT_WAIT   = 4'd3;
	localparam S_REFILL_REQ   = 4'd4;
	localparam S_REFILL_WAIT  = 4'd5;
	localparam S_BYPASS_REQ   = 4'd6;
	localparam S_BYPASS_WAIT  = 4'd7;
	localparam S_FLUSH_STEP   = 4'd8;
	localparam S_FLUSH_EVICT  = 4'd9;
	localparam S_FLUSH_WAIT   = 4'd10;
	localparam S_FLUSH_READ   = 4'd11;
	localparam S_READ_WAIT    = 4'd12;
	localparam S_FLUSH_RWAIT  = 4'd13;
	localparam S_WRITE_COMMIT = 4'd14;
	localparam S_BYPASS_RET   = 4'd15;

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire l2_rst_high;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_l2_rst (.I0(rst_n), .O(l2_rst_high));
`else
	wire l2_rst_high = !rst_n;
`endif

	(* keep = "true", dont_touch = "true" *) reg [3:0] state, state_b, state_c, state_d, state_e, state_f, state_g;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] state_h, state_i, state_j, state_k, state_m, state_n, state_p, state_q;
	reg [3:0] saved_state;
	(* keep = "true", dont_touch = "true" *) reg [3:0] wait_phase, wait_phase_b, wait_phase_c, wait_phase_d, wait_phase_e, wait_phase_f, wait_phase_g, wait_phase_h;
	assign fsm = state;
`ifdef SYNTH_KINTEX7
	wire [10:0] m_req_ready_b;
	genvar gi_mrr;
	generate
		for (gi_mrr = 0; gi_mrr < 11; gi_mrr = gi_mrr + 1) begin : g_mrr_buf
			(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_mrr (.I0(m_req_ready), .O(m_req_ready_b[gi_mrr]));
		end
	endgenerate
`else
	wire [10:0] m_req_ready_b = {11{m_req_ready}};
`endif

	localparam WAY_W = WAYS > 8 ? 4 : (WAYS > 4 ? 3 : (WAYS > 2 ? 2 : 1));
	localparam SL_W = 8;
	localparam NSL = LINE_BITS / SL_W;
	localparam N_GRP = (NSL + 7) / 8;
	localparam NB_RAM = LINE_BITS / 8;
	localparam N_BGRP = (NB_RAM + 7) / 8;
	localparam VB_SZ = (NSETS >= 8) ? 8 : NSETS;
	localparam N_VB = (NSETS + VB_SZ - 1) / VB_SZ;
	localparam N_VBG = (N_VB + 7) / 8;
	localparam N_MRG = N_VB;
	localparam N_MRG_H = (N_MRG + 1) / 2;
	localparam TAG_LO_W  = (TAG_W > 1) ? ((TAG_W + 1) / 2) : 1;
	localparam TAG_LO0_W = (TAG_LO_W > 5) ? 5 : TAG_LO_W;
	localparam TAG_LO1_W = (TAG_LO_W > 5) ? (TAG_LO_W - 5) : 0;
	localparam TAG_HI_W  = (TAG_W > 1) ? (TAG_W - TAG_LO_W) : 0;
	localparam TAG_HI0_W = (TAG_HI_W > 5) ? 5 : TAG_HI_W;
	localparam TAG_HI1_W = (TAG_HI_W > 5) ? (TAG_HI_W - 5) : 0;
	localparam UW_CH = 7;
	localparam N_UCH = (UW + UW_CH - 1) / UW_CH;

	/* Replicated control / address staging FFs (fanout <= 12 everywhere) */
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] st_idle_c, st_flush_c, st_by_ret_g;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       st_fl_mux_g;
	(* keep = "true", dont_touch = "true" *) reg [2:0]       st_idle_fl_c;
	(* keep = "true", dont_touch = "true" *) reg [5:0]       st_idle_inv_c;
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  st_fl_mux_tr, st_fl_mux_tm, st_fl_mux_bm, st_fl_mux_mm, st_fl_mux_mb;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] cap_wdata_g;
	(* keep = "true", dont_touch = "true" *) reg [NSL-1:0]   cap_wdata_s;
	reg [LINE_BITS-1:0]  s_req_wdata_q0, s_req_wdata_q1, s_req_wdata_q2;
	reg [LINE_BYTES-1:0] s_req_be_q0, s_req_be_q1, s_req_be_q2;
	reg [LA_W-1:0]       s_req_line_q0, s_req_line_q1;
	reg [UW-1:0]         s_req_user_q0, s_req_user_q1;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] st_lookup_gr, st_lookup_gm, st_lookup_gb1, st_lookup_gb2, st_lookup_gp;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] st_wcommit_g, st_fread_g, st_req_hold_g, st_rf_wait_g;
	(* keep = "true", dont_touch = "true" *) reg [NSL-1:0]   st_lookup_sr, st_lookup_sm, st_lookup_sb1, st_lookup_sb2, st_lookup_sp;
	(* keep = "true", dont_touch = "true" *) reg [NSL-1:0]   st_wcommit_s, st_fread_s, st_req_hold_s, st_rf_wait_s;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       st_rf_wait_q, st_fr_q;
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  st_lk_w, rf_m_go_r;
	(* keep = "true", dont_touch = "true" *) reg [1:0]       rf_err_r;
	(* keep = "true", dont_touch = "true" *) reg             st_lk_plru, rf_m_go_plru_lo, rf_m_go_plru_hi;
	(* keep = "true", dont_touch = "true" *) reg [8:0]       st_ev_q;
	(* keep = "true", dont_touch = "true" *) reg [1:0]       st_fw_q;
	(* keep = "true", dont_touch = "true" *) reg             st_by_q;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] lk_ret_idle_g, victim_dirty_be;
	(* keep = "true", dont_touch = "true" *) reg [12:0]      victim_dirty_ctl;
	(* keep = "true", dont_touch = "true" *) reg [2*N_GRP-1:0] m_be_lk_g, m_be_fr_g;
	(* keep = "true", dont_touch = "true" *) reg [1:0]       fl_is_max_g;
	(* keep = "true", dont_touch = "true" *) reg             fl_is_max_m;
	reg             fl_done_r;
	(* keep = "true", dont_touch = "true" *) reg [WAY_W-1:0] vway_c [0:5];
	(* keep = "true", dont_touch = "true" *) reg [1:0]       avw_q [0:7];
	(* keep = "true", dont_touch = "true" *) reg [1:0]       vway_tq [0:7];
	(* keep = "true", dont_touch = "true" *) reg [1:0]       vway_tq_m;
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  way_vd_r;
	(* keep = "true", dont_touch = "true" *) reg             vd_r_a, vd_r_b, vd_r_c;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       meta_wr_all_g;
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] req_set_l1 [0:1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] flush_set_c [0:1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] req_set_w [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] fl_set_w  [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] tag_raddr_r [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] dirty_raddr_r [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] tag_raddr_m [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] bram_raddr_m [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_ma [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_mb [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_mux_lo [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_mux_hi [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] meta_raddr_g [0:WAYS-1][0:N_MRG-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] bram_raddr [0:WAYS-1][0:N_BGRP-1];
	(* keep = "true", dont_touch = "true" *) reg [SET_W-1:0] bram_waddr [0:WAYS-1][0:N_BGRP-1];
	(* keep = "true", dont_touch = "true" *) reg [TAG_W-1:0] req_tag_ca, req_tag_cb, req_tag_wa, req_tag_wb;
	(* keep = "true", dont_touch = "true" *) reg [NB_RAM-1:0] bram_we_b [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  lk_we_w;
	(* keep = "true", dont_touch = "true" *) reg [N_BGRP-1:0] lk_we_way [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [N_BGRP-1:0] rf_we_way [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  tag_we_lo0_r, tag_we_lo1_r, tag_we_hi0_r, tag_we_hi1_r;
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0]  dirty_wr_en, dirty_wr_val;
	(* keep = "true", dont_touch = "true" *) reg [N_VBG-1:0] way_v_set_g [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [N_VBG-1:0] way_v_clr_g [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg             plru_wr_en_lo_r, plru_wr_en_hi_r;
	(* keep = "true", dont_touch = "true" *) reg [14:0]      plru_wr_data_r;
	(* keep = "true", dont_touch = "true" *) reg [9:0]       st_lk_m, st_evw_m, st_fr_m;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       st_lk_tq_c, st_frw_p3_c;
	(* keep = "true", dont_touch = "true" *) reg [23:0]      req_nc_m, req_write_m, hit_r_m;
	(* keep = "true", dont_touch = "true" *) reg             req_write_ma1, req_write_ma2, req_write_mb, req_write_mc;
	(* keep = "true", dont_touch = "true" *) reg             hit_a, hit_b;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       saved_fl_c;
	(* keep = "true", dont_touch = "true" *) reg [N_UCH-1:0] st_lk_rsp_u, st_wc_p1_u, st_by_u;
	(* keep = "true", dont_touch = "true" *) reg [1:0]       st_fl_sd_q, st_frw_p0_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       st_lk_meta_c;
	(* keep = "true", dont_touch = "true" *) reg [2:0]       st_lk_vtag_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       st_frw_p4_c;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       set_has_dirty_ctl;
	(* keep = "true", dont_touch = "true" *) reg [2:0]       state_frw_q;
	(* keep = "true", dont_touch = "true" *) reg             inv_active_c;
	(* keep = "true", dont_touch = "true" *) reg [2:0]       rw_p0_c;
	(* keep = "true", dont_touch = "true" *) reg [10:0]      rw_p1_c;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       rw_p2_c;
	(* keep = "true", dont_touch = "true" *) reg             rw_p3_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       rw_p4_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       rw_p5_c;
	(* keep = "true", dont_touch = "true" *) reg [8:0]       rw_p6_c;
	(* keep = "true", dont_touch = "true" *) reg [13:0]      rw_p7_c;
	(* keep = "true", dont_touch = "true" *) reg [6:0]       rw_p8_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       rw_p9_c;
	(* keep = "true", dont_touch = "true" *) reg [1:0]       fs_p4_c;
	(* keep = "true", dont_touch = "true" *) reg             fs_p6_c, frw_p5_c, frw_p6_c;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       fs_p7_c, frw_p0_c, frw_p4_c;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       fs_p8_c;
	(* keep = "true", dont_touch = "true" *) reg [7:0]       state_lk_q;
	(* keep = "true", dont_touch = "true" *) reg [2:0]       state_wc1_q, state_flrd_q;
	(* keep = "true", dont_touch = "true" *) reg             state_is_fl_a, state_is_fl_a2, state_is_fl_a3, state_is_fl_b, st_idle_main_g;
	(* keep = "true", dont_touch = "true" *) reg [3:0]       st_fl_main_g;
	(* keep = "true", dont_touch = "true" *) reg             st_idle_fl_s_unused; /* kept minimal */
	reg [TAG_W-1:0] flush_tag_q4 [0:3];

	/* Registered incoming request */
	reg req_write;
	(* keep = "true", dont_touch = "true" *) reg req_write_a, req_write_b, req_write_b2;
	reg [LA_W-1:0] req_line;
	reg [LINE_BYTES-1:0] req_be;
	(* keep = "true", dont_touch = "true" *) reg [LINE_BYTES-1:0] req_be_m;
	reg [LINE_BITS-1:0] req_wdata;
	reg [UW-1:0] req_user;
	reg req_id;
	reg req_nc;
	(* keep = "true", dont_touch = "true" *) reg req_nc_a, req_nc_b1, req_nc_b2;
	(* keep = "true", equivalent_register_removal = "no" *) reg req_nc_b3, req_nc_b4;
	reg req_high;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP-1:0] req_nc_g, req_write_g, req_write_g2, hit_g, victim_dirty_g;
	(* keep = "true", dont_touch = "true" *) reg [NSL-1:0] req_nc_s, req_write_s, req_write_s2, hit_s, victim_dirty_s;
	(* keep = "true", dont_touch = "true" *) reg [WAYS-1:0] meta_lk_dirty, meta_vic_match, meta_req_write;
	(* keep = "true", dont_touch = "true" *) reg [14:0] plru_lk_hit_s;

	wire [SET_W-1:0] req_set = req_line[SET_W-1:0];
	wire [TAG_W-1:0] req_tag = req_line[LA_W-1:SET_W];

	/* Tag array split into <= 5-bit synchronous SRAMs per way (memwr gate FO <= 10) */
	reg [TAG_W-1:0] way_tag_r [0:WAYS-1];
	genvar gw;
	generate
		for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_tag
			wire [TAG_W-1:0] w_tag_din = (gw < (WAYS / 2)) ? req_tag_wa : req_tag_wb;
			(* ram_style = "block" *) reg [TAG_LO0_W-1:0] tag_ram_lo0 [0:NSETS-1];
			reg [TAG_LO0_W-1:0] tag_lo0_s1;
			(* dont_touch = "true" *) reg [TAG_LO0_W-1:0] tag_lo0_q;
`ifndef SYNTHESIS
			integer ti;
			initial begin
				for (ti = 0; ti < NSETS; ti = ti + 1)
					tag_ram_lo0[ti] = {TAG_LO0_W{1'b0}};
			end
`endif
			always @(posedge clk) begin
				if (tag_we_lo0_r[gw])
					tag_ram_lo0[bram_waddr[gw][0]] <= w_tag_din[TAG_LO0_W-1:0];
				tag_lo0_s1 <= tag_ram_lo0[tag_raddr_r[gw]];
				tag_lo0_q  <= tag_lo0_s1;
			end

			wire [TAG_LO_W-1:0] tag_lo_q;
			if (TAG_LO1_W > 0) begin : g_tag_lo1
				(* ram_style = "block" *) reg [TAG_LO1_W-1:0] tag_ram_lo1 [0:NSETS-1];
				reg [TAG_LO1_W-1:0] tag_lo1_s1;
				(* dont_touch = "true" *) reg [TAG_LO1_W-1:0] tag_lo1_q;
`ifndef SYNTHESIS
				integer tl1;
				initial begin
					for (tl1 = 0; tl1 < NSETS; tl1 = tl1 + 1)
						tag_ram_lo1[tl1] = {TAG_LO1_W{1'b0}};
				end
`endif
				always @(posedge clk) begin
					if (tag_we_lo1_r[gw])
						tag_ram_lo1[bram_waddr[gw][0]] <= w_tag_din[TAG_LO_W-1:TAG_LO0_W];
					tag_lo1_s1 <= tag_ram_lo1[tag_raddr_r[gw]];
					tag_lo1_q  <= tag_lo1_s1;
				end
				assign tag_lo_q = {tag_lo1_q, tag_lo0_q};
			end else begin : g_tag_no_lo1
				assign tag_lo_q = tag_lo0_q;
			end

			if (TAG_HI_W > 0) begin : g_tag_hi
				(* ram_style = "block" *) reg [TAG_HI0_W-1:0] tag_ram_hi0 [0:NSETS-1];
				reg [TAG_HI0_W-1:0] tag_hi0_s1;
				(* dont_touch = "true" *) reg [TAG_HI0_W-1:0] tag_hi0_q;
`ifndef SYNTHESIS
				integer thi;
				initial begin
					for (thi = 0; thi < NSETS; thi = thi + 1)
						tag_ram_hi0[thi] = {TAG_HI0_W{1'b0}};
				end
`endif
				always @(posedge clk) begin
					if (tag_we_hi0_r[gw])
						tag_ram_hi0[bram_waddr[gw][0]] <= w_tag_din[TAG_LO_W +: TAG_HI0_W];
					tag_hi0_s1 <= tag_ram_hi0[tag_raddr_r[gw]];
					tag_hi0_q  <= tag_hi0_s1;
				end
				if (TAG_HI1_W > 0) begin : g_tag_hi1
					(* ram_style = "block" *) reg [TAG_HI1_W-1:0] tag_ram_hi1 [0:NSETS-1];
					reg [TAG_HI1_W-1:0] tag_hi1_s1;
					(* dont_touch = "true" *) reg [TAG_HI1_W-1:0] tag_hi1_q;
`ifndef SYNTHESIS
					integer thi1;
					initial begin
						for (thi1 = 0; thi1 < NSETS; thi1 = thi1 + 1)
							tag_ram_hi1[thi1] = {TAG_HI1_W{1'b0}};
					end
`endif
					always @(posedge clk) begin
						if (tag_we_hi1_r[gw])
							tag_ram_hi1[bram_waddr[gw][0]] <= w_tag_din[TAG_W-1:TAG_LO_W+TAG_HI0_W];
						tag_hi1_s1 <= tag_ram_hi1[tag_raddr_r[gw]];
						tag_hi1_q  <= tag_hi1_s1;
					end
					always @(*) way_tag_r[gw] = {tag_hi1_q, tag_hi0_q, tag_lo_q};
				end else begin : g_tag_no_hi1
					always @(*) way_tag_r[gw] = {tag_hi0_q, tag_lo_q};
				end
			end else begin : g_tag_no_hi
				always @(*) way_tag_r[gw] = tag_lo_q;
			end
		end
	endgenerate

	/* 2-stage registered 16:1 victim tag mux (depth <= 6 cmos3) */
	reg [TAG_W-1:0] way_tag_q4 [0:3];
	reg [TAG_W-1:0] victim_tag_r;

	/* Synchronous read data from 8-bit BRAM banks + Rule 4 output pipeline regs */
	reg [LINE_BITS-1:0] way_rdata [0:WAYS-1];
	(* dont_touch = "true" *) reg [LINE_BITS-1:0] way_rdata_r [0:WAYS-1];
	(* keep = "true", dont_touch = "true" *) reg [LINE_BITS-1:0] bram_wdata_a_r, bram_wdata_b_r, bram_wdata_a2_r, bram_wdata_b2_r;
	reg pending_rsp_write;
	reg [LINE_BITS-1:0] pending_rsp_rdata;
	reg pending_rsp_error;

	/* Invalidation / flush control registers */
	(* keep = "true", dont_touch = "true" *) reg inv_clean_r, inv_clean_rb, inv_clean_rc, inv_clean_rd, inv_clean_re;
	reg inv_range_r;
	reg [LA_W-1:0] inv_base_r;
	reg [LA_W-1:0] inv_limit_r;
	reg [SET_W-1:0] flush_set;
	reg inv_active_r;

	/* Arithmetic for flush counters */
	wire [SET_W-1:0] next_flush_set;
	wire flush_set_co;
	am_add #(.W(SET_W)) set_add (
		.a(flush_set), .b({SET_W{1'b0}}), .ci(1'b1),
		.s(next_flush_set), .co(flush_set_co)
	);

	/* Per-way metadata: banked resettable valid FFs (<=8 sets/bank) + resetless dirty SRAM */
	wire [WAYS-1:0] way_hit_w;
	reg [WAYS-1:0] way_hit_r;
	reg [WAYS-1:0] way_valid_r;
	reg [WAYS-1:0] way_dirty_s1;
	(* dont_touch = "true" *) reg [WAYS-1:0] way_dirty_r;
	reg [14:0] cur_plru_s1;
	(* dont_touch = "true" *) reg [14:0] cur_plru_r;
	reg [WAYS-1:0] set_dirty_r;
	wire set_has_dirty;
	reg set_has_dirty_r;
	reg [WAY_W-1:0] first_dirty_way_r;
	(* keep = "true", dont_touch = "true" *) reg [WAY_W-1:0] active_victim_way, active_victim_way_b, active_victim_way_c, active_victim_way_d;
	reg [14:0] plru_out_tree;

	reg [N_VB-1:0] valid_rd_b1 [0:WAYS-1];
	wire [N_VBG-1:0] valid_rd_b2 [0:WAYS-1];

	genvar gvb, gvbs;
	generate
		for (gw = 0; gw < WAYS; gw = gw + 1) begin : g_meta
			/* Dirty bit as resetless 1-bit synchronous SRAM (SRAM latency = 2) */
			(* ram_style = "block" *) reg dirty_ram [0:NSETS-1];
`ifndef SYNTHESIS
			integer di;
			initial begin
				for (di = 0; di < NSETS; di = di + 1)
					dirty_ram[di] = 1'b0;
			end
`endif
			always @(posedge clk) begin
				if (dirty_wr_en[gw])
					dirty_ram[dirty_raddr_r[gw]] <= dirty_wr_val[gw];
				way_dirty_s1[gw] <= dirty_ram[dirty_raddr_r[gw]];
				way_dirty_r[gw]  <= way_dirty_s1[gw];
			end

			/* Resettable valid bits split into 8-set banks (fanout <= 10/bank via N_MRG) */
			for (gvb = 0; gvb < N_VB; gvb = gvb + 1) begin : g_vbank
				localparam integer BG  = gvb / 8;
				localparam integer MRG = gvb;
				localparam integer B0  = gvb * VB_SZ;
				localparam integer BW  = (B0 + VB_SZ <= NSETS) ? VB_SZ : (NSETS - B0);
				(* keep = "true", dont_touch = "true" *) reg [BW-1:0] valid_bank;
				wire [SET_W-1:0] m_addr = meta_raddr_g[gw][MRG];
				wire vb_match = (SET_W <= 3) ? 1'b1 : (m_addr[SET_W-1:3] == gvb[(SET_W > 3 ? SET_W - 4 : 0):0]);
				wire vb_set_en = way_v_set_g[gw][BG] && vb_match;
				wire vb_clr_en = way_v_clr_g[gw][BG] && vb_match;
				wire [BW-1:0] lo_1h;
				for (gvbs = 0; gvbs < BW; gvbs = gvbs + 1) begin : g_vbit
					assign lo_1h[gvbs] = (m_addr[2:0] == gvbs[2:0]);
					always @(posedge clk or posedge l2_rst_high) begin
						if (l2_rst_high)
							valid_bank[gvbs] <= 1'b0;
						else if (vb_set_en && lo_1h[gvbs])
							valid_bank[gvbs] <= 1'b1;
						else if (vb_clr_en && lo_1h[gvbs])
							valid_bank[gvbs] <= 1'b0;
					end
				end
				always @(posedge clk) begin
					valid_rd_b1[gw][gvb] <= valid_bank[m_addr[2:0]];
				end
			end

			for (gvb = 0; gvb < N_VBG; gvb = gvb + 1) begin : g_vmux_l2
				localparam integer B0 = gvb * 8;
				localparam integer BW = (B0 + 8 <= N_VB) ? 8 : (N_VB - B0);
				wire [7:0] sl_pad = {{(8-BW){1'b0}}, valid_rd_b1[gw][B0 +: BW]};
				if (SET_W <= 3) begin : g_v1
					assign valid_rd_b2[gw][gvb] = valid_rd_b1[gw][0];
				end else if (SET_W < 6) begin : g_v45
					wire [2:0] vbank_lo = {{(6-SET_W){1'b0}}, meta_raddr_mux_lo[gw][SET_W-1:3]};
					wire [2:0] vbank_hi = {{(6-SET_W){1'b0}}, meta_raddr_mux_hi[gw][SET_W-1:3]};
					assign valid_rd_b2[gw][gvb] = sl_pad[(gvb == 0) ? vbank_lo : vbank_hi];
				end else begin : g_v8
					assign valid_rd_b2[gw][gvb] = sl_pad[(gvb == 0) ? meta_raddr_mux_lo[gw][5:3] : meta_raddr_mux_hi[gw][5:3]];
				end
			end

			if (SET_W <= 3 || N_VBG == 1) begin : g_wv_lo
				always @(posedge clk)
					way_valid_r[gw] <= valid_rd_b2[gw][0];
			end else begin : g_wv_hi
				always @(posedge clk)
					way_valid_r[gw] <= valid_rd_b2[gw][meta_raddr_mux_hi[gw][SET_W-1:6]];
			end

			wire [TAG_W-1:0] cmp_tag = (gw < (WAYS / 2)) ? req_tag_ca : req_tag_cb;
			assign way_hit_w[gw] = way_valid_r[gw] && (way_tag_r[gw] == cmp_tag);
		end
	endgenerate

	/* Tree-PLRU as 2 resetless synchronous SRAM banks (<= 8 bits/bank) */
	(* ram_style = "block" *) reg [7:0] plru_ram_lo [0:NSETS-1];
	(* ram_style = "block" *) reg [6:0] plru_ram_hi [0:NSETS-1];
`ifndef SYNTHESIS
	integer pli;
	initial begin
		for (pli = 0; pli < NSETS; pli = pli + 1) begin
			plru_ram_lo[pli] = 8'd0;
			plru_ram_hi[pli] = 7'd0;
		end
	end
`endif
	always @(posedge clk) begin
		if (plru_wr_en_lo_r)
			plru_ram_lo[tag_raddr_r[0]] <= plru_wr_data_r[7:0];
		if (plru_wr_en_hi_r)
			plru_ram_hi[tag_raddr_r[0]] <= plru_wr_data_r[14:8];
		cur_plru_s1[7:0]  <= plru_ram_lo[tag_raddr_r[0]];
		cur_plru_s1[14:8] <= plru_ram_hi[tag_raddr_r[0]];
		cur_plru_r <= cur_plru_s1;
	end

	wire hit = |way_hit_r;
`ifdef SYNTH_KINTEX7
	wire hit_buf;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_hit_b (.I0(hit), .O(hit_buf));
`else
	wire hit_buf = hit;
`endif

	/* Priority encoder on pre-registered way_hit_r (<= 7 cmos3) */
	wire [WAY_W-1:0] hit_way_idx;
	wire hit_msb_nz;
	generate
		if (WAYS == 16) begin : g_hm16
			wire [3:0] g_nz;
			wire [1:0] g_hi [0:3];
			genvar gh;
			for (gh = 0; gh < 4; gh = gh + 1) begin : g_grp
				wire [3:0] wv = way_hit_r[gh*4 +: 4];
				assign g_nz[gh] = |wv;
				assign g_hi[gh] = wv[3] ? 2'd3 : wv[2] ? 2'd2 : wv[1] ? 2'd1 : 2'd0;
			end
			wire [1:0] top_g = g_nz[3] ? 2'd3 : g_nz[2] ? 2'd2 : g_nz[1] ? 2'd1 : 2'd0;
			assign hit_way_idx = {top_g, g_hi[top_g]};
			assign hit_msb_nz  = |g_nz;
		end else begin : g_hm_gen
			am_msb #(.W(WAYS), .SW(WAY_W)) u_hit_msb (
				.a(way_hit_r), .n(hit_way_idx), .nz(hit_msb_nz)
			);
		end
	endgenerate
	wire unused_hit_nz = hit_msb_nz;

	/* Registered lookup results */
	reg hit_r;
	(* keep = "true", dont_touch = "true" *) reg [WAY_W-1:0] hit_way_r, hit_way_rb, hit_way_rc, hit_way_rd, hit_way_re;
	reg [WAY_W-1:0] victim_way_r;
	(* keep = "true", dont_touch = "true" *) reg [N_GRP*WAY_W-1:0] hit_way_g, evict_way_g;
	(* keep = "true", dont_touch = "true" *) reg [NSL*WAY_W-1:0] hit_way_s_lo, hit_way_s_hi, evict_way_s_lo, evict_way_s_hi;

	/* Tree-PLRU victim selection for 16 or 4 ways */
	wire [14:0] cur_plru = cur_plru_r;
	reg [WAY_W-1:0] victim_way_idx;
	/* verilator lint_off WIDTHTRUNC */
	/* verilator lint_off WIDTHEXPAND */
	always @(*) begin
		if (WAYS == 4) begin
			if (!cur_plru[0])
				victim_way_idx = cur_plru[1] ? 2'd0 : 2'd1;
			else
				victim_way_idx = cur_plru[2] ? 2'd2 : 2'd3;
		end else begin
			if (!cur_plru[0]) begin
				if (!cur_plru[1]) begin
					if (!cur_plru[3])
						victim_way_idx = cur_plru[7] ? 4'd0 : 4'd1;
					else
						victim_way_idx = cur_plru[8] ? 4'd2 : 4'd3;
				end else begin
					if (!cur_plru[4])
						victim_way_idx = cur_plru[9] ? 4'd4 : 4'd5;
					else
						victim_way_idx = cur_plru[10] ? 4'd6 : 4'd7;
				end
			end else begin
				if (!cur_plru[2]) begin
					if (!cur_plru[5])
						victim_way_idx = cur_plru[11] ? 4'd8 : 4'd9;
					else
						victim_way_idx = cur_plru[12] ? 4'd10 : 4'd11;
				end else begin
					if (!cur_plru[6])
						victim_way_idx = cur_plru[13] ? 4'd12 : 4'd13;
					else
						victim_way_idx = cur_plru[14] ? 4'd14 : 4'd15;
				end
			end
		end
	end
	/* verilator lint_on WIDTHTRUNC */
	/* verilator lint_on WIDTHEXPAND */

	genvar w;

	/* Combinational Tree-PLRU update (split [6:0] / [10:7] / [14:11] -> FO <= 8) */
	wire [WAY_W-1:0] cur_access_way_lo = (state_c == S_LOOKUP) ? hit_way_rc : active_victim_way_b;
	wire [WAY_W-1:0] cur_access_way_m  = (state_d == S_LOOKUP) ? hit_way_rd : active_victim_way_c;
	wire [WAY_W-1:0] cur_access_way_hi = (state_e == S_LOOKUP) ? hit_way_re : active_victim_way_d;
	wire [3:0] plru_aw_lo = {{ (4-WAY_W){1'b0} }, cur_access_way_lo};
	wire [3:0] plru_aw_m  = {{ (4-WAY_W){1'b0} }, cur_access_way_m};
	wire [3:0] plru_aw_hi = {{ (4-WAY_W){1'b0} }, cur_access_way_hi};
	wire [14:0] plru_in_tree = cur_plru_r;

	always @(*) begin
		plru_out_tree = plru_in_tree;
		if (WAYS == 4) begin
			plru_out_tree[0] = !plru_aw_lo[1];
			if (!plru_aw_lo[1])
				plru_out_tree[1] = !plru_aw_lo[0];
			else
				plru_out_tree[2] = !plru_aw_lo[0];
		end else begin
			plru_out_tree[0] = !plru_aw_lo[3];
			if (!plru_aw_lo[3]) begin
				plru_out_tree[1] = !plru_aw_lo[2];
				if (!plru_aw_lo[2])
					plru_out_tree[3] = !plru_aw_lo[1];
				else
					plru_out_tree[4] = !plru_aw_lo[1];
			end else begin
				plru_out_tree[2] = !plru_aw_lo[2];
				if (!plru_aw_lo[2])
					plru_out_tree[5] = !plru_aw_lo[1];
				else
					plru_out_tree[6] = !plru_aw_lo[1];
			end
			if (!plru_aw_m[3]) begin
				if (!plru_aw_m[2]) begin
					if (!plru_aw_m[1])
						plru_out_tree[7] = !plru_aw_m[0];
					else
						plru_out_tree[8] = !plru_aw_m[0];
				end else begin
					if (!plru_aw_m[1])
						plru_out_tree[9] = !plru_aw_m[0];
					else
						plru_out_tree[10] = !plru_aw_m[0];
				end
			end else begin
				if (!plru_aw_hi[2]) begin
					if (!plru_aw_hi[1])
						plru_out_tree[11] = !plru_aw_hi[0];
					else
						plru_out_tree[12] = !plru_aw_hi[0];
				end else begin
					if (!plru_aw_hi[1])
						plru_out_tree[13] = !plru_aw_hi[0];
					else
						plru_out_tree[14] = !plru_aw_hi[0];
				end
			end
		end
	end

	/* Sliced 8-bit datapaths (FF/gate fanout <= 8 across 512-bit line) */
	wire [LINE_BITS-1:0] hit_rdata;
	wire [LINE_BITS-1:0] evict_rdata;
	wire [LINE_BITS-1:0] merge_orig_line;
	wire [LINE_BITS-1:0] merged_line_out;
	wire [LINE_BITS-1:0] bram_wdata;
	wire [LINE_BITS-1:0] lookup_mwdata;

	genvar gs, gw_m;
	generate
		for (gs = 0; gs < NSL; gs = gs + 1) begin : g_rdata_slice
			wire [WAY_W-1:0] hw_lo = hit_way_s_lo[gs*WAY_W +: WAY_W];
			wire [WAY_W-1:0] hw_hi = hit_way_s_hi[gs*WAY_W +: WAY_W];
			wire [WAY_W-1:0] ew_lo = evict_way_s_lo[gs*WAY_W +: WAY_W];
			wire [WAY_W-1:0] ew_hi = evict_way_s_hi[gs*WAY_W +: WAY_W];
			wire [3:0] hw_vec_lo [0:WAYS-1];
			wire [3:0] hw_vec_hi [0:WAYS-1];
			wire [3:0] ew_vec_lo [0:WAYS-1];
			wire [3:0] ew_vec_hi [0:WAYS-1];
			for (gw_m = 0; gw_m < WAYS; gw_m = gw_m + 1) begin : g_wvec
				assign hw_vec_lo[gw_m] = way_rdata_r[gw_m][gs*8 +: 4];
				assign hw_vec_hi[gw_m] = way_rdata_r[gw_m][gs*8+4 +: 4];
				assign ew_vec_lo[gw_m] = way_rdata_r[gw_m][gs*8 +: 4];
				assign ew_vec_hi[gw_m] = way_rdata_r[gw_m][gs*8+4 +: 4];
			end
			assign hit_rdata[gs*8 +: 4]   = hw_vec_lo[hw_lo];
			assign hit_rdata[gs*8+4 +: 4] = hw_vec_hi[hw_hi];
			assign evict_rdata[gs*8 +: 4]   = ew_vec_lo[ew_lo];
			assign evict_rdata[gs*8+4 +: 4] = ew_vec_hi[ew_hi];
			assign merge_orig_line[gs*8 +: 8] = st_lookup_sb1[gs] ? hit_rdata[gs*8 +: 8] : m_rsp_rdata_q[gs*8 +: 8];
			assign merged_line_out[gs*8 +: 4] = req_be[gs] ? req_wdata[gs*8 +: 4] : merge_orig_line[gs*8 +: 4];
			assign merged_line_out[gs*8+4 +: 4] = req_be_m[gs] ? req_wdata[gs*8+4 +: 4] : merge_orig_line[gs*8+4 +: 4];
			assign bram_wdata[gs*8 +: 8] = st_lookup_sb2[gs] ? merged_line_out[gs*8 +: 8] :
			                                 ((!req_write_s[gs]) ? m_rsp_rdata_q[gs*8 +: 8] : merged_line_out[gs*8 +: 8]);
			assign lookup_mwdata[gs*8 +: 8] = req_nc_s[gs] ? req_wdata[gs*8 +: 8] :
			                                    ((!hit_s[gs] && victim_dirty_s[gs]) ? evict_rdata[gs*8 +: 8] : 8'd0);

			always @(posedge clk) begin
				s_req_wdata_q0[gs*8 +: 8] <= s_req_wdata[gs*8 +: 8];
				s_req_wdata_q1[gs*8 +: 8] <= s_req_wdata_q0[gs*8 +: 8];
				s_req_wdata_q2[gs*8 +: 8] <= s_req_wdata_q1[gs*8 +: 8];
				s_req_be_q0[gs]           <= s_req_be[gs];
				s_req_be_q1[gs]           <= s_req_be_q0[gs];
				s_req_be_q2[gs]           <= s_req_be_q1[gs];
				if (cap_wdata_s[gs]) begin
					req_wdata[gs*8 +: 8] <= s_req_wdata_q2[gs*8 +: 8];
					req_be[gs]           <= s_req_be_q2[gs];
					req_be_m[gs]         <= s_req_be_q2[gs];
				end
				bram_wdata_a_r[gs*8 +: 8]  <= bram_wdata[gs*8 +: 8];
				bram_wdata_b_r[gs*8 +: 8]  <= bram_wdata[gs*8 +: 8];
				bram_wdata_a2_r[gs*8 +: 8] <= bram_wdata_a_r[gs*8 +: 8];
				bram_wdata_b2_r[gs*8 +: 8] <= bram_wdata_b_r[gs*8 +: 8];

				if (st_rf_wait_s[gs])
					pending_rsp_rdata[gs*8 +: 8] <= req_write_s2[gs] ? 8'd0 : m_rsp_rdata_q[gs*8 +: 8];
				else if (st_lookup_sp[gs] && !req_nc_s[gs] && hit_s[gs] && req_write_s2[gs])
					pending_rsp_rdata[gs*8 +: 8] <= 8'd0;

				if (st_wcommit_s[gs])
					s_rsp_rdata[gs*8 +: 8] <= pending_rsp_rdata[gs*8 +: 8];
				else if (st_lookup_sr[gs])
					s_rsp_rdata[gs*8 +: 8] <= hit_rdata[gs*8 +: 8];
				else
					s_rsp_rdata[gs*8 +: 8] <= m_rsp_rdata_q[gs*8 +: 8];

				if (st_lookup_sm[gs])
					m_req_wdata[gs*8 +: 8] <= lookup_mwdata[gs*8 +: 8];
				else if (st_fread_s[gs])
					m_req_wdata[gs*8 +: 8] <= evict_rdata[gs*8 +: 8];
				else if (!st_req_hold_s[gs])
					m_req_wdata[gs*8 +: 8] <= 8'd0;
			end

			always @(posedge clk or posedge l2_rst_high) begin
				if (l2_rst_high)
					m_req_be[gs] <= 1'b0;
				else if (m_be_lk_g[gs >> 2])
					m_req_be[gs] <= req_nc_s[gs] ? req_be_m[gs] : victim_dirty_be[gs >> 3];
				else if (m_be_fr_g[gs >> 2])
					m_req_be[gs] <= 1'b1;
			end
		end
	endgenerate

	/* Data Block RAMs: 16 x 32-bit banks per way (WR_EN FO = 1, RD/WR ADDR FO = 2, SRAM latency = 2) */
	genvar gw_r;
	generate
		for (w = 0; w < WAYS; w = w + 1) begin : g_bram
			wire [LINE_BITS-1:0] w_din_bus = (w < (WAYS / 2)) ? bram_wdata_a2_r : bram_wdata_b2_r;
			for (gw_r = 0; gw_r < (NB_RAM / 4); gw_r = gw_r + 1) begin : g_bank
				localparam integer BGR = gw_r / 2;
				(* ram_style = "block" *) reg [31:0] data_mem [0:NSETS-1];
`ifndef SYNTHESIS
				integer bki;
				initial begin
					for (bki = 0; bki < NSETS; bki = bki + 1)
						data_mem[bki] = 32'd0;
				end
`endif
				always @(posedge clk) begin
					if (bram_we_b[w][gw_r*4 + 0]) data_mem[bram_waddr[w][BGR]][7:0]   <= w_din_bus[gw_r*32 + 0  +: 8];
					if (bram_we_b[w][gw_r*4 + 1]) data_mem[bram_waddr[w][BGR]][15:8]  <= w_din_bus[gw_r*32 + 8  +: 8];
					if (bram_we_b[w][gw_r*4 + 2]) data_mem[bram_waddr[w][BGR]][23:16] <= w_din_bus[gw_r*32 + 16 +: 8];
					if (bram_we_b[w][gw_r*4 + 3]) data_mem[bram_waddr[w][BGR]][31:24] <= w_din_bus[gw_r*32 + 24 +: 8];
					way_rdata[w][gw_r*32 +: 32]   <= data_mem[bram_raddr[w][BGR]];
					way_rdata_r[w][gw_r*32 +: 32] <= way_rdata[w][gw_r*32 +: 32];
				end
			end
		end
	endgenerate

	/* Set status computed inside flush scan */
	wire [WAYS-1:0] set_dirty_rev;
	generate
		for (w = 0; w < WAYS; w = w + 1) begin : g_dirty_rev
			assign set_dirty_rev[w] = set_dirty_r[WAYS - 1 - w];
		end
	endgenerate
	wire [WAY_W-1:0] first_dirty_rev_idx;
	am_msb #(.W(WAYS), .SW(WAY_W)) u_dirty_msb (
		.a(set_dirty_rev), .n(first_dirty_rev_idx), .nz(set_has_dirty)
	);
	wire [WAY_W-1:0] first_dirty_way = set_has_dirty ? ~first_dirty_rev_idx : {WAY_W{1'b0}};

	wire [TAG_W-1:0] flush_line_tag = way_tag_r[active_victim_way];
	wire [1:0] act_vic_w2, vic_way_w2;
	generate
		if (WAY_W >= 2) begin : g_vw2
			assign act_vic_w2 = active_victim_way[1:0];
			assign vic_way_w2 = victim_way_idx[1:0];
		end else begin : g_vw1
			assign act_vic_w2 = {{(2-WAY_W){1'b0}}, active_victim_way[WAY_W-1:0]};
			assign vic_way_w2 = {{(2-WAY_W){1'b0}}, victim_way_idx[WAY_W-1:0]};
		end
	endgenerate
	wire [1:0] act_vic_grp, act_vic_grp_b, vway_grp0, vway_grp1;
	generate
		if (WAY_W > 2) begin : g_vw_grp
			assign act_vic_grp   = {{(4-WAY_W){1'b0}}, active_victim_way[WAY_W-1:2]};
			assign act_vic_grp_b = {{(4-WAY_W){1'b0}}, active_victim_way_b[WAY_W-1:2]};
			assign vway_grp0     = {{(4-WAY_W){1'b0}}, vway_c[0][WAY_W-1:2]};
			assign vway_grp1     = {{(4-WAY_W){1'b0}}, vway_c[1][WAY_W-1:2]};
		end else begin : g_vw_nogrp
			assign act_vic_grp   = 2'd0;
			assign act_vic_grp_b = 2'd0;
			assign vway_grp0     = 2'd0;
			assign vway_grp1     = 2'd0;
		end
	endgenerate
	wire [LA_W-1:0] flush_line_addr = {flush_line_tag, flush_set};

	/* Pipelined 3-chunk am_sub range check for <= 8 cmos3 and zero raw relational ops */
	reg [LA_W-1:0] flush_line_addr_r;
	(* keep = "true", dont_touch = "true" *) reg            flush_in_range_r, flush_in_range_rb, flush_in_range_rc, flush_in_range_rd, flush_in_range_re;
	localparam integer CH_W = (LA_W + 2) / 3;
	wire [2:0] base_lt_w, base_eq_w, lim_lt_w, lim_eq_w;
	reg  [2:0] base_lt_r, base_eq_r, lim_lt_r, lim_eq_r;
	genvar gc_r;
	generate
		for (gc_r = 0; gc_r < 3; gc_r = gc_r + 1) begin : g_rng_chk
			localparam integer R0 = gc_r * CH_W;
			localparam integer RW_L = (R0 + CH_W <= LA_W) ? CH_W : ((R0 < LA_W) ? (LA_W - R0) : 1);
			if (R0 < LA_W) begin : g_rng_act
				wire [RW_L-1:0] cur_c  = flush_line_addr_r[R0 +: RW_L];
				wire [RW_L-1:0] base_c = inv_base_r[R0 +: RW_L];
				wire [RW_L-1:0] lim_c  = inv_limit_r[R0 +: RW_L];
				wire [RW_L-1:0] db_c, dl_c;
				am_sub #(.W(RW_L)) u_sub_b (.a(cur_c), .b(base_c), .bi(1'b0), .d(db_c), .bo(base_lt_w[gc_r]));
				am_sub #(.W(RW_L)) u_sub_l (.a(cur_c), .b(lim_c),  .bi(1'b0), .d(dl_c), .bo(lim_lt_w[gc_r]));
				assign base_eq_w[gc_r] = (db_c == {RW_L{1'b0}});
				assign lim_eq_w[gc_r]  = (dl_c == {RW_L{1'b0}});
			end else begin : g_rng_pad
				assign base_lt_w[gc_r] = 1'b0;
				assign base_eq_w[gc_r] = 1'b1;
				assign lim_lt_w[gc_r]  = 1'b0;
				assign lim_eq_w[gc_r]  = 1'b1;
			end
		end
	endgenerate
	wire lt_base_all = base_lt_r[2] || (base_eq_r[2] && base_lt_r[1]) || (base_eq_r[2] && base_eq_r[1] && base_lt_r[0]);
	wire lt_lim_all  = lim_lt_r[2]  || (lim_eq_r[2]  && lim_lt_r[1])  || (lim_eq_r[2]  && lim_eq_r[1]  && lim_lt_r[0]);
	wire in_range_comb = !inv_range_r || (!lt_base_all && lt_lim_all);
	wire unused_lim_eq0 = lim_eq_r[0];

	/* Unconditional zero-enable address pipeline (every FF FO <= 9) */
	always @(posedge clk or posedge l2_rst_high) begin : p_addr_pipe
		integer ai, aj;
		if (l2_rst_high) begin
			st_fl_mux_tr <= {WAYS{1'b0}};
			st_fl_mux_tm <= {WAYS{1'b0}};
			st_fl_mux_bm <= {WAYS{1'b0}};
			st_fl_mux_mm <= {WAYS{1'b0}};
			st_fl_mux_mb <= {WAYS{1'b0}};
			for (ai = 0; ai < WAYS; ai = ai + 1) begin
				req_set_w[ai]      <= {SET_W{1'b0}};
				fl_set_w[ai]       <= {SET_W{1'b0}};
				tag_raddr_r[ai]    <= {SET_W{1'b0}};
				tag_raddr_m[ai]    <= {SET_W{1'b0}};
				bram_raddr_m[ai]   <= {SET_W{1'b0}};
				meta_raddr_ma[ai]  <= {SET_W{1'b0}};
				meta_raddr_mb[ai]  <= {SET_W{1'b0}};
				meta_raddr_mux_lo[ai] <= {SET_W{1'b0}};
				meta_raddr_mux_hi[ai] <= {SET_W{1'b0}};
				for (aj = 0; aj < N_MRG; aj = aj + 1)
					meta_raddr_g[ai][aj] <= {SET_W{1'b0}};
				for (aj = 0; aj < N_BGRP; aj = aj + 1) begin
					bram_raddr[ai][aj] <= {SET_W{1'b0}};
					bram_waddr[ai][aj] <= {SET_W{1'b0}};
				end
			end
		end else begin
			for (ai = 0; ai < WAYS; ai = ai + 1) begin
				req_set_w[ai]      <= req_set_l1[ai >> 3];
				fl_set_w[ai]       <= flush_set_c[ai >> 3];
				st_fl_mux_tr[ai]   <= st_fl_mux_g[ai >> 1];
				st_fl_mux_tm[ai]   <= st_fl_mux_g[ai >> 1];
				st_fl_mux_bm[ai]   <= st_fl_mux_g[ai >> 1];
				st_fl_mux_mm[ai]   <= st_fl_mux_g[ai >> 1];
				st_fl_mux_mb[ai]   <= st_fl_mux_g[ai >> 1];
				tag_raddr_r[ai]    <= st_fl_mux_tr[ai] ? fl_set_w[ai] : req_set_w[ai];
				dirty_raddr_r[ai]  <= st_fl_mux_tr[ai] ? fl_set_w[ai] : req_set_w[ai];
				tag_raddr_m[ai]    <= st_fl_mux_tm[ai] ? fl_set_w[ai] : req_set_w[ai];
				bram_raddr_m[ai]   <= st_fl_mux_bm[ai] ? fl_set_w[ai] : req_set_w[ai];
				meta_raddr_ma[ai]  <= st_fl_mux_mm[ai] ? fl_set_w[ai] : req_set_w[ai];
				meta_raddr_mb[ai]  <= st_fl_mux_mb[ai] ? fl_set_w[ai] : req_set_w[ai];
				meta_raddr_mux_lo[ai] <= meta_raddr_ma[ai];
				meta_raddr_mux_hi[ai] <= meta_raddr_ma[ai];
				for (aj = 0; aj < N_MRG; aj = aj + 1)
					meta_raddr_g[ai][aj] <= (aj < N_MRG_H) ? meta_raddr_ma[ai] : meta_raddr_mb[ai];
				for (aj = 0; aj < N_BGRP; aj = aj + 1) begin
					bram_raddr[ai][aj] <= bram_raddr_m[ai];
					bram_waddr[ai][aj] <= tag_raddr_m[ai];
				end
			end
		end
	end

	/* Registered m_rsp boundary + replicated write/read pulse FFs (FO <= 7) */
	reg                  m_rsp_valid_q, m_rsp_valid_qb, m_rsp_write_q, m_rsp_write_qb, m_rsp_error_q;
	reg [UW-1:0]         m_rsp_user_q;
	reg [LINE_BITS-1:0]  m_rsp_rdata_q;
	(* keep = "true", dont_touch = "true" *) reg [18:0] m_rsp_wg_q;
	(* keep = "true", dont_touch = "true" *) reg [11:0] m_rsp_rg_q;
	always @(posedge clk or posedge l2_rst_high) begin
		if (l2_rst_high) begin
			m_rsp_valid_q  <= 1'b0;
			m_rsp_valid_qb <= 1'b0;
			m_rsp_write_q  <= 1'b0;
			m_rsp_write_qb <= 1'b0;
			m_rsp_error_q  <= 1'b0;
			m_rsp_user_q   <= {UW{1'b0}};
			m_rsp_wg_q     <= 19'd0;
			m_rsp_rg_q     <= 12'd0;
		end else begin
			m_rsp_valid_q  <= m_rsp_valid;
			m_rsp_valid_qb <= m_rsp_valid;
			m_rsp_write_q  <= m_rsp_write;
			m_rsp_write_qb <= m_rsp_write;
			m_rsp_error_q  <= m_rsp_error;
			m_rsp_user_q   <= m_rsp_user;
			m_rsp_wg_q     <= {19{m_rsp_valid &&  m_rsp_write}};
			m_rsp_rg_q     <= {12{m_rsp_valid && !m_rsp_write}};
		end
	end
	always @(posedge clk) begin
		m_rsp_rdata_q <= m_rsp_rdata;
	end

	/* Bounded fanout combinational gates (s_req_valid <= 11 loads) */
	wire [1:0] rf_m_go_q;
	wire [3:0] fr_m_go_q;
	wire [8:0] ev_m_go_q;
	wire [1:0] fw_m_go_q;
	wire [5:0] accept_idle_fl_g;
	wire [3:0] start_fl_g;
`ifdef SYNTH_KINTEX7
	wire s_req_valid_g, s_req_high_g;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srv_g (.I0(s_req_valid), .O(s_req_valid_g));
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srh_g (.I0(s_req_high), .O(s_req_high_g));
`else
	wire s_req_valid_g = s_req_valid, s_req_high_g = s_req_high;
`endif
	wire accept_main_w;
	genvar gq;
	generate
		for (gq = 0; gq < 9; gq = gq + 1) begin : g_quad_ctl
			assign ev_m_go_q[gq] = st_ev_q[gq] && ((gq == 4 || gq == 5) ? m_rsp_wg_q[10] : m_rsp_wg_q[gq / 3]);
			if (gq < 6) begin : g_q6
				localparam integer ST_IDX = ((gq < 4) ? (gq * 2) : ((gq == 4) ? 5 : 7)) % N_GRP;
				assign accept_idle_fl_g[gq] =
					s_req_valid_g && ((st_idle_c[ST_IDX] && (s_req_high_g || (!ctrl_inv_valid && !flush))) ||
					                  (st_flush_c[ST_IDX] && s_req_high_g));
			end
			if (gq < 4) begin : g_q4
				assign fr_m_go_q[gq] = st_fr_q[gq]      && !inv_clean_r && flush_in_range_r;
				assign start_fl_g[gq] = st_idle_c[gq] &&
				                        !(s_req_valid && (s_req_high || (!ctrl_inv_valid && !flush))) &&
				                        ((ctrl_inv_valid && !inv_active_c) || flush);
			end
			if (gq < 2) begin : g_half_ctl
				assign rf_m_go_q[gq] = st_rf_wait_q[gq] && m_rsp_rg_q[0];
				assign fw_m_go_q[gq] = st_fw_q[gq] && m_rsp_wg_q[5];
			end
		end
	endgenerate
`ifdef SYNTH_KINTEX7
	wire s_req_high_b;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h2)) u_srh_b (.I0(s_req_high), .O(s_req_high_b));
`else
	wire s_req_high_b = s_req_high;
`endif
	wire accept_fl_high_w = s_req_valid && s_req_high_b;
	wire accept_idle_w = s_req_valid && st_idle_main_g && (s_req_high || (!ctrl_inv_valid && !flush));
	wire accept_fla_w  = accept_fl_high_w && st_fl_main_g[0];
	wire accept_flb0_w = accept_fl_high_w && st_fl_main_g[1];
	wire accept_flb1_w = accept_fl_high_w && st_fl_main_g[2];
	wire accept_fls_w  = accept_fl_high_w && st_fl_main_g[3];
	assign accept_main_w = accept_idle_w || accept_fls_w;

	assign s_req_ready = (state_c == S_IDLE && ((!ctrl_inv_valid && !flush) || s_req_high)) ||
	                     (state_c == S_FLUSH_STEP && s_req_high);
	assign idle = (state_c == S_IDLE);

	/* Pipelined capture of incoming request metadata (port_fo <= 3, FF FO <= 15) */
	always @(posedge clk or posedge l2_rst_high) begin : p_req_cap
		if (l2_rst_high) begin
			s_req_line_q0 <= {LA_W{1'b0}};
			s_req_line_q1 <= {LA_W{1'b0}};
			s_req_user_q0 <= {UW{1'b0}};
			s_req_user_q1 <= {UW{1'b0}};
			req_write     <= 1'b0;
			req_write_a   <= 1'b0;
			req_write_b   <= 1'b0;
			req_write_b2  <= 1'b0;
			req_line      <= {LA_W{1'b0}};
			req_tag_ca    <= {TAG_W{1'b0}};
			req_tag_cb    <= {TAG_W{1'b0}};
			req_tag_wa    <= {TAG_W{1'b0}};
			req_tag_wb    <= {TAG_W{1'b0}};
			req_user      <= {UW{1'b0}};
			req_id        <= 1'b0;
			req_nc        <= 1'b0;
			req_nc_a      <= 1'b0;
			req_nc_b1     <= 1'b0;
			req_nc_b2     <= 1'b0;
			req_nc_b3     <= 1'b0;
			req_nc_b4     <= 1'b0;
			req_high      <= 1'b0;
		end else begin
			s_req_line_q0 <= s_req_line;
			s_req_line_q1 <= s_req_line_q0;
			s_req_user_q0 <= s_req_user;
			s_req_user_q1 <= s_req_user_q0;
			if (st_idle_fl_c[2]) begin
				req_write   <= s_req_write;
				req_write_a <= s_req_write;
				req_write_b  <= s_req_write;
				req_write_b2 <= s_req_write;
				req_nc    <= s_req_nc;
				req_nc_a  <= s_req_nc;
				req_nc_b1 <= s_req_nc;
				req_nc_b2 <= s_req_nc;
				req_nc_b3 <= s_req_nc;
				req_nc_b4 <= s_req_nc;
				req_id    <= s_req_id;
				req_high  <= s_req_high;
			end
			if (rw_p1_c[0])  req_line[6:0]          <= s_req_line_q1[6:0];
			if (rw_p1_c[1])  req_line[13:7]         <= s_req_line_q1[13:7];
			if (rw_p1_c[2])  req_line[19:14]        <= s_req_line_q1[19:14];
			if (rw_p1_c[3])  req_line[LA_W-1:20]    <= s_req_line_q1[LA_W-1:20];
			if (rw_p1_c[4])  req_tag_ca[8:0]        <= s_req_line_q1[SET_W +: 9];
			if (rw_p1_c[5])  req_tag_ca[TAG_W-1:9]  <= s_req_line_q1[LA_W-1:SET_W+9];
			if (rw_p1_c[10]) req_tag_cb[8:0]        <= s_req_line_q1[SET_W +: 9];
			if (rw_p1_c[7])  req_tag_cb[TAG_W-1:9]  <= s_req_line_q1[LA_W-1:SET_W+9];
			if (rw_p1_c[8])  req_user[10:0]         <= s_req_user_q1[10:0];
			if (rw_p1_c[9])  req_user[UW-1:11]      <= s_req_user_q1[UW-1:11];
			if (rw_p2_c[4])  req_tag_wa[5:0]        <= req_line[SET_W +: 6];
			if (rw_p2_c[5])  req_tag_wb[5:0]        <= req_line[SET_W +: 6];
			if (rw_p2_c[6])  req_tag_wa[TAG_W-1:6]  <= req_line[LA_W-1:SET_W+6];
			if (rw_p2_c[7])  req_tag_wb[TAG_W-1:6]  <= req_line[LA_W-1:SET_W+6];
		end
	end

	/* Flush/invalidate descriptor capture (zero primary s_req_valid fanout) */
	always @(posedge clk or posedge l2_rst_high) begin : p_inv_cap
		if (l2_rst_high) begin
			inv_clean_r  <= 1'b0;
			inv_clean_rb <= 1'b0;
			inv_clean_rc <= 1'b0;
			inv_clean_rd <= 1'b0;
			inv_clean_re <= 1'b0;
			inv_range_r  <= 1'b0;
			inv_base_r   <= {LA_W{1'b0}};
			inv_limit_r  <= {LA_W{1'b0}};
		end else begin
			if (start_fl_g[2]) begin
				inv_clean_r  <= ctrl_inv_valid ? ctrl_inv_clean : 1'b1;
				inv_clean_rb <= ctrl_inv_valid ? ctrl_inv_clean : 1'b1;
				inv_clean_rc <= ctrl_inv_valid ? ctrl_inv_clean : 1'b1;
				inv_clean_rd <= ctrl_inv_valid ? ctrl_inv_clean : 1'b1;
				inv_clean_re <= ctrl_inv_valid ? ctrl_inv_clean : 1'b1;
				inv_range_r  <= ctrl_inv_valid ? ctrl_inv_range : 1'b0;
			end
			if (st_idle_inv_c[0]) inv_base_r[8:0]        <= ctrl_inv_base[8:0];
			if (st_idle_inv_c[1]) inv_base_r[17:9]       <= ctrl_inv_base[17:9];
			if (st_idle_inv_c[2]) inv_base_r[LA_W-1:18]  <= ctrl_inv_base[LA_W-1:18];
			if (st_idle_inv_c[3]) inv_limit_r[8:0]       <= ctrl_inv_limit[8:0];
			if (st_idle_inv_c[4]) inv_limit_r[17:9]      <= ctrl_inv_limit[17:9];
			if (st_idle_inv_c[5]) inv_limit_r[LA_W-1:18] <= ctrl_inv_limit[LA_W-1:18];
		end
	end

	/* Sliced s_rsp_user (<= 7 FFs per control copy) */
	genvar gu;
	generate
		for (gu = 0; gu < N_UCH; gu = gu + 1) begin : g_rsp_u
			localparam integer U0 = gu * UW_CH;
			localparam integer WU = (U0 + UW_CH <= UW) ? UW_CH : (UW - U0);
			always @(posedge clk or posedge l2_rst_high) begin
				if (l2_rst_high) begin
					s_rsp_user[U0 +: WU] <= {WU{1'b0}};
				end else if (st_lk_rsp_u[gu] || st_wc_p1_u[gu]) begin
					s_rsp_user[U0 +: WU] <= req_user[U0 +: WU];
				end else if (st_by_u[gu] && m_rsp_valid_q && (m_rsp_write_q == req_write)) begin
					s_rsp_user[U0 +: WU] <= m_rsp_user_q[U0 +: WU];
				end
			end
		end
	endgenerate

	/* Sliced m_req_line, m_req_user, m_req_key, m_req_write, m_req_id (FO <= 13) */
	wire [LA_W-1:0] evict_line_bus = {victim_tag_r, req_set};
	always @(posedge clk or posedge l2_rst_high) begin
		if (l2_rst_high) begin
			m_req_line  <= {LA_W{1'b0}};
			m_req_user  <= {UW{1'b0}};
			m_req_key   <= 8'd0;
			m_req_write <= 1'b0;
			m_req_id    <= 1'b0;
		end else begin
			if (st_lk_m[0]) begin
				if (req_nc_m[0])
					m_req_line[5:0] <= req_line[5:0];
				else if (!hit_r_m[0])
					m_req_line[5:0] <= victim_dirty_ctl[0] ? evict_line_bus[5:0] : req_line[5:0];
			end else if (ev_m_go_q[0]) begin
				m_req_line[5:0] <= req_line[5:0];
			end else if (st_fr_m[0]) begin
				m_req_line[5:0] <= flush_line_addr_r[5:0];
			end

			if (st_lk_m[1]) begin
				if (req_nc_m[1])
					m_req_line[11:6] <= req_line[11:6];
				else if (!hit_r_m[1])
					m_req_line[11:6] <= victim_dirty_ctl[1] ? evict_line_bus[11:6] : req_line[11:6];
			end else if (ev_m_go_q[1]) begin
				m_req_line[11:6] <= req_line[11:6];
			end else if (st_fr_m[1]) begin
				m_req_line[11:6] <= flush_line_addr_r[11:6];
			end

			if (st_lk_m[2]) begin
				if (req_nc_m[2])
					m_req_line[17:12] <= req_line[17:12];
				else if (!hit_r_m[2])
					m_req_line[17:12] <= victim_dirty_ctl[2] ? evict_line_bus[17:12] : req_line[17:12];
			end else if (ev_m_go_q[2]) begin
				m_req_line[17:12] <= req_line[17:12];
			end else if (st_fr_m[2]) begin
				m_req_line[17:12] <= flush_line_addr_r[17:12];
			end

			if (st_lk_m[3]) begin
				if (req_nc_m[3])
					m_req_line[21:18] <= req_line[21:18];
				else if (!hit_r_m[3])
					m_req_line[21:18] <= victim_dirty_ctl[3] ? evict_line_bus[21:18] : req_line[21:18];
			end else if (ev_m_go_q[3]) begin
				m_req_line[21:18] <= req_line[21:18];
			end else if (st_fr_m[3]) begin
				m_req_line[21:18] <= flush_line_addr_r[21:18];
			end

			if (st_lk_m[9]) begin
				if (req_nc_m[9])
					m_req_line[LA_W-1:22] <= req_line[LA_W-1:22];
				else if (!hit_r_m[9])
					m_req_line[LA_W-1:22] <= victim_dirty_ctl[11] ? evict_line_bus[LA_W-1:22] : req_line[LA_W-1:22];
			end else if (ev_m_go_q[8]) begin
				m_req_line[LA_W-1:22] <= req_line[LA_W-1:22];
			end else if (st_fr_m[8]) begin
				m_req_line[LA_W-1:22] <= flush_line_addr_r[LA_W-1:22];
			end

			if (st_lk_m[4]) begin
				if (req_nc_m[4])
					m_req_user[6:0] <= req_user[6:0];
				else if (!hit_r_m[4])
					m_req_user[6:0] <= victim_dirty_ctl[4] ? 7'd0 : req_user[6:0];
			end else if (ev_m_go_q[4]) begin
				m_req_user[6:0] <= req_user[6:0];
			end else if (st_fr_m[4]) begin
				m_req_user[6:0] <= 7'd0;
			end

			if (st_lk_m[5]) begin
				if (req_nc_m[5])
					m_req_user[13:7] <= req_user[13:7];
				else if (!hit_r_m[5])
					m_req_user[13:7] <= victim_dirty_ctl[5] ? 7'd0 : req_user[13:7];
			end else if (ev_m_go_q[5]) begin
				m_req_user[13:7] <= req_user[13:7];
			end else if (st_fr_m[5]) begin
				m_req_user[13:7] <= 7'd0;
			end

			if (st_lk_m[6]) begin
				if (req_nc_m[6])
					m_req_user[UW-1:14] <= req_user[UW-1:14];
				else if (!hit_r_m[6])
					m_req_user[UW-1:14] <= victim_dirty_ctl[6] ? {(UW-14){1'b0}} : req_user[UW-1:14];
			end else if (ev_m_go_q[5]) begin
				m_req_user[UW-1:14] <= req_user[UW-1:14];
			end else if (st_fr_m[6]) begin
				m_req_user[UW-1:14] <= {(UW-14){1'b0}};
			end

			if (st_lk_m[7]) begin
				m_req_key[5:0] <= req_nc_m[7] ? req_user[13:8] : (victim_dirty_ctl[7] ? 6'h3E : req_user[13:8]);
			end else if (ev_m_go_q[6]) begin
				m_req_key[5:0] <= req_user[13:8];
			end else if (st_fr_m[7]) begin
				m_req_key[5:0] <= 6'h3E;
			end

			if (st_lk_m[8]) begin
				m_req_key[7:6] <= req_nc_m[8] ? req_user[15:14] : (victim_dirty_ctl[8] ? 2'b11 : req_user[15:14]);
				m_req_write    <= req_nc_m[8] ? req_write_m[8] : victim_dirty_ctl[8];
				m_req_id       <= req_id;
			end else if (ev_m_go_q[6]) begin
				m_req_key[7:6] <= req_user[15:14];
				m_req_write    <= 1'b0;
				m_req_id       <= req_id;
			end else if (st_fr_m[9]) begin
				m_req_key[7:6] <= 2'b11;
				m_req_write    <= 1'b1;
				m_req_id       <= 1'b0;
			end
		end
	end

	/* Replicated slice-tree enable registers (fanout <= 14 everywhere, 1-hot pulse driven) */
	integer gi, gj, gk;
	always @(posedge clk or posedge l2_rst_high) begin
		if (l2_rst_high) begin
			st_idle_c     <= {N_GRP{1'b1}};
			st_flush_c    <= {N_GRP{1'b0}};
			st_fl_mux_g   <= 8'd0;
			st_by_ret_g   <= {N_GRP{1'b0}};
			st_idle_fl_c  <= 3'h7;
			st_idle_inv_c <= 6'b111111;
			cap_wdata_g   <= {N_GRP{1'b0}};
			cap_wdata_s   <= {NSL{1'b0}};
			fl_is_max_g   <= 2'b00;
			st_lookup_gr  <= {N_GRP{1'b0}};
			st_lookup_gm  <= {N_GRP{1'b0}};
			st_lookup_gb1 <= {N_GRP{1'b0}};
			st_lookup_gb2 <= {N_GRP{1'b0}};
			st_lookup_gp  <= {N_GRP{1'b0}};
			st_lookup_sr  <= {NSL{1'b0}};
			st_lookup_sm  <= {NSL{1'b0}};
			st_lookup_sb1 <= {NSL{1'b0}};
			st_lookup_sb2 <= {NSL{1'b0}};
			st_lookup_sp  <= {NSL{1'b0}};
			st_wcommit_g  <= {N_GRP{1'b0}};
			st_wcommit_s  <= {NSL{1'b0}};
			st_fread_g    <= {N_GRP{1'b0}};
			st_fread_s    <= {NSL{1'b0}};
			st_req_hold_g <= {N_GRP{1'b0}};
			st_req_hold_s <= {NSL{1'b0}};
			st_rf_wait_g  <= {N_GRP{1'b0}};
			st_rf_wait_s  <= {NSL{1'b0}};
			st_rf_wait_q  <= 4'd0;
			st_fr_q       <= 4'd0;
			st_lk_w       <= {WAYS{1'b0}};
			rf_m_go_r     <= {WAYS{1'b0}};
			rf_err_r      <= 2'b00;
			st_lk_plru    <= 1'b0;
			rf_m_go_plru_lo <= 1'b0;
			rf_m_go_plru_hi <= 1'b0;
			st_ev_q       <= 9'd0;
			st_fw_q       <= 2'd0;
			st_by_q       <= 1'b0;
			st_lk_m       <= 10'd0;
			req_nc_m      <= 24'd0;
			req_write_m   <= 24'd0;
			req_write_ma1 <= 1'b0;
			req_write_ma2 <= 1'b0;
			req_write_mb  <= 1'b0;
			req_write_mc  <= 1'b0;
			hit_r_m       <= 24'd0;
			hit_a         <= 1'b0;
			hit_b         <= 1'b0;
			st_fr_m       <= 10'd0;
			st_evw_m      <= 10'd0;
			saved_fl_c    <= 8'd0;
			st_lk_rsp_u   <= {N_UCH{1'b0}};
			st_wc_p1_u    <= {N_UCH{1'b0}};
			st_by_u       <= {N_UCH{1'b0}};
			st_fl_sd_q    <= 2'd0;
			st_lk_meta_c  <= 4'd0;
			st_lk_vtag_c  <= 3'd0;
			st_frw_p0_c   <= 2'd0;
			st_frw_p4_c   <= 4'd0;
			set_has_dirty_ctl <= 8'd0;
			inv_active_c  <= 1'b0;
			lk_ret_idle_g <= {N_GRP{1'b0}};
			victim_dirty_be  <= {N_GRP{1'b0}};
			victim_dirty_ctl <= 13'd0;
			m_be_lk_g     <= {(2*N_GRP){1'b0}};
			m_be_fr_g     <= {(2*N_GRP){1'b0}};
			for (gi = 0; gi < 6; gi = gi + 1)
				vway_c[gi] <= {WAY_W{1'b0}};
			for (gi = 0; gi < 8; gi = gi + 1) begin
				avw_q[gi]   <= 2'd0;
				vway_tq[gi] <= 2'd0;
			end
			way_hit_r     <= {WAYS{1'b0}};
			way_vd_r      <= {WAYS{1'b0}};
			vd_r_a        <= 1'b0;
			vd_r_b        <= 1'b0;
			vd_r_c        <= 1'b0;
			plru_lk_hit_s <= 15'd0;
			meta_wr_all_g <= 8'd0;
			req_nc_g      <= {N_GRP{1'b0}};
			req_nc_s      <= {NSL{1'b0}};
			req_write_g   <= {N_GRP{1'b0}};
			req_write_g2  <= {N_GRP{1'b0}};
			req_write_s   <= {NSL{1'b0}};
			req_write_s2  <= {NSL{1'b0}};
			hit_g         <= {N_GRP{1'b0}};
			hit_s         <= {NSL{1'b0}};
			victim_dirty_g <= {N_GRP{1'b0}};
			victim_dirty_s <= {NSL{1'b0}};
			hit_way_g     <= {(N_GRP*WAY_W){1'b0}};
			hit_way_s_lo  <= {(NSL*WAY_W){1'b0}};
			hit_way_s_hi  <= {(NSL*WAY_W){1'b0}};
			evict_way_g   <= {(N_GRP*WAY_W){1'b0}};
			evict_way_s_lo <= {(NSL*WAY_W){1'b0}};
			evict_way_s_hi <= {(NSL*WAY_W){1'b0}};
			for (gi = 0; gi < 2; gi = gi + 1) begin
				req_set_l1[gi]  <= {SET_W{1'b0}};
				flush_set_c[gi] <= {SET_W{1'b0}};
			end
			rw_p1_c    <= 11'd0;
			rw_p2_c    <= 8'd0;
			rw_p3_c    <= 1'b0;
			rw_p4_c    <= 4'd0;
			rw_p5_c    <= 4'd0;
			rw_p6_c    <= 9'd0;
			rw_p7_c    <= 14'd0;
			rw_p8_c    <= 7'd0;
			rw_p9_c    <= 4'd0;
			st_lk_tq_c <= 8'd0;
			fs_p8_c    <= 8'd0;
			state_lk_q    <= 8'd0;
			state_wc1_q   <= 3'd0;
			state_flrd_q  <= 3'd0;
			st_idle_fl_s_unused <= 1'b0;
			lk_we_w <= {WAYS{1'b0}};
			meta_req_write <= {WAYS{1'b0}};
			for (gi = 0; gi < WAYS; gi = gi + 1) begin
				bram_we_b[gi]    <= {NB_RAM{1'b0}};
				lk_we_way[gi]    <= {N_BGRP{1'b0}};
				rf_we_way[gi]    <= {N_BGRP{1'b0}};
				tag_we_lo0_r[gi] <= 1'b0;
				tag_we_lo1_r[gi] <= 1'b0;
				tag_we_hi0_r[gi] <= 1'b0;
				tag_we_hi1_r[gi] <= 1'b0;
				dirty_wr_en[gi]  <= 1'b0;
				dirty_wr_val[gi] <= 1'b0;
				way_v_set_g[gi]  <= {N_VBG{1'b0}};
				way_v_clr_g[gi]  <= {N_VBG{1'b0}};
			end
			plru_wr_en_lo_r <= 1'b0;
			plru_wr_en_hi_r <= 1'b0;
			plru_wr_data_r  <= 15'd0;
		end else begin
			/* Default clear single-cycle write pulses */
			for (gi = 0; gi < WAYS; gi = gi + 1) begin
				bram_we_b[gi]    <= {NB_RAM{1'b0}};
				tag_we_lo0_r[gi] <= 1'b0;
				tag_we_lo1_r[gi] <= 1'b0;
				tag_we_hi0_r[gi] <= 1'b0;
				tag_we_hi1_r[gi] <= 1'b0;
				dirty_wr_en[gi]  <= 1'b0;
				way_v_set_g[gi]  <= {N_VBG{1'b0}};
				way_v_clr_g[gi]  <= {N_VBG{1'b0}};
			end
			plru_wr_en_lo_r <= 1'b0;
			plru_wr_en_hi_r <= 1'b0;
			meta_wr_all_g   <= 8'd0;
			rf_m_go_r       <= {WAYS{1'b0}};
			rf_err_r        <= 2'b00;
			rf_m_go_plru_lo <= 1'b0;
			rf_m_go_plru_hi <= 1'b0;
			st_evw_m        <= 10'd0;
			if (!ctrl_inv_valid)
				inv_active_c <= 1'b0;

			/* Stage refill write pulses by 1 cycle to align with bram_wdata_*2_r */
			if (rf_m_go_q[0] && !m_rsp_error_q) begin
				rf_m_go_r[(WAYS/2)-1:0] <= {(WAYS/2){1'b1}};
				rf_m_go_plru_lo         <= 1'b1;
				rf_m_go_plru_hi         <= 1'b1;
			end
			if (rf_m_go_q[1] && !m_rsp_error_q)
				rf_m_go_r[WAYS-1:(WAYS/2)] <= {(WAYS - WAYS/2){1'b1}};
			if (rf_m_go_q[0] && m_rsp_error_q)
				rf_err_r[0] <= 1'b1;
			if (rf_m_go_q[1] && m_rsp_error_q)
				rf_err_r[1] <= 1'b1;
			if (ev_m_go_q[7]) st_evw_m[3:0] <= 4'hF;

			/* Unconditional fanout of slice FFs (zero shared enable trees) */
			for (gi = 0; gi < WAYS; gi = gi + 1) begin
				lk_we_way[gi] <= {N_BGRP{lk_we_w[gi]}};
				rf_we_way[gi] <= {N_BGRP{meta_vic_match[gi]}};
			end
			for (gi = 0; gi < NSL; gi = gi + 1) begin
				req_nc_s[gi]       <= req_nc_g[gi >> 3];
				req_write_s[gi]    <= req_write_g[gi >> 3];
				req_write_s2[gi]   <= req_write_g2[gi >> 3];
				hit_s[gi]          <= hit_g[gi >> 3];
				victim_dirty_s[gi] <= victim_dirty_g[gi >> 3];
				hit_way_s_lo[gi*WAY_W +: WAY_W]   <= hit_way_g[(gi >> 3)*WAY_W +: WAY_W];
				hit_way_s_hi[gi*WAY_W +: WAY_W]   <= hit_way_g[(gi >> 3)*WAY_W +: WAY_W];
				evict_way_s_lo[gi*WAY_W +: WAY_W] <= evict_way_g[(gi >> 3)*WAY_W +: WAY_W];
				evict_way_s_hi[gi*WAY_W +: WAY_W] <= evict_way_g[(gi >> 3)*WAY_W +: WAY_W];
				st_lookup_sr[gi]   <= st_lookup_gr[gi >> 3];
				st_lookup_sm[gi]   <= st_lookup_gm[gi >> 3];
				st_lookup_sb1[gi]  <= st_lookup_gb1[gi >> 3];
				st_lookup_sb2[gi]  <= st_lookup_gb2[gi >> 3];
				st_lookup_sp[gi]   <= st_lookup_gp[gi >> 3];
				st_wcommit_s[gi]   <= st_wcommit_g[gi >> 3];
				st_fread_s[gi]     <= st_fread_g[gi >> 3];
				st_req_hold_s[gi]  <= st_req_hold_g[gi >> 3];
				st_rf_wait_s[gi]   <= st_rf_wait_g[gi >> 3];
				cap_wdata_s[gi]    <= cap_wdata_g[gi >> 3];
			end

			/* Replicated capture flags (3 bits total, 1 per target group) */
			for (gi = 0; gi < 3; gi = gi + 1) begin
				if (accept_idle_fl_g[(gi == 2) ? 3 : gi])
					st_idle_fl_c[gi] <= 1'b0;
				else if (st_wcommit_g[(gi == 2) ? 3 : gi] ||
				         (st_lookup_gb2[(gi == 2) ? 3 : gi] && lk_ret_idle_g[(gi == 2) ? 3 : gi]) ||
				         st_by_ret_g[(gi == 2) ? 3 : gi] || st_idle_c[(gi == 2) ? 3 : gi] ||
				         st_flush_c[(gi == 2) ? 3 : gi])
					st_idle_fl_c[gi] <= 1'b1;
			end

			/* BRAM/metadata write enables driven per way x bank group (<= 8 loads/gate) */
			for (gi = 0; gi < WAYS; gi = gi + 1) begin
				for (gj = 0; gj < NB_RAM; gj = gj + 1) begin
					if ((st_lk_w[gi] && lk_we_way[gi][gj >> 3]) ||
					    (rf_m_go_r[gi] && rf_we_way[gi][gj >> 3]))
						bram_we_b[gi][gj] <= 1'b1;
				end
				if (rf_m_go_r[gi] && rf_we_way[gi][0]) begin
					tag_we_lo0_r[gi] <= 1'b1;
					tag_we_lo1_r[gi] <= 1'b1;
					tag_we_hi0_r[gi] <= 1'b1;
					tag_we_hi1_r[gi] <= 1'b1;
				end
				if (st_lk_w[gi] && meta_lk_dirty[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b1;
				end else if (st_evw_m[gi >> 2] && meta_vic_match[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b0;
				end else if (rf_m_go_r[gi] && meta_vic_match[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= meta_req_write[gi];
					way_v_set_g[gi]  <= {N_VBG{1'b1}};
				end else if (rf_err_r[gi >> 3] && meta_vic_match[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b0;
					way_v_clr_g[gi]  <= {N_VBG{1'b1}};
				end else if (fw_m_go_q[gi >> 3] && meta_vic_match[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b0;
					way_v_clr_g[gi]  <= {N_VBG{1'b1}};
				end else if (fr_m_go_q[gi >> 2] && meta_vic_match[gi]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b0;
					way_v_clr_g[gi]  <= {N_VBG{1'b1}};
				end else if (meta_wr_all_g[gi >> 1]) begin
					dirty_wr_en[gi]  <= 1'b1;
					dirty_wr_val[gi] <= 1'b0;
					way_v_clr_g[gi]  <= {N_VBG{1'b1}};
				end
			end

			if (st_lk_plru && plru_lk_hit_s[0]) begin
				plru_wr_en_lo_r <= 1'b1;
				plru_wr_data_r[7:0] <= plru_out_tree[7:0];
			end else if (rf_m_go_plru_lo) begin
				plru_wr_en_lo_r <= 1'b1;
				plru_wr_data_r[7:0] <= plru_out_tree[7:0];
			end
			if (st_lk_plru && plru_lk_hit_s[8]) begin
				plru_wr_en_hi_r <= 1'b1;
				plru_wr_data_r[14:8] <= plru_out_tree[14:8];
			end else if (rf_m_go_plru_hi) begin
				plru_wr_en_hi_r <= 1'b1;
				plru_wr_data_r[14:8] <= plru_out_tree[14:8];
			end

			/* Default clear transient group flags */
			st_lookup_gr  <= {N_GRP{1'b0}};
			st_lookup_gm  <= {N_GRP{1'b0}};
			st_lookup_gb1 <= {N_GRP{1'b0}};
			st_lookup_gb2 <= {N_GRP{1'b0}};
			st_lookup_gp  <= {N_GRP{1'b0}};
			st_wcommit_g  <= {N_GRP{1'b0}};
			st_fread_g    <= {N_GRP{1'b0}};
			st_by_ret_g   <= {N_GRP{1'b0}};
			cap_wdata_g   <= {N_GRP{1'b0}};
			st_lk_w       <= {WAYS{1'b0}};
			st_lk_plru    <= 1'b0;
			st_lk_m       <= 10'd0;
			st_lk_rsp_u   <= {N_UCH{1'b0}};
			st_wc_p1_u    <= {N_UCH{1'b0}};
			st_fl_sd_q    <= 2'd0;
			st_lk_meta_c  <= 4'd0;
			st_lk_vtag_c  <= 3'd0;
			st_frw_p0_c   <= 2'd0;
			st_frw_p4_c   <= 4'd0;
			m_be_lk_g     <= {(2*N_GRP){1'b0}};
			m_be_fr_g     <= {(2*N_GRP){1'b0}};
			rw_p1_c       <= 11'd0;
			rw_p2_c       <= 8'd0;
			rw_p3_c       <= 1'b0;
			rw_p4_c       <= 4'd0;
			rw_p5_c       <= 4'd0;
			rw_p6_c       <= 9'd0;
			rw_p7_c       <= 14'd0;
			rw_p8_c       <= 7'd0;
			rw_p9_c       <= 4'd0;
			st_lk_tq_c    <= 8'd0;
			fs_p8_c       <= 8'd0;
			state_lk_q    <= 8'd0;
			state_wc1_q   <= 3'd0;
			state_flrd_q  <= 3'd0;

			if (st_idle_fl_c[0]) req_set_l1[0] <= s_req_line[SET_W-1:0];
			if (st_idle_fl_c[1]) req_set_l1[1] <= s_req_line[SET_W-1:0];
			if (st_idle_c[0])    flush_set_c[0] <= {SET_W{1'b0}};
			if (st_idle_c[1])    flush_set_c[1] <= {SET_W{1'b0}};

			for (gi = 0; gi < N_GRP; gi = gi + 1) begin
				if (accept_idle_fl_g[gi >> 1]) begin
					st_idle_c[gi]   <= 1'b0;
					st_flush_c[gi]  <= 1'b0;
					if (st_flush_c[gi]) begin
						saved_fl_c[gi] <= 1'b1;
						if (N_GRP <= 4)
							saved_fl_c[4 + gi] <= 1'b1;
					end
				end else if (fs_p7_c[gi >> 1]) begin
					if (set_has_dirty_ctl[gi >> 2])
						st_flush_c[gi] <= 1'b0;
					else
						meta_wr_all_g[gi] <= 1'b1;
				end else if (fs_p8_c[gi] && fl_is_max_g[gi >> 2]) begin
					st_flush_c[gi]  <= 1'b0;
					st_idle_c[gi]   <= 1'b1;
				end
			end
			for (gi = 0; gi < 8; gi = gi + 1) begin
				if (accept_idle_fl_g[gi >> 1])
					st_fl_mux_g[gi] <= 1'b0;
				else if (!fs_p7_c[gi >> 1] && fs_p8_c[gi] && fl_is_max_g[gi >> 2])
					st_fl_mux_g[gi] <= 1'b0;
			end

			if (start_fl_g[0]) begin
				for (gi = 0; gi < 4; gi = gi + 1) begin
					st_idle_c[gi]   <= 1'b0;
					st_flush_c[gi]  <= 1'b1;
					st_fl_mux_g[gi] <= 1'b1;
				end
			end
			if (start_fl_g[1]) begin
				for (gi = 4; gi < N_GRP; gi = gi + 1) begin
					st_idle_c[gi]   <= 1'b0;
					st_flush_c[gi]  <= 1'b1;
				end
				st_fl_mux_g[7:4] <= 4'hF;
			end
			if (start_fl_g[2]) begin
				st_idle_inv_c <= 6'd0;
				inv_active_c  <= 1'b1;
			end

			/* 1-hot pulse chain for S_READ_WAIT (0 -> 9 -> state_lk_q) */
			if (rw_p0_c[0]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi < 4) cap_wdata_g[gi] <= 1'b1;
				rw_p1_c[2:0] <= 3'h7;
			end
			if (rw_p0_c[1]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi >= 4) cap_wdata_g[gi] <= 1'b1;
				rw_p1_c[5:3] <= 3'h7;
			end
			if (rw_p0_c[2]) begin
				lk_we_w[(WAYS/2)-1:0] <= {(WAYS/2){1'b0}};
				rw_p1_c[10:6]         <= 5'h1F;
			end

			if (rw_p1_c[0]) req_nc_g     <= {N_GRP{req_nc_a}};
			if (rw_p1_c[1]) req_write_g  <= {N_GRP{req_write_a}};
			if (rw_p1_c[2]) req_write_g2 <= {N_GRP{req_write_b}};
			if (rw_p1_c[4]) begin
				req_write_ma1 <= req_write_a;
				req_write_ma2 <= req_write_a;
				req_write_mb  <= req_write_b;
				req_write_mc  <= req_write_b;
			end
			if (rw_p1_c[5]) lk_we_w[WAYS-1:(WAYS/2)] <= {(WAYS - WAYS/2){1'b0}};
			if (rw_p1_c[6]) rw_p2_c <= 8'hFF;

			if (rw_p2_c[0]) begin
				req_nc_m[9:0] <= {10{req_nc_b1}};
				rw_p3_c       <= 1'b1;
			end
			if (rw_p2_c[1]) req_nc_m[23:10]    <= {14{req_nc_b2}};
			if (rw_p2_c[2]) req_write_m[9:0]   <= {10{req_write_ma1}};
			if (rw_p2_c[3]) req_write_m[23:10] <= {14{req_write_ma2}};
			if (rw_p2_c[4]) begin
				for (gi = 0; gi < (WAYS / 2); gi = gi + 1)
					meta_req_write[gi] <= req_write_mb;
			end
			if (rw_p2_c[5]) begin
				for (gi = WAYS / 2; gi < WAYS; gi = gi + 1)
					meta_req_write[gi] <= req_write_mc;
			end

			if (rw_p3_c) rw_p4_c <= 4'hF;

			if (rw_p4_c[0]) begin
				way_hit_r[(WAYS/2)-1:0] <= way_hit_w[(WAYS/2)-1:0];
				rw_p5_c                 <= 4'hF;
			end
			if (rw_p4_c[1])
				way_hit_r[WAYS-1:(WAYS/2)] <= way_hit_w[WAYS-1:(WAYS/2)];
			if (rw_p4_c[2]) begin
				for (gi = 0; gi < (WAYS / 2); gi = gi + 1)
					way_vd_r[gi] <= way_valid_r[gi] && way_dirty_r[gi];
			end
			if (rw_p4_c[3]) begin
				for (gi = WAYS / 2; gi < WAYS; gi = gi + 1)
					way_vd_r[gi] <= way_valid_r[gi] && way_dirty_r[gi];
			end

			if (rw_p5_c[0]) begin
				for (gi = 0; gi < (WAYS / 2); gi = gi + 1)
					lk_we_w[gi] <= !req_nc_a && req_write_a && way_hit_r[gi];
			end
			if (rw_p5_c[1]) begin
				for (gi = WAYS / 2; gi < WAYS; gi = gi + 1)
					lk_we_w[gi] <= !req_nc_b3 && req_write_b2 && way_hit_r[gi];
				for (gi = 0; gi < 4; gi = gi + 1)
					vway_tq[gi] <= vway_tq_m;
			end
			if (rw_p5_c[2]) begin
				for (gi = 4; gi < 8; gi = gi + 1)
					vway_tq[gi] <= vway_tq_m;
			end
			if (rw_p5_c[3])
				rw_p6_c <= 9'h1FF;

			if (rw_p6_c[0]) begin
				hit_g  <= {N_GRP{hit}};
				hit_a  <= hit;
				hit_b  <= hit;
				vd_r_a <= way_vd_r[victim_way_idx];
				vd_r_b <= way_vd_r[victim_way_idx];
				vd_r_c <= way_vd_r[victim_way_idx];
			end
			if (rw_p6_c[3]) lk_ret_idle_g  <= {N_GRP{!req_nc_a && hit_buf && !req_write_a}};
			if (rw_p6_c[4]) begin
				for (gi = 0; gi < 3; gi = gi + 1) vway_c[gi] <= victim_way_idx;
			end
			if (rw_p6_c[5]) begin
				for (gi = 3; gi < 6; gi = gi + 1) vway_c[gi] <= victim_way_idx;
			end
			if (rw_p6_c[6]) plru_lk_hit_s[7:0]  <= {8{!req_nc_b4 && hit_buf && !req_write_b2}};
			if (rw_p6_c[7]) begin
				plru_lk_hit_s[14:8] <= {7{!req_nc_b2 && hit_buf && !req_write_b}};
				rw_p7_c[6:0]        <= 7'h7F;
			end
			if (rw_p6_c[8]) begin
				st_lk_tq_c    <= 8'hFF;
				rw_p7_c[13:7] <= 7'h7F;
			end

			if (rw_p7_c[0]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 1 || gi == 2) hit_way_g[gi*WAY_W +: WAY_W] <= hit_way_r;
			end
			if (rw_p7_c[1]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 3 || gi == 4) hit_way_g[gi*WAY_W +: WAY_W] <= hit_way_rb;
			end
			if (rw_p7_c[2]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 5 || gi == 6) hit_way_g[gi*WAY_W +: WAY_W] <= hit_way_rb;
			end
			if (rw_p7_c[3]) begin
				hit_way_g[0 +: WAY_W] <= hit_way_r;
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi >= 7) hit_way_g[gi*WAY_W +: WAY_W] <= hit_way_rb;
			end
			if (rw_p7_c[4]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi < 2) evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[0];
			end
			if (rw_p7_c[5]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 2 || gi == 3) evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[0];
			end
			if (rw_p7_c[6]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 4 || gi == 5) evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[1];
			end
			if (rw_p7_c[7]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi >= 6) evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[1];
			end
			if (rw_p7_c[8]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					victim_dirty_g[gi] <= vd_r_a;
			end
			if (rw_p7_c[9])  victim_dirty_be  <= {N_GRP{vd_r_b}};
			if (rw_p7_c[10]) victim_dirty_ctl <= {13{vd_r_c}};
			if (rw_p7_c[11]) rw_p8_c <= 7'h7F;
			if (rw_p7_c[12]) hit_r_m[9:0]   <= {10{hit_a}};
			if (rw_p7_c[13]) hit_r_m[23:10] <= {14{hit_b}};

			if (rw_p8_c[0]) st_lookup_gr  <= {N_GRP{1'b1}};
			if (rw_p8_c[1]) st_lookup_gm  <= {N_GRP{1'b1}};
			if (rw_p8_c[2]) st_lookup_gb1 <= {N_GRP{1'b1}};
			if (rw_p8_c[3]) st_lookup_gb2 <= {N_GRP{1'b1}};
			if (rw_p8_c[4]) st_lookup_gp  <= {N_GRP{1'b1}};
			if (rw_p8_c[5]) m_be_lk_g     <= {(2*N_GRP){1'b1}};
			if (rw_p8_c[6]) begin
				st_lk_meta_c <= 4'hF;
				st_lk_vtag_c <= 3'h7;
				rw_p9_c      <= 4'hF;
			end

			if (rw_p9_c[0]) st_lk_w[WAYS/2-1:0]    <= {(WAYS/2){1'b1}};
			if (rw_p9_c[1]) st_lk_w[WAYS-1:WAYS/2] <= {(WAYS - WAYS/2){1'b1}};
			if (rw_p9_c[2]) begin
				st_lk_plru <= 1'b1;
				st_lk_m    <= 10'h3FF;
			end
			if (rw_p9_c[3]) begin
				st_lk_rsp_u <= {N_UCH{!req_nc_a && hit && !req_write}};
				state_lk_q  <= 8'hFF;
			end

			/* S_FLUSH_STEP / S_FLUSH_RWAIT slice enables */
			if (fs_p4_c[0]) st_fl_sd_q[0] <= 1'b1;
			if (fs_p4_c[1]) st_fl_sd_q[1] <= 1'b1;
			if (fs_p6_c)    set_has_dirty_ctl <= {8{set_has_dirty}};
			if (fs_p7_c[2]) fl_is_max_g <= {2{(flush_set == MAX_SET)}};
			if (fs_p7_c[0] && set_has_dirty_ctl[2]) begin
				for (gi = 0; gi < 3; gi = gi + 1) vway_c[gi] <= first_dirty_way_r;
			end
			if (fs_p7_c[1] && set_has_dirty_ctl[2]) begin
				for (gi = 3; gi < 6; gi = gi + 1) vway_c[gi] <= first_dirty_way_r;
			end
			if (fs_p7_c[3] && !set_has_dirty_ctl[3] && !accept_idle_fl_g[3])
				fs_p8_c <= 8'hFF;

			if (fs_p8_c[0] && !accept_idle_fl_g[4] && !fl_is_max_g[0])
				flush_set_c[0] <= next_flush_set;
			if (fs_p8_c[1] && !accept_idle_fl_g[5] && !fl_is_max_g[1])
				flush_set_c[1] <= next_flush_set;
			if (fs_p8_c[7] && !accept_idle_fl_g[3] && fl_is_max_g[1])
				st_idle_inv_c <= 6'b111111;

			if (frw_p0_c[0]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi < 2) evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[0];
				for (gi = 0; gi < 4; gi = gi + 1)
					avw_q[gi] <= act_vic_w2;
			end
			if (frw_p0_c[1]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 2 || gi == 3) evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[0];
				for (gi = 4; gi < 8; gi = gi + 1)
					avw_q[gi] <= act_vic_w2;
			end
			if (frw_p0_c[2]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi == 4 || gi == 5) evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[1];
			end
			if (frw_p0_c[3]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1)
					if (gi >= 6) evict_way_g[gi*WAY_W +: WAY_W] <= vway_c[1];
				st_frw_p0_c <= 2'b11;
			end
			if (frw_p4_c[0]) st_frw_p4_c <= 4'hF;
			if (frw_p5_c)    st_fread_g  <= {N_GRP{1'b1}};
			if (frw_p6_c) begin
				st_fr_q      <= 4'hF;
				state_flrd_q <= 3'b111;
			end

			/* S_LOOKUP slice update triggered via pre-decoded 1-hot state_lk_q */
			if (state_lk_q[0]) begin
				if (req_nc_m[11] || !hit_r_m[11]) begin
					for (gi = 0; gi < N_GRP; gi = gi + 1)
						if (gi < 4) st_req_hold_g[gi] <= 1'b1;
				end
				if (req_nc_m[12] || !hit_r_m[12]) begin
					for (gi = 0; gi < N_GRP; gi = gi + 1)
						if (gi >= 4) st_req_hold_g[gi] <= 1'b1;
				end
			end
			if (state_lk_q[1]) begin
				if (!req_nc_m[13] && hit_r_m[13] && !req_write_m[13]) begin
					for (gi = 0; gi < N_GRP; gi = gi + 1) begin
						if (gi < 4) begin
							if (saved_fl_c[0]) st_flush_c[gi] <= 1'b1;
							else               st_idle_c[gi]  <= 1'b1;
						end
					end
					if (saved_fl_c[2]) st_fl_mux_g[3:0] <= 4'hF;
				end
			end
			if (state_lk_q[4]) begin
				if (!req_nc_m[14] && hit_r_m[14] && !req_write_m[14]) begin
					for (gi = 0; gi < N_GRP; gi = gi + 1) begin
						if (gi >= 4) begin
							if (saved_fl_c[1]) st_flush_c[gi] <= 1'b1;
							else               st_idle_c[gi]  <= 1'b1;
						end
					end
				end
			end
			if (state_lk_q[7]) begin
				if (!req_nc_m[14] && hit_r_m[14] && !req_write_m[14] && saved_fl_c[3]) begin
					st_fl_mux_g[7:4] <= 4'hF;
				end
			end
			if (state_lk_q[2]) begin
				if (!req_nc_m[15] && hit_r_m[15] && req_write_m[15])
					st_wcommit_g <= {N_GRP{1'b1}};
			end
			if (state_lk_q[5]) begin
				if (!req_nc_m[15] && !hit_r_m[15] && victim_dirty_ctl[9])
					st_ev_q[3:0] <= 4'hF;
			end
			if (state_lk_q[6]) begin
				if (!req_nc_m[19] && !hit_r_m[19] && victim_dirty_ctl[11])
					st_ev_q[8:4] <= 5'h1F;
			end
			if (state_lk_q[3]) begin
				if (!req_nc_m[16] && !hit_r_m[16] && !victim_dirty_ctl[10])
					st_rf_wait_g <= {N_GRP{1'b1}};
				if (req_nc_m[17] || (hit_r_m[17] && !req_write_m[17]))
					saved_fl_c <= 8'd0;
			end

			/* S_WRITE_COMMIT phase-1 commit via state_wc1_q[2:0] */
			if (st_wcommit_g[0]) state_wc1_q <= 3'b111;
			if (state_wc1_q[0]) begin
				st_wc_p1_u <= {N_UCH{1'b1}};
				for (gi = 0; gi < N_GRP; gi = gi + 1) begin
					if (gi < 4) begin
						if (saved_fl_c[0]) st_flush_c[gi]  <= 1'b1;
						else               st_idle_c[gi]   <= 1'b1;
					end
				end
				if (saved_fl_c[2]) st_fl_mux_g[3:0] <= 4'hF;
			end
			if (state_wc1_q[1]) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1) begin
					if (gi >= 4) begin
						if (saved_fl_c[1]) st_flush_c[gi]  <= 1'b1;
						else               st_idle_c[gi]   <= 1'b1;
					end
				end
				if (saved_fl_c[3]) st_fl_mux_g[7:4] <= 4'hF;
			end
			if (state_wc1_q[2])
				saved_fl_c <= 8'd0;

			/* S_FLUSH_READ via pre-decoded state_flrd_q[2:0] */
			if (state_flrd_q[0]) begin
				st_fr_q <= 4'd0;
				st_fr_m <= 10'd0;
			end
			if (state_flrd_q[1] && flush_in_range_r && inv_clean_r)
				st_req_hold_g <= {N_GRP{1'b1}};
			if (state_flrd_q[2] && !(flush_in_range_r && inv_clean_r))
				st_flush_c <= {N_GRP{1'b1}};

			case (state_p)
				S_EVICT_REQ: begin
					if (m_req_ready)
						st_req_hold_g <= {N_GRP{1'b0}};
				end

				S_EVICT_WAIT: begin
					if (m_rsp_wg_q[3]) begin
						st_ev_q[3:0]  <= 4'd0;
						st_req_hold_g <= {N_GRP{1'b1}};
					end
					if (m_rsp_wg_q[5])
						st_rf_wait_g  <= {N_GRP{1'b1}};
				end

				S_REFILL_REQ: begin
					if (m_req_ready) begin
						st_req_hold_g <= {N_GRP{1'b0}};
						st_rf_wait_q  <= 4'hF;
					end
				end

				S_REFILL_WAIT: begin
					if (m_rsp_rg_q[0]) begin
						st_rf_wait_g <= {N_GRP{1'b0}};
						st_rf_wait_q <= 4'd0;
						st_wcommit_g <= {N_GRP{1'b1}};
					end
				end

				S_BYPASS_REQ: begin
					if (m_req_ready) begin
						st_req_hold_g <= {N_GRP{1'b0}};
						st_by_q       <= 1'b1;
						st_by_u       <= {N_UCH{1'b1}};
					end
				end

				S_BYPASS_WAIT: begin
					if (m_rsp_valid_q && (m_rsp_write_q == req_write_b)) begin
						st_by_q     <= 1'b0;
						st_by_u     <= {N_UCH{1'b0}};
						st_by_ret_g <= {N_GRP{1'b1}};
					end
				end

				S_BYPASS_RET: begin
					if (saved_fl_c[4]) st_flush_c[3:0]  <= 4'hF;
					else               st_idle_c[3:0]   <= 4'hF;
					if (saved_fl_c[6]) st_fl_mux_g[3:0] <= 4'hF;
					saved_fl_c <= 8'd0;
				end

				S_FLUSH_RWAIT: begin
					if (frw_p6_c && in_range_comb && inv_clean_r)
						st_fr_m <= 10'h3FF;
				end

				S_FLUSH_EVICT: begin
					if (m_req_ready) begin
						st_req_hold_g <= {N_GRP{1'b0}};
						st_fw_q       <= 2'h3;
					end
				end

				S_FLUSH_WAIT: begin
					if (m_rsp_wg_q[6]) begin
						st_fw_q    <= 2'd0;
						st_flush_c <= {N_GRP{1'b1}};
					end
				end

				default: begin end
			endcase
			if (state_c == S_FLUSH_RWAIT && frw_p6_c && in_range_comb && inv_clean_rb)
				m_be_fr_g <= {(2*N_GRP){1'b1}};
			if (ev_m_go_q[6])
				st_ev_q[8:4] <= 5'd0;
			if (state_f == S_BYPASS_RET) begin
				for (gi = 0; gi < N_GRP; gi = gi + 1) begin
					if (gi >= 4) begin
						if (saved_fl_c[5]) st_flush_c[gi]  <= 1'b1;
						else               st_idle_c[gi]   <= 1'b1;
					end
				end
				if (saved_fl_c[6]) st_fl_mux_g[7:4] <= 4'hF;
			end
		end
	end

	/* Sliced metadata capture blocks (fanout <= 9/enable) */
	always @(posedge clk or posedge l2_rst_high) begin : p_meta_vecs
		integer mi;
		if (l2_rst_high) begin
			for (mi = 0; mi < 4; mi = mi + 1) begin
				way_tag_q4[mi]   <= {TAG_W{1'b0}};
				flush_tag_q4[mi] <= {TAG_W{1'b0}};
			end
			victim_tag_r   <= {TAG_W{1'b0}};
			meta_lk_dirty  <= {WAYS{1'b0}};
			meta_vic_match <= {WAYS{1'b0}};
			set_dirty_r    <= {WAYS{1'b0}};
			flush_line_addr_r <= {LA_W{1'b0}};
		end else begin
			if (st_fl_sd_q[0]) begin
				for (mi = 0; mi < (WAYS / 2); mi = mi + 1)
					set_dirty_r[mi] <= way_dirty_r[mi] && way_valid_r[mi];
			end
			if (st_fl_sd_q[1]) begin
				for (mi = WAYS / 2; mi < WAYS; mi = mi + 1)
					set_dirty_r[mi] <= way_dirty_r[mi] && way_valid_r[mi];
			end

			if (st_frw_p3_c[0] && (0*4 + avw_q[0]) < WAYS) flush_tag_q4[0][8:0]       <= way_tag_r[0*4 + avw_q[0]][8:0];
			if (st_frw_p3_c[1] && (0*4 + avw_q[1]) < WAYS) flush_tag_q4[0][TAG_W-1:9] <= way_tag_r[0*4 + avw_q[1]][TAG_W-1:9];
			if (st_frw_p3_c[2] && (1*4 + avw_q[2]) < WAYS) flush_tag_q4[1][8:0]       <= way_tag_r[1*4 + avw_q[2]][8:0];
			if (st_frw_p3_c[3] && (1*4 + avw_q[3]) < WAYS) flush_tag_q4[1][TAG_W-1:9] <= way_tag_r[1*4 + avw_q[3]][TAG_W-1:9];
			if (st_frw_p3_c[4] && (2*4 + avw_q[4]) < WAYS) flush_tag_q4[2][8:0]       <= way_tag_r[2*4 + avw_q[4]][8:0];
			if (st_frw_p3_c[5] && (2*4 + avw_q[5]) < WAYS) flush_tag_q4[2][TAG_W-1:9] <= way_tag_r[2*4 + avw_q[5]][TAG_W-1:9];
			if (st_frw_p3_c[6] && (3*4 + avw_q[6]) < WAYS) flush_tag_q4[3][8:0]       <= way_tag_r[3*4 + avw_q[6]][8:0];
			if (st_frw_p3_c[7] && (3*4 + avw_q[7]) < WAYS) flush_tag_q4[3][TAG_W-1:9] <= way_tag_r[3*4 + avw_q[7]][TAG_W-1:9];

			if (st_frw_p4_c[0]) flush_line_addr_r[SET_W-1:0]               <= flush_set;
			if (st_frw_p4_c[1]) flush_line_addr_r[SET_W +: 8]              <= flush_tag_q4[act_vic_grp][7:0];
			if (st_frw_p4_c[2]) flush_line_addr_r[SET_W + 8 +: 8]          <= flush_tag_q4[act_vic_grp_b][15:8];
			if (st_frw_p4_c[3] && TAG_W > 16) flush_line_addr_r[LA_W-1:SET_W+16] <= flush_tag_q4[act_vic_grp_b][TAG_W-1:16];

			if (st_lk_tq_c[0] && (0*4 + vway_tq[0]) < WAYS) way_tag_q4[0][8:0]       <= way_tag_r[0*4 + vway_tq[0]][8:0];
			if (st_lk_tq_c[1] && (0*4 + vway_tq[1]) < WAYS) way_tag_q4[0][TAG_W-1:9] <= way_tag_r[0*4 + vway_tq[1]][TAG_W-1:9];
			if (st_lk_tq_c[2] && (1*4 + vway_tq[2]) < WAYS) way_tag_q4[1][8:0]       <= way_tag_r[1*4 + vway_tq[2]][8:0];
			if (st_lk_tq_c[3] && (1*4 + vway_tq[3]) < WAYS) way_tag_q4[1][TAG_W-1:9] <= way_tag_r[1*4 + vway_tq[3]][TAG_W-1:9];
			if (st_lk_tq_c[4] && (2*4 + vway_tq[4]) < WAYS) way_tag_q4[2][8:0]       <= way_tag_r[2*4 + vway_tq[4]][8:0];
			if (st_lk_tq_c[5] && (2*4 + vway_tq[5]) < WAYS) way_tag_q4[2][TAG_W-1:9] <= way_tag_r[2*4 + vway_tq[5]][TAG_W-1:9];
			if (st_lk_tq_c[6] && (3*4 + vway_tq[6]) < WAYS) way_tag_q4[3][8:0]       <= way_tag_r[3*4 + vway_tq[6]][8:0];
			if (st_lk_tq_c[7] && (3*4 + vway_tq[7]) < WAYS) way_tag_q4[3][TAG_W-1:9] <= way_tag_r[3*4 + vway_tq[7]][TAG_W-1:9];

			if (st_lk_vtag_c[0])
				victim_tag_r[5:0] <= (WAYS <= 4) ? way_tag_q4[0][5:0] : way_tag_q4[vway_grp0][5:0];
			if (st_lk_vtag_c[1])
				victim_tag_r[11:6] <= (WAYS <= 4) ? way_tag_q4[0][11:6] : way_tag_q4[vway_grp0][11:6];
			if (st_lk_vtag_c[2])
				victim_tag_r[TAG_W-1:12] <= (WAYS <= 4) ? way_tag_q4[0][TAG_W-1:12] : way_tag_q4[vway_grp1][TAG_W-1:12];

			if (st_lk_meta_c[0]) begin
				for (mi = 0; mi < 4; mi = mi + 1) begin
					meta_lk_dirty[mi]  <= lk_we_w[mi];
					meta_vic_match[mi] <= (vway_c[4] == mi[WAY_W-1:0]);
				end
			end else if (st_frw_p0_c[0]) begin
				for (mi = 0; mi < 4; mi = mi + 1)
					meta_vic_match[mi] <= (vway_c[4] == mi[WAY_W-1:0]);
			end

			if (st_lk_meta_c[1]) begin
				for (mi = 4; mi < (WAYS / 2); mi = mi + 1) begin
					meta_lk_dirty[mi]  <= lk_we_w[mi];
					meta_vic_match[mi] <= (vway_c[4] == mi[WAY_W-1:0]);
				end
			end else if (st_frw_p0_c[0]) begin
				for (mi = 4; mi < (WAYS / 2); mi = mi + 1)
					meta_vic_match[mi] <= (vway_c[4] == mi[WAY_W-1:0]);
			end

			if (st_lk_meta_c[2]) begin
				for (mi = WAYS / 2; mi < WAYS / 2 + 4; mi = mi + 1) begin
					meta_lk_dirty[mi]  <= lk_we_w[mi];
					meta_vic_match[mi] <= (vway_c[5] == mi[WAY_W-1:0]);
				end
			end else if (st_frw_p0_c[1]) begin
				for (mi = WAYS / 2; mi < WAYS / 2 + 4; mi = mi + 1)
					meta_vic_match[mi] <= (vway_c[5] == mi[WAY_W-1:0]);
			end

			if (st_lk_meta_c[3]) begin
				for (mi = WAYS / 2 + 4; mi < WAYS; mi = mi + 1) begin
					meta_lk_dirty[mi]  <= lk_we_w[mi];
					meta_vic_match[mi] <= (vway_c[5] == mi[WAY_W-1:0]);
				end
			end else if (st_frw_p0_c[1]) begin
				for (mi = WAYS / 2 + 4; mi < WAYS; mi = mi + 1)
					meta_vic_match[mi] <= (vway_c[5] == mi[WAY_W-1:0]);
			end
		end
	end

	/* Wait-phase incrementer via am_add */
	wire [3:0] next_wait_phase;
	wire next_wait_phase_co;
	am_add #(.W(4)) u_wp_add (
		.a(wait_phase_c), .b(4'd0), .ci(1'b1), .s(next_wait_phase), .co(next_wait_phase_co)
	);

	/* Main state machine (strictly small scalar control FFs, <= 14 loads/gate) */
	always @(posedge clk or posedge l2_rst_high) begin : p_main_fsm
		if (l2_rst_high) begin
			fl_done_r <= 1'b0;
			state   <= S_IDLE;
			state_b <= S_IDLE;
			state_c <= S_IDLE;
			state_d <= S_IDLE;
			state_e <= S_IDLE;
			state_f <= S_IDLE;
			state_g <= S_IDLE;
			state_h <= S_IDLE;
			state_i <= S_IDLE;
			state_j <= S_IDLE;
			state_k <= S_IDLE;
			state_m <= S_IDLE;
			state_n <= S_IDLE;
			state_p <= S_IDLE;
			state_q <= S_IDLE;
			state_is_fl_a  <= 1'b0;
			state_is_fl_a2 <= 1'b0;
			state_is_fl_a3 <= 1'b0;
			state_is_fl_b  <= 1'b0;
			st_fl_main_g   <= 4'd0;
			st_idle_main_g <= 1'b1;
			state_frw_q    <= 3'd0;
			wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0;
			ctrl_inv_done <= 1'b0;
			inv_active_r <= 1'b0;
			rw_p0_c   <= 3'd0;
			fs_p4_c   <= 2'd0;
			fs_p6_c   <= 1'b0;
			fs_p7_c   <= 4'd0;
			fl_is_max_m <= 1'b0;
		end else begin
			ctrl_inv_done <= 1'b0;
			if (!ctrl_inv_valid)
				inv_active_r <= 1'b0;
			rw_p0_c   <= 3'd0;
			fs_p4_c   <= 2'd0;
			fs_p6_c   <= 1'b0;
			fs_p7_c   <= 4'd0;

			if (state_is_fl_a) begin
				if (accept_fla_w) begin
					rw_p0_c <= 3'b111;
				end else if (wait_phase == 4'd8 && fl_is_max_m) begin
					ctrl_inv_done <= 1'b1;
				end
			end

			if (state_is_fl_b) begin
				if (!accept_flb0_w) begin
					case (wait_phase)
						4'd5: fs_p6_c <= 1'b1;
						4'd6: begin
							fs_p7_c     <= 4'hF;
							fl_is_max_m <= (flush_set == MAX_SET);
						end
						default: begin end
					endcase
				end
			end

			case (state)
				S_IDLE: begin
					if (accept_idle_w) begin
						rw_p0_c        <= 3'b111;
						st_idle_main_g <= 1'b0;
					end else if (start_fl_g[3]) begin
						inv_active_r   <= 1'b1;
						state_is_fl_a  <= 1'b1;
						state_is_fl_a2 <= 1'b1;
						state_is_fl_a3 <= 1'b1;
						state_is_fl_b  <= 1'b1;
						st_fl_main_g   <= 4'hF;
						st_idle_main_g <= 1'b0;
					end
				end

				S_READ_WAIT: begin
					if (wait_phase_c == 4'd9) begin
					end
				end

				S_LOOKUP: begin
					if (req_nc_m[10]) begin
					end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
						end else begin
						end
					end else begin
					end
					if (!req_nc_m[18] && hit_r_m[18] && !req_write_m[18]) begin
						state_is_fl_a  <= saved_fl_c[7];
						state_is_fl_a2 <= saved_fl_c[7];
						state_is_fl_a3 <= saved_fl_c[7];
						state_is_fl_b  <= saved_fl_c[7];
						st_fl_main_g   <= {4{saved_fl_c[7]}};
						st_idle_main_g <= !saved_fl_c[3];
					end
				end

				S_WRITE_COMMIT: begin
					if (wait_phase_b != 4'd0) begin
						state_is_fl_a  <= saved_fl_c[7];
						state_is_fl_a2 <= saved_fl_c[7];
						state_is_fl_a3 <= saved_fl_c[7];
						state_is_fl_b  <= saved_fl_c[7];
						st_fl_main_g   <= {4{saved_fl_c[7]}};
						st_idle_main_g <= !saved_fl_c[3];
					end
				end

				S_EVICT_REQ: begin
					if (m_req_ready_b[0]) begin
					end
				end

				S_EVICT_WAIT: begin
					if (m_rsp_wg_q[4]) begin
					end
				end

				S_REFILL_REQ: begin
					if (m_req_ready_b[0]) begin
					end
				end

				S_REFILL_WAIT: begin
					if (m_rsp_rg_q[1]) begin
					end
				end

				S_BYPASS_REQ: begin
					if (m_req_ready_b[0]) begin
					end
				end

				S_BYPASS_WAIT: begin
					if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin
					end
				end

				S_BYPASS_RET: begin
					state_is_fl_a  <= saved_fl_c[7];
					state_is_fl_a2 <= saved_fl_c[7];
					state_is_fl_a3 <= saved_fl_c[7];
					state_is_fl_b  <= saved_fl_c[7];
					st_fl_main_g   <= {4{saved_fl_c[7]}};
					st_idle_main_g <= !saved_fl_c[7];
				end

				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_is_fl_a  <= 1'b0;
						state_is_fl_a2 <= 1'b0;
						state_is_fl_a3 <= 1'b0;
						state_is_fl_b  <= 1'b0;
						st_fl_main_g   <= 4'd0;
					end else begin
						case (wait_phase_b)
							4'd7: begin
								fl_done_r <= !set_has_dirty_ctl[3] && fl_is_max_m;
								if (set_has_dirty_ctl[3]) begin
									state_is_fl_a  <= 1'b0;
									state_is_fl_a2 <= 1'b0;
									state_is_fl_a3 <= 1'b0;
									state_is_fl_b  <= 1'b0;
									st_fl_main_g   <= 4'd0;
									state_frw_q    <= 3'b111;
								end
							end
							4'd8: begin
								fl_done_r  <= 1'b0;
								if (fl_done_r) begin
									state_is_fl_a  <= 1'b0;
									state_is_fl_a2 <= 1'b0;
									state_is_fl_a3 <= 1'b0;
									state_is_fl_b  <= 1'b0;
									st_fl_main_g   <= 4'd0;
									st_idle_main_g <= 1'b1;
								end
							end
							default: begin end
						endcase
					end
				end

				S_FLUSH_RWAIT: begin
					if (wait_phase_d > 4'd5) begin
						state_frw_q <= 3'd0;
					end
				end

				S_FLUSH_EVICT: begin
					if (m_req_ready_b[0]) begin
					end
				end

				S_FLUSH_WAIT: begin
					if (m_rsp_wg_q[4]) begin
						state_is_fl_a  <= 1'b1;
						state_is_fl_a2 <= 1'b1;
						state_is_fl_a3 <= 1'b1;
						state_is_fl_b  <= 1'b1;
						st_fl_main_g   <= 4'hF;
					end
				end

				S_FLUSH_READ: begin
					if (flush_in_range_re && inv_clean_re) begin
					end else begin
						state_is_fl_a  <= 1'b1;
						state_is_fl_a2 <= 1'b1;
						state_is_fl_a3 <= 1'b1;
						state_is_fl_b  <= 1'b1;
						st_fl_main_g   <= 4'hF;
					end
				end

				default: begin
				end
			endcase

			case (state_b)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_b <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_b <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_c == 4'd9) begin
						state_b <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_b <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_b <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_b <= S_WRITE_COMMIT; end
					end else begin
						state_b <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_c != 4'd0) begin
						state_b <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[1])   begin state_b <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[7]) begin state_b <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[1])   begin state_b <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[2]) begin state_b <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[1])   begin state_b <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_b <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_b <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_b <= S_READ_WAIT; end else if (wait_phase_c == 4'd7 && set_has_dirty_ctl[3]) begin
						state_b <= S_FLUSH_RWAIT; end else if (wait_phase_c == 4'd8 && fl_done_r) begin
						state_b <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_c > 4'd5) begin state_b <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[1])         begin state_b <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[7])       begin state_b <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rb && inv_clean_rb) begin
						state_b <= S_FLUSH_EVICT; end else begin
						state_b <= S_FLUSH_STEP;  end
				end
				default: begin state_b <= S_IDLE; end
			endcase

			case (state_c)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_c <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_c <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_e == 4'd9) begin
						state_c <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_c <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_c <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_c <= S_WRITE_COMMIT; end
					end else begin
						state_c <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_e != 4'd0) begin
						state_c <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[2])   begin state_c <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[11]) begin state_c <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[2])   begin state_c <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[3]) begin state_c <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[2])   begin state_c <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_c <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_c <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_c <= S_READ_WAIT; end else if (wait_phase_e == 4'd7 && set_has_dirty_ctl[3]) begin
						state_c <= S_FLUSH_RWAIT; end else if (wait_phase_e == 4'd8 && fl_done_r) begin
						state_c <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_e > 4'd5) begin state_c <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[2])         begin state_c <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[11])       begin state_c <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rb && inv_clean_rb) begin
						state_c <= S_FLUSH_EVICT; end else begin
						state_c <= S_FLUSH_STEP;  end
				end
				default: begin state_c <= S_IDLE; end
			endcase

			case (state_d)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_d <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_d <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_c == 4'd9) begin
						state_d <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_d <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_d <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_d <= S_WRITE_COMMIT; end
					end else begin
						state_d <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_c != 4'd0) begin
						state_d <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[3])   begin state_d <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[12]) begin state_d <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[3])   begin state_d <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[4]) begin state_d <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[3])   begin state_d <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_d <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_d <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_d <= S_READ_WAIT; end else if (wait_phase_c == 4'd7 && set_has_dirty_ctl[3]) begin
						state_d <= S_FLUSH_RWAIT; end else if (wait_phase_c == 4'd8 && fl_done_r) begin
						state_d <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_c > 4'd5) begin state_d <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[3])         begin state_d <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[12])       begin state_d <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rc && inv_clean_rc) begin
						state_d <= S_FLUSH_EVICT; end else begin
						state_d <= S_FLUSH_STEP;  end
				end
				default: begin state_d <= S_IDLE; end
			endcase

			case (state_j)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_j <= S_READ_WAIT;
					end else if (start_fl_g[3]) begin
						state_j <= S_FLUSH_STEP;
					end
				end
				S_READ_WAIT: begin
					if (wait_phase_e == 4'd9) begin
						state_j <= S_LOOKUP;
					end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_j <= S_BYPASS_REQ;
					end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_j <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end else begin
							state_j <= S_WRITE_COMMIT;
						end
					end else begin
						state_j <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
					end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_e != 4'd0) begin
						state_j <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
					end
				end
				S_EVICT_REQ:   if (m_req_ready_b[4])   begin state_j <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[13]) begin state_j <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[4])   begin state_j <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[5]) begin state_j <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[4])   begin state_j <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_j <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_j <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_j <= S_READ_WAIT;
					end else if (wait_phase_e == 4'd7 && set_has_dirty_ctl[3]) begin
						state_j <= S_FLUSH_RWAIT;
					end else if (wait_phase_e == 4'd8 && fl_done_r) begin
						state_j <= S_IDLE;
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_e > 4'd5) begin state_j <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[4])         begin state_j <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[13])       begin state_j <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rc && inv_clean_rc) begin
						state_j <= S_FLUSH_EVICT;
					end else begin
						state_j <= S_FLUSH_STEP;
					end
				end
				default: begin state_j <= S_IDLE; end
			endcase

			case (state_h)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_h <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_h <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_d == 4'd9) begin
						state_h <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_h <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_h <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_h <= S_WRITE_COMMIT; end
					end else begin
						state_h <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_d != 4'd0) begin
						state_h <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[5])   begin state_h <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[8]) begin state_h <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[5])   begin state_h <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[6]) begin state_h <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[5])   begin state_h <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_h <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_h <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_h <= S_READ_WAIT; end else if (wait_phase_d == 4'd7 && set_has_dirty_ctl[3]) begin
						state_h <= S_FLUSH_RWAIT; end else if (wait_phase_d == 4'd8 && fl_done_r) begin
						state_h <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_d > 4'd5) begin state_h <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[5])         begin state_h <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[8])       begin state_h <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rc && inv_clean_rc) begin
						state_h <= S_FLUSH_EVICT; end else begin
						state_h <= S_FLUSH_STEP;  end
				end
				default: begin state_h <= S_IDLE; end
			endcase

			case (state_i)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_i <= S_READ_WAIT;
					end else if (start_fl_g[3]) begin
						state_i <= S_FLUSH_STEP;
					end
				end
				S_READ_WAIT: begin
					if (wait_phase_h == 4'd9) begin
						state_i <= S_LOOKUP;
					end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_i <= S_BYPASS_REQ;
					end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_i <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end else begin
							state_i <= S_WRITE_COMMIT;
						end
					end else begin
						state_i <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
					end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_h != 4'd0) begin
						state_i <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
					end
				end
				S_EVICT_REQ:   if (m_req_ready_b[6])   begin state_i <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[14]) begin state_i <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[6])   begin state_i <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[7]) begin state_i <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[6])   begin state_i <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_i <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_i <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_i <= S_READ_WAIT;
					end else if (wait_phase_h == 4'd7 && set_has_dirty_ctl[3]) begin
						state_i <= S_FLUSH_RWAIT;
					end else if (wait_phase_h == 4'd8 && fl_done_r) begin
						state_i <= S_IDLE;
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_h > 4'd5) begin state_i <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[6])         begin state_i <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[14])       begin state_i <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rd && inv_clean_rd) begin
						state_i <= S_FLUSH_EVICT;
					end else begin
						state_i <= S_FLUSH_STEP;
					end
				end
				default: begin state_i <= S_IDLE; end
			endcase

			case (state_e)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_e <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_e <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_d == 4'd9) begin
						state_e <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_e <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_e <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_e <= S_WRITE_COMMIT; end
					end else begin
						state_e <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_d != 4'd0) begin
						state_e <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[7])   begin state_e <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[15]) begin state_e <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[7])   begin state_e <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[8]) begin state_e <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[7])   begin state_e <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_e <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_e <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_e <= S_READ_WAIT; end else if (wait_phase_d == 4'd7 && set_has_dirty_ctl[3]) begin
						state_e <= S_FLUSH_RWAIT; end else if (wait_phase_d == 4'd8 && fl_done_r) begin
						state_e <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_d > 4'd5) begin state_e <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[7])         begin state_e <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[15])       begin state_e <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rd && inv_clean_rd) begin
						state_e <= S_FLUSH_EVICT; end else begin
						state_e <= S_FLUSH_STEP;  end
				end
				default: begin state_e <= S_IDLE; end
			endcase

			case (state_f)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_f <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_f <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_f == 4'd9) begin
						state_f <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_f <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_f <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_f <= S_WRITE_COMMIT; end
					end else begin
						state_f <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_f != 4'd0) begin
						state_f <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[8])   begin state_f <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[16]) begin state_f <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[8])   begin state_f <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[9]) begin state_f <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[8])   begin state_f <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_f <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_f <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_f <= S_READ_WAIT; end else if (wait_phase_f == 4'd7 && set_has_dirty_ctl[3]) begin
						state_f <= S_FLUSH_RWAIT; end else if (wait_phase_f == 4'd8 && fl_done_r) begin
						state_f <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_f > 4'd5) begin state_f <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[8])         begin state_f <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[16])       begin state_f <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rd && inv_clean_rd) begin
						state_f <= S_FLUSH_EVICT; end else begin
						state_f <= S_FLUSH_STEP;  end
				end
				default: begin state_f <= S_IDLE; end
			endcase

			case (state_g)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_g <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_g <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_e == 4'd9) begin
						state_g <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_g <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_g <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_g <= S_WRITE_COMMIT; end
					end else begin
						state_g <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_e != 4'd0) begin
						state_g <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[9])   begin state_g <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[17]) begin state_g <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[9])   begin state_g <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[10]) begin state_g <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[9])   begin state_g <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_g <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_g <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_g <= S_READ_WAIT; end else if (wait_phase_e == 4'd7 && set_has_dirty_ctl[3]) begin
						state_g <= S_FLUSH_RWAIT; end else if (wait_phase_e == 4'd8 && fl_done_r) begin
						state_g <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_e > 4'd5) begin state_g <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[9])         begin state_g <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[17])       begin state_g <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rd && inv_clean_rd) begin
						state_g <= S_FLUSH_EVICT; end else begin
						state_g <= S_FLUSH_STEP;  end
				end
				default: begin state_g <= S_IDLE; end
			endcase

			case (state_k)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_k <= S_READ_WAIT;
					end else if (start_fl_g[3]) begin
						state_k <= S_FLUSH_STEP;
					end
				end
				S_READ_WAIT: begin
					if (wait_phase_f == 4'd9) begin
						state_k <= S_LOOKUP;
					end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_k <= S_BYPASS_REQ;
					end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_k <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end else begin
							state_k <= S_WRITE_COMMIT;
						end
					end else begin
						state_k <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
					end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_f != 4'd0) begin
						state_k <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
					end
				end
				S_EVICT_REQ:   if (m_req_ready_b[10])   begin state_k <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[18]) begin state_k <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[10])   begin state_k <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[11]) begin state_k <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[10])   begin state_k <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_k <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_k <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
				end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_k <= S_READ_WAIT;
					end else if (wait_phase_f == 4'd7 && set_has_dirty_ctl[3]) begin
						state_k <= S_FLUSH_RWAIT;
					end else if (wait_phase_f == 4'd8 && fl_done_r) begin
						state_k <= S_IDLE;
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_f > 4'd5) begin state_k <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[10])         begin state_k <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[18])       begin state_k <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rc && inv_clean_rc) begin
						state_k <= S_FLUSH_EVICT;
					end else begin
						state_k <= S_FLUSH_STEP;
					end
				end
				default: begin state_k <= S_IDLE; end
			endcase



			case (state_m)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_m <= S_READ_WAIT; state <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_m <= S_FLUSH_STEP; state <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_c == 4'd9) begin
						state_m <= S_LOOKUP; state <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_m <= S_BYPASS_REQ; state <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_m <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE; state <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_m <= S_WRITE_COMMIT; state <= S_WRITE_COMMIT; end
					end else begin
						state_m <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ; state <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_c != 4'd0) begin
						state_m <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE; state <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[1])   begin state_m <= S_EVICT_WAIT; state <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[7]) begin state_m <= S_REFILL_REQ; state <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[1])   begin state_m <= S_REFILL_WAIT; state <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[2]) begin state_m <= S_WRITE_COMMIT; state <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[1])   begin state_m <= S_BYPASS_WAIT; state <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_m <= S_BYPASS_RET; state <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_m <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE; state <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_m <= S_READ_WAIT; state <= S_READ_WAIT; end else if (wait_phase_c == 4'd7 && set_has_dirty_ctl[3]) begin
						state_m <= S_FLUSH_RWAIT; state <= S_FLUSH_RWAIT; end else if (wait_phase_c == 4'd8 && fl_done_r) begin
						state_m <= S_IDLE; state <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_c > 4'd5) begin state_m <= S_FLUSH_READ; state <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[1])         begin state_m <= S_FLUSH_WAIT; state <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[7])       begin state_m <= S_FLUSH_STEP; state <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rb && inv_clean_rb) begin
						state_m <= S_FLUSH_EVICT; state <= S_FLUSH_EVICT; end else begin
						state_m <= S_FLUSH_STEP; state <= S_FLUSH_STEP;  end
				end
				default: begin state_m <= S_IDLE; state <= S_IDLE; end
			endcase



			case (state_n)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_n <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_n <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_c == 4'd9) begin
						state_n <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_n <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_n <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_n <= S_WRITE_COMMIT; end
					end else begin
						state_n <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_c != 4'd0) begin
						state_n <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[3])   begin state_n <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[7]) begin state_n <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[3])   begin state_n <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[2]) begin state_n <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[3])   begin state_n <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_n <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_n <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_n <= S_READ_WAIT; end else if (wait_phase_c == 4'd7 && set_has_dirty_ctl[3]) begin
						state_n <= S_FLUSH_RWAIT; end else if (wait_phase_c == 4'd8 && fl_done_r) begin
						state_n <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_c > 4'd5) begin state_n <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[3])         begin state_n <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[7])       begin state_n <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rb && inv_clean_rb) begin
						state_n <= S_FLUSH_EVICT; end else begin
						state_n <= S_FLUSH_STEP;  end
				end
				default: begin state_n <= S_IDLE; end
			endcase



			case (state_p)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_p <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_p <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_c == 4'd9) begin
						state_p <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_p <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_p <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_p <= S_WRITE_COMMIT; end
					end else begin
						state_p <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_c != 4'd0) begin
						state_p <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[5])   begin state_p <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[7]) begin state_p <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[5])   begin state_p <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[2]) begin state_p <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[5])   begin state_p <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_p <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_p <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_p <= S_READ_WAIT; end else if (wait_phase_c == 4'd7 && set_has_dirty_ctl[3]) begin
						state_p <= S_FLUSH_RWAIT; end else if (wait_phase_c == 4'd8 && fl_done_r) begin
						state_p <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_c > 4'd5) begin state_p <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[5])         begin state_p <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[7])       begin state_p <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rb && inv_clean_rb) begin
						state_p <= S_FLUSH_EVICT; end else begin
						state_p <= S_FLUSH_STEP;  end
				end
				default: begin state_p <= S_IDLE; end
			endcase



			case (state_q)
				S_IDLE: begin
					if (accept_idle_w) begin
						state_q <= S_READ_WAIT; end else if (start_fl_g[3]) begin
						state_q <= S_FLUSH_STEP; end
				end
				S_READ_WAIT: begin
					if (wait_phase_c == 4'd9) begin
						state_q <= S_LOOKUP; end
				end
				S_LOOKUP: begin
					if (req_nc_m[10]) begin
						state_q <= S_BYPASS_REQ; end else if (hit_r_m[10]) begin
						if (!req_write_m[10]) begin
							state_q <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
							end else begin
							state_q <= S_WRITE_COMMIT; end
					end else begin
						state_q <= victim_dirty_ctl[12] ? S_EVICT_REQ : S_REFILL_REQ;
						end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase_c != 4'd0) begin
						state_q <= saved_fl_c[3] ? S_FLUSH_STEP : S_IDLE;
						end
				end
				S_EVICT_REQ:   if (m_req_ready_b[7])   begin state_q <= S_EVICT_WAIT;   end
				S_EVICT_WAIT:  if (m_rsp_wg_q[7]) begin state_q <= S_REFILL_REQ;   end
				S_REFILL_REQ:  if (m_req_ready_b[7])   begin state_q <= S_REFILL_WAIT;  end
				S_REFILL_WAIT: if (m_rsp_rg_q[2]) begin state_q <= S_WRITE_COMMIT; end
				S_BYPASS_REQ:  if (m_req_ready_b[7])   begin state_q <= S_BYPASS_WAIT;  end
				S_BYPASS_WAIT: if (m_rsp_valid_q && (m_rsp_write_q == req_write)) begin state_q <= S_BYPASS_RET; end
				S_BYPASS_RET: begin
					state_q <= saved_fl_c[7] ? S_FLUSH_STEP : S_IDLE;
					end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						state_q <= S_READ_WAIT; end else if (wait_phase_c == 4'd7 && set_has_dirty_ctl[3]) begin
						state_q <= S_FLUSH_RWAIT; end else if (wait_phase_c == 4'd8 && fl_done_r) begin
						state_q <= S_IDLE; end
				end
				S_FLUSH_RWAIT: if (wait_phase_c > 4'd5) begin state_q <= S_FLUSH_READ;  end
				S_FLUSH_EVICT: if (m_req_ready_b[7])         begin state_q <= S_FLUSH_WAIT;  end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[7])       begin state_q <= S_FLUSH_STEP;  end
				S_FLUSH_READ:  begin
					if (flush_in_range_rb && inv_clean_rb) begin
						state_q <= S_FLUSH_EVICT; end else begin
						state_q <= S_FLUSH_STEP;  end
				end
				default: begin state_q <= S_IDLE; end
			endcase

			case (state_i)
				S_IDLE:        if (accept_idle_w || start_fl_g[3]) begin wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_d == 4'd9) begin wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; end
				               else begin wait_phase <= next_wait_phase; wait_phase_b <= next_wait_phase; wait_phase_c <= next_wait_phase; wait_phase_d <= next_wait_phase; end
				S_LOOKUP:      if (!req_nc_m[10] && hit_r_m[10] && req_write_m[10]) begin wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_d == 4'd0) begin wait_phase <= 4'd1; wait_phase_b <= 4'd1; wait_phase_c <= 4'd1; wait_phase_d <= 4'd1; end
				                else begin wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[1]) begin wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin
						wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0;
					end else begin
						case (wait_phase_d)
							4'd3: begin wait_phase <= 4'd4; wait_phase_b <= 4'd4; wait_phase_c <= 4'd4; wait_phase_d <= 4'd4; fs_p4_c <= 2'b11; end
							4'd7: if (set_has_dirty_ctl[3]) begin wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; end
							      else begin wait_phase <= 4'd8; wait_phase_b <= 4'd8; wait_phase_c <= 4'd8; wait_phase_d <= 4'd8; end
							4'd8: begin wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; end
							default: begin wait_phase <= next_wait_phase; wait_phase_b <= next_wait_phase; wait_phase_c <= next_wait_phase; wait_phase_d <= next_wait_phase; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_d > 4'd5) begin wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; end
				               else begin wait_phase <= next_wait_phase; wait_phase_b <= next_wait_phase; wait_phase_c <= next_wait_phase; wait_phase_d <= next_wait_phase; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[4]) begin wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; end
				S_FLUSH_READ:  if (!(flush_in_range_r && inv_clean_r)) begin wait_phase <= 4'd0; wait_phase_b <= 4'd0; wait_phase_c <= 4'd0; wait_phase_d <= 4'd0; end
				default: begin end
			endcase
			case (state_n)
				S_IDLE:        if (accept_idle_w || start_fl_g[3]) begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; end
				S_READ_WAIT:   if (wait_phase_e == 4'd9) begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; end
				               else begin wait_phase_e <= next_wait_phase; wait_phase_e <= next_wait_phase; wait_phase_f <= next_wait_phase; wait_phase_g <= next_wait_phase; wait_phase_h <= next_wait_phase; end
				S_LOOKUP:      if (!req_nc_m[10] && hit_r_m[10] && req_write_m[10]) begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; end
				S_WRITE_COMMIT: if (wait_phase_e == 4'd0) begin wait_phase_e <= 4'd1; wait_phase_e <= 4'd1; wait_phase_f <= 4'd1; wait_phase_g <= 4'd1; wait_phase_h <= 4'd1; end
				                else begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; end
				S_REFILL_WAIT: if (m_rsp_rg_q[1]) begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; end
				S_FLUSH_STEP: begin
					if (accept_fls_w) begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0;
					end else begin
						case (wait_phase_e)
							4'd3: begin wait_phase_e <= 4'd4; wait_phase_e <= 4'd4; wait_phase_f <= 4'd4; wait_phase_g <= 4'd4; wait_phase_h <= 4'd4; end
							4'd7: if (set_has_dirty_ctl[3]) begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; end
							      else begin wait_phase_e <= 4'd8; wait_phase_e <= 4'd8; wait_phase_f <= 4'd8; wait_phase_g <= 4'd8; wait_phase_h <= 4'd8; end
							4'd8: begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; end
							default: begin wait_phase_e <= next_wait_phase; wait_phase_e <= next_wait_phase; wait_phase_f <= next_wait_phase; wait_phase_g <= next_wait_phase; wait_phase_h <= next_wait_phase; end
						endcase
					end
				end
				S_FLUSH_RWAIT: if (wait_phase_e > 4'd5) begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; end
				               else begin wait_phase_e <= next_wait_phase; wait_phase_e <= next_wait_phase; wait_phase_f <= next_wait_phase; wait_phase_g <= next_wait_phase; wait_phase_h <= next_wait_phase; end
				S_FLUSH_WAIT:  if (m_rsp_wg_q[4]) begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; end
				S_FLUSH_READ:  if (!(flush_in_range_r && inv_clean_r)) begin wait_phase_e <= 4'd0; wait_phase_e <= 4'd0; wait_phase_f <= 4'd0; wait_phase_g <= 4'd0; wait_phase_h <= 4'd0; end
				default: begin end
			endcase
		end
	end

	always @(posedge clk or posedge l2_rst_high) begin : p_main_data
		if (l2_rst_high) begin
			s_rsp_valid <= 1'b0;
			s_rsp_write <= 1'b0;
			s_rsp_error <= 1'b0;
			m_req_valid <= 1'b0;
			set_has_dirty_r <= 1'b0;
			first_dirty_way_r <= {WAY_W{1'b0}};
			flush_set <= {SET_W{1'b0}};
			hit_r <= 1'b0;
			hit_way_r  <= {WAY_W{1'b0}};
			hit_way_rb <= {WAY_W{1'b0}};
			hit_way_rc <= {WAY_W{1'b0}};
			hit_way_rd <= {WAY_W{1'b0}};
			hit_way_re <= {WAY_W{1'b0}};
			victim_way_r <= {WAY_W{1'b0}};
			active_victim_way   <= {WAY_W{1'b0}};
			active_victim_way_b <= {WAY_W{1'b0}};
			active_victim_way_c <= {WAY_W{1'b0}};
			active_victim_way_d <= {WAY_W{1'b0}};
			flush_in_range_r  <= 1'b0;
			flush_in_range_rb <= 1'b0;
			flush_in_range_rc <= 1'b0;
			flush_in_range_rd <= 1'b0;
			flush_in_range_re <= 1'b0;
			base_lt_r <= 3'd0;
			base_eq_r <= 3'd0;
			lim_lt_r <= 3'd0;
			lim_eq_r <= 3'd0;
			pending_rsp_write <= 1'b0;
			pending_rsp_error <= 1'b0;
			vway_tq_m <= 2'd0;
			frw_p0_c  <= 4'd0;
			frw_p4_c  <= 4'd0;
			frw_p5_c  <= 1'b0;
			frw_p6_c  <= 1'b0;
			st_frw_p3_c <= 8'd0;
		end else begin
			s_rsp_valid <= 1'b0;
			frw_p0_c  <= 4'd0;
			frw_p4_c  <= 4'd0;
			frw_p5_c  <= 1'b0;
			frw_p6_c  <= 1'b0;
			st_frw_p3_c <= 8'd0;

			if (fs_p6_c) begin
				set_has_dirty_r   <= set_has_dirty;
				first_dirty_way_r <= first_dirty_way;
			end
			if (state_is_fl_a2 && !accept_fla_w && wait_phase_e == 4'd7 && set_has_dirty_ctl[4])
				active_victim_way   <= first_dirty_way_r;
			if (state_is_fl_a && !accept_fla_w && wait_phase_e == 4'd7 && set_has_dirty_ctl[7])
				active_victim_way_b <= first_dirty_way_r;
			if (state_is_fl_a3 && !accept_fla_w && wait_phase_e == 4'd7 && set_has_dirty_ctl[5]) begin
				active_victim_way_c <= first_dirty_way_r;
				active_victim_way_d <= first_dirty_way_r;
			end
			if (state_is_fl_a3 && !accept_fla_w && wait_phase_e == 4'd7 && set_has_dirty_ctl[6]) begin
				frw_p0_c            <= 4'hF;
			end
			if (state_is_fl_b && !accept_flb1_w && wait_phase_e == 4'd8 && !fl_is_max_m)
				flush_set <= next_flush_set;

			if (state_frw_q[0]) begin
				case (wait_phase_e)
					4'd1: st_frw_p3_c <= 8'hFF;
					4'd2: frw_p4_c    <= 4'hF;
					4'd4: frw_p5_c    <= 1'b1;
					default: begin end
				endcase
			end
			if (state_frw_q[1] && wait_phase_e == 4'd5) begin
				base_lt_r  <= base_lt_w;
				base_eq_r  <= base_eq_w;
				lim_lt_r   <= lim_lt_w;
				lim_eq_r   <= lim_eq_w;
				frw_p6_c   <= 1'b1;
			end
			if (state_frw_q[2] && wait_phase_e > 4'd5)
				flush_in_range_r  <= in_range_comb;
				flush_in_range_rb <= in_range_comb;
				flush_in_range_rc <= in_range_comb;
				flush_in_range_rd <= in_range_comb;
				flush_in_range_re <= in_range_comb;

			case (state_q)
				S_IDLE: flush_set <= {SET_W{1'b0}};
				S_READ_WAIT: begin
					if (wait_phase_g == 4'd4)
						vway_tq_m <= vic_way_w2;
					else if (wait_phase_g == 4'd6) begin
						hit_r      <= hit;
						hit_way_r  <= hit_way_idx;
						hit_way_rb <= hit_way_idx;
						hit_way_rc <= hit_way_idx;
					end
				end
				S_LOOKUP: begin
					if (req_nc_m[10])
						m_req_valid <= 1'b1;
					else if (!hit_r_m[10])
						m_req_valid <= 1'b1;
					else if (!req_write_m[10]) begin
						s_rsp_valid <= 1'b1;
						s_rsp_write <= 1'b0;
						s_rsp_error <= 1'b0;
					end
				end
				S_WRITE_COMMIT: begin
					if (wait_phase != 4'd0) begin
						s_rsp_valid <= 1'b1;
						s_rsp_write <= pending_rsp_write;
						s_rsp_error <= pending_rsp_error;
					end
				end
				S_EVICT_REQ: if (m_req_ready) m_req_valid <= 1'b0;
				S_EVICT_WAIT: if (m_rsp_wg_q[9]) m_req_valid <= 1'b1;
				S_REFILL_REQ: if (m_req_ready) m_req_valid <= 1'b0;
				S_BYPASS_REQ: if (m_req_ready) m_req_valid <= 1'b0;
				S_BYPASS_WAIT: if (m_rsp_valid_qb && (m_rsp_write_qb == req_write)) begin
					s_rsp_valid <= 1'b1;
					s_rsp_write <= m_rsp_write_q;
					s_rsp_error <= m_rsp_error_q;
				end
				S_FLUSH_EVICT: if (m_req_ready) m_req_valid <= 1'b0;
				S_FLUSH_READ: if (flush_in_range_rb && inv_clean_rb) m_req_valid <= 1'b1;
				default: begin end
			endcase
			if (state_f == S_READ_WAIT && wait_phase_g == 4'd6) begin
				hit_way_rd   <= hit_way_idx;
				hit_way_re   <= hit_way_idx;
				victim_way_r <= victim_way_idx;
			end
			if (state_f == S_LOOKUP) begin
				if (!req_nc_m[20] && hit_r_m[20] && req_write_m[20]) begin
					pending_rsp_write <= 1'b1;
					pending_rsp_error <= 1'b0;
				end else if (!req_nc_m[20] && !hit_r_m[20]) begin
					active_victim_way <= victim_way_r;
				end
			end else if (state_f == S_REFILL_WAIT && m_rsp_rg_q[2]) begin
				pending_rsp_write <= req_write;
				pending_rsp_error <= m_rsp_error_q;
			end
			if (state_d == S_LOOKUP && !req_nc_m[23] && !hit_r_m[23]) begin
				active_victim_way_b <= victim_way_r;
			end
			if (state_g == S_LOOKUP) begin
				if (!req_nc_m[21] && !hit_r_m[21]) begin
					active_victim_way_c <= victim_way_r;
				end
				if (!req_nc_m[22] && !hit_r_m[22]) begin
					active_victim_way_d <= victim_way_r;
				end
			end
		end
	end

	wire unused_co = &{1'b0, flush_set_co, quiesce, req_high, req_tag, unused_hit_nz, unused_lim_eq0,
		hit_r, way_tag_q4[1], way_tag_q4[2], way_tag_q4[3], flush_tag_q4[1], flush_tag_q4[2], flush_tag_q4[3],
		set_has_dirty_r, st_evw_m[9:2], st_lk_m[9],
		req_write_m[23], req_write_m[19], req_write_m[17:9], req_write_m[7:0],
		st_idle_fl_s_unused, flush_line_addr, next_wait_phase_co};
endmodule

`default_nettype wire
