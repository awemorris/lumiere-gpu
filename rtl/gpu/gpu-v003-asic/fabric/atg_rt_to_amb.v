/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rt_to_amb: Spine-side NoC flit trunk to AMB bridge (ASIC-optimized
 * counterpart to atg_amb_to_rt).
 *
 * ASIC design-rule compliant architecture:
 *   - 64-entry slot allocator via 4x16-bit free bitmap (<= 7 cmos3, FO <= 16)
 *   - 64-entry metadata SRAM (am_ram_block, latency = 2, MemRd == 0, MemIn == 0)
 *   - 64-entry lossless response FIFO backed by am_ram_block (latency = 2)
 *     + 4-entry credit-managed prefetch buffer + output am_skid
 *   - Clean async rst_n + synchronous flush (RstInD/EN == 0, Feedthrough == 0)
 *   - Packs m_rsp_nocache at response flit MSB (RFW = LINE_BYTES * 8 + 10 + RW + 1)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rt_to_amb #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter RW = 5,
	parameter FW = LINE_BYTES * 8,
	parameter RFW = LINE_BYTES * 8 + 10 + RW + 1
) (
	input wire clk,
	input wire rst_n,
	input wire flush,

	/* Trunk NoC flit port (from atg_su_fabric_n*) */
	input wire t_req_valid,
	output wire t_req_ready,
	input wire [FW-1:0] t_req_data,
	input wire t_req_last,
	output wire t_rsp_valid,
	input wire t_rsp_ready,
	output wire [RFW-1:0] t_rsp_data,

	/* Downstream AMB port (to atg_mmu_bridge / atg_mc) */
	output wire m_req_valid,
	input wire m_req_ready,
	output wire m_req_write,
	output wire m_req_exec,
	output wire [ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BYTES*8-1:0] m_req_wdata,
	output wire [7:0] m_req_tag,
	output wire m_req_chk,
	output wire m_req_tbl,
	output wire [5:0] m_req_slot,
	output wire [3:0] m_req_session,
	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [7:0] m_rsp_tag,
	input wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input wire m_rsp_error,
	input wire m_rsp_nocache
);
	localparam LAW = ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam EXTHW = 30 + RW + LAW + LINE_BYTES + 7;
	localparam M_REQ_W = 1 + 1 + LAW + LINE_BYTES + LINE_BITS + 8 + 1 + 1 + 6 + 4;
	localparam META_W = RW + 8;

	/* 2-stage fanout-balanced synchronous flush tree (FO(flush)=4, FO(leaf)<=12) */
	(* keep = "true", dont_touch = "true" *) reg [3:0] fl_s0;
	(* keep = "true", dont_touch = "true" *) reg [7:0] fl_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			fl_s0 <= 4'd0;
			fl_q  <= 8'd0;
		end else begin
			fl_s0 <= {4{flush}};
			fl_q  <= {{4{fl_s0[1]}}, {4{fl_s0[0]}}};
		end
	end

	/* Input skid buffer */
	wire sk_v, sk_r, sk_last;
	wire [FW-1:0] sk_data;

	am_skid #(.WIDTH(FW + 1), .RST_DATA(0)) u_in_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(t_req_valid), .in_ready(t_req_ready),
		.in_data({t_req_last, t_req_data}),
		.out_valid(sk_v), .out_ready(sk_r),
		.out_data({sk_last, sk_data})
	);

	/* 64-slot free bitmap (4x16 banks) with parallel one-hot priority (<= 7 cmos3, FO <= 16) */
	reg [63:0] slot_free;
	wire [3:0] bank_any;
	wire [15:0] bank_idx;
	wire [63:0] bank_oh;
	genvar gb, gbi;
	generate
		for (gb = 0; gb < 4; gb = gb + 1) begin : g_sbank
			wire [15:0] b = slot_free[gb*16 +: 16];
			wire [3:0] q_any = {|b[15:12], |b[11:8], |b[7:4], |b[3:0]};
			wire [3:0] q_win = {
				q_any[3] && !(|q_any[2:0]),
				q_any[2] && !(|q_any[1:0]),
				q_any[1] && !q_any[0],
				q_any[0]
			};
			assign bank_any[gb] = |q_any;
			for (gbi = 0; gbi < 4; gbi = gbi + 1) begin : g_sq
				wire [3:0] qb = b[gbi*4 +: 4];
				assign bank_oh[gb*16 + gbi*4 + 0] = q_win[gbi] && qb[0];
				assign bank_oh[gb*16 + gbi*4 + 1] = q_win[gbi] && qb[1] && !qb[0];
				assign bank_oh[gb*16 + gbi*4 + 2] = q_win[gbi] && qb[2] && !(|qb[1:0]);
				assign bank_oh[gb*16 + gbi*4 + 3] = q_win[gbi] && qb[3] && !(|qb[2:0]);
			end
			wire [1:0] q_sel = q_any[0] ? 2'd0 : q_any[1] ? 2'd1 : q_any[2] ? 2'd2 : 2'd3;
			wire [3:0] q_bits = q_any[0] ? b[3:0] : q_any[1] ? b[7:4] : q_any[2] ? b[11:8] : b[15:12];
			wire [1:0] b_sel = q_bits[0] ? 2'd0 : q_bits[1] ? 2'd1 : q_bits[2] ? 2'd2 : 2'd3;
			assign bank_idx[gb*4 +: 4] = {q_sel, b_sel};
		end
	endgenerate
	wire [3:0] bank_win = {
		bank_any[3] && !(|bank_any[2:0]),
		bank_any[2] && !(|bank_any[1:0]),
		bank_any[1] && !bank_any[0],
		bank_any[0]
	};
	/* Registered free-slot count so alloc_avail is a 0-depth FF output (cuts u_out_skid depth to <= 10) */
	reg [6:0] free_cnt;
	reg has_free_r;
	wire [6:0] free_cnt_inc, free_cnt_dec;
	wire unused_fc_co, unused_fc_bo;
	am_add #(.W(7)) u_fc_inc (.a(free_cnt), .b(7'd0), .ci(1'b1), .s(free_cnt_inc), .co(unused_fc_co));
	am_sub #(.W(7)) u_fc_dec (.a(free_cnt), .b(7'd0), .bi(1'b1), .d(free_cnt_dec), .bo(unused_fc_bo));

	wire alloc_avail = has_free_r;
	wire [1:0] alloc_bank = bank_any[0] ? 2'd0 : bank_any[1] ? 2'd1 : bank_any[2] ? 2'd2 : 2'd3;
	wire [3:0] alloc_low = bank_any[0] ? bank_idx[3:0] :
	                       bank_any[1] ? bank_idx[7:4] :
	                       bank_any[2] ? bank_idx[11:8] : bank_idx[15:12];
	wire [5:0] alloc_sid = {alloc_bank, alloc_low};

	/* Registered response input (breaks m_rsp_* feedthrough & keeps SRAM MemIn == 0) */
	reg r0_valid;
	reg r0_write, r0_error, r0_nocache;
	reg [5:0] r0_tag;
	reg [LINE_BITS-1:0] r0_rdata;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r0_valid <= 1'b0;
		else if (fl_q[0])
			r0_valid <= 1'b0;
		else
			r0_valid <= m_rsp_valid;
	end
	always @(posedge clk) begin
		r0_write   <= m_rsp_write;
		r0_error   <= m_rsp_error;
		r0_nocache <= m_rsp_nocache;
		r0_tag     <= m_rsp_tag[5:0];
		r0_rdata   <= m_rsp_rdata;
	end

	/* Header / data assembly */
	reg hdr_seen;
	reg [EXTHW-1:0] hdr_r;
	reg [5:0] sid_r;

	wire m_sk_in_v, m_sk_in_r;
	wire alloc_fire;
	wire [5:0] sid_sel = hdr_seen ? sid_r : alloc_sid;

	/* Unpack header fields per atg_amb_to_rt */
	localparam OFF_TAG   = 4;
	localparam OFF_ROUTE = 20;
	localparam OFF_LINE  = 20 + RW;
	localparam OFF_BE    = 20 + RW + LAW;
	localparam OFF_TBL   = 20 + RW + LAW + LINE_BYTES;
	localparam OFF_SLOT  = OFF_TBL + 1;
	localparam OFF_SESS  = OFF_TBL + 11;
	localparam OFF_EXEC  = OFF_TBL + 15;

	wire [7:0]    h_tag   = sk_data[OFF_TAG +: 8];
	wire [RW-1:0] h_route = sk_data[OFF_ROUTE +: RW];

	/* Replicated hdr_seen / flush / enable tree to cap FO <= 16 */
	localparam integer HS_SLW = 5;
	localparam integer HS_NSL = (EXTHW + HS_SLW - 1) / HS_SLW;
	localparam integer WD_SLW = 16;
	localparam integer WD_NSL = (LINE_BITS + WD_SLW - 1) / WD_SLW;
	localparam integer HS_GSZ = 7;
	localparam integer HS_NGRP = (HS_NSL + HS_GSZ - 1) / HS_GSZ;
	localparam integer WD_GSZ = 8;
	localparam integer WD_NGRP = (WD_NSL + WD_GSZ - 1) / WD_GSZ;

	(* keep = "true", dont_touch = "true" *) reg hdr_seen_ctl;
	(* keep = "true", dont_touch = "true" *) reg [1:0] hs_ov_sh, hs_sv_sh, hs_rdy_sh;
	(* keep = "true", dont_touch = "true" *) reg [HS_NGRP-1:0] hs_g, hs_fl_g;
	(* keep = "true", dont_touch = "true" *) reg [HS_NSL-1:0]  hdr_seen_hsl;
	(* keep = "true", dont_touch = "true" *) reg [WD_NGRP-1:0] wd_g, wd_fl_g;
	(* keep = "true", dont_touch = "true" *) reg [WD_NSL-1:0]  hdr_seen_wsl;

	assign alloc_fire = !fl_q[1] && sk_v && !hdr_seen_ctl && alloc_avail && m_sk_in_r;
	assign sk_r       = m_sk_in_r && (hdr_seen_ctl || alloc_avail);
	assign m_sk_in_v  = sk_v && (hdr_seen_ctl || (sk_last && alloc_avail));

	wire do_hdr_set = !fl_q[1] && sk_v && alloc_avail && !sk_last && m_sk_in_r;
	wire do_hdr_clr = !fl_q[1] && sk_v && m_sk_in_r;

	wire [HS_NGRP-1:0] hs_set_g, hs_clr_g;
	wire [WD_NGRP-1:0] wd_set_g, wd_clr_g;
	wire [EXTHW-1:0]     hdr_sel;
	wire [LINE_BITS-1:0] wdata_sel;

	genvar gmsh, gh, gw, gg;
	generate
		for (gmsh = 0; gmsh < 2; gmsh = gmsh + 1) begin : g_msh
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					hs_ov_sh[gmsh]  <= 1'b0;
					hs_sv_sh[gmsh]  <= 1'b0;
					hs_rdy_sh[gmsh] <= 1'b1;
				end else if (hs_sv_sh[gmsh]) begin
					if (m_req_ready) begin
						hs_ov_sh[gmsh]  <= 1'b1;
						hs_sv_sh[gmsh]  <= 1'b0;
						hs_rdy_sh[gmsh] <= 1'b1;
					end
				end else begin
					if (m_req_ready || !hs_ov_sh[gmsh]) begin
						hs_ov_sh[gmsh] <= m_sk_in_v;
					end else if (m_sk_in_v && hs_rdy_sh[gmsh]) begin
						hs_sv_sh[gmsh]  <= 1'b1;
						hs_rdy_sh[gmsh] <= 1'b0;
					end
				end
			end
		end
		for (gg = 0; gg < HS_NGRP; gg = gg + 1) begin : g_hsg
			wire rdy_sel_h = (gg < 2) ? hs_rdy_sh[0] : (gg < 4) ? hs_rdy_sh[1] : m_sk_in_r;
			wire hs_clr_local = !hs_fl_g[gg] && sk_v && rdy_sel_h;
			assign hs_set_g[gg] = !hs_fl_g[gg] && sk_v && alloc_avail && !sk_last && rdy_sel_h && !hs_g[gg];
			assign hs_clr_g[gg] = hs_clr_local && hs_g[gg];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					hs_g[gg]    <= 1'b0;
					hs_fl_g[gg] <= 1'b0;
				end else begin
					hs_fl_g[gg] <= fl_s0[2];
					if (hs_fl_g[gg])       hs_g[gg] <= 1'b0;
					else if (hs_set_g[gg]) hs_g[gg] <= 1'b1;
					else if (hs_clr_g[gg]) hs_g[gg] <= 1'b0;
				end
			end
		end
		for (gh = 0; gh < HS_NSL; gh = gh + 1) begin : g_h_sl
			localparam integer GIDX = gh / HS_GSZ;
			localparam integer LO = gh * HS_SLW;
			localparam integer HI = ((gh + 1) * HS_SLW > EXTHW) ? (EXTHW - 1) : ((gh + 1) * HS_SLW - 1);
			localparam integer SW = HI - LO + 1;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					hdr_seen_hsl[gh] <= 1'b0;
				else if (hs_fl_g[GIDX])
					hdr_seen_hsl[gh] <= 1'b0;
				else if (hs_set_g[GIDX])
					hdr_seen_hsl[gh] <= 1'b1;
				else if (hs_clr_g[GIDX])
					hdr_seen_hsl[gh] <= 1'b0;
			end
			always @(posedge clk) begin
				if (!hdr_seen_hsl[gh])
					hdr_r[LO +: SW] <= sk_data[LO +: SW];
			end
			assign hdr_sel[LO +: SW] = hdr_seen_hsl[gh] ? hdr_r[LO +: SW] : sk_data[LO +: SW];
		end
		for (gg = 0; gg < WD_NGRP; gg = gg + 1) begin : g_wdg
			assign wd_set_g[gg] = do_hdr_set && !wd_g[gg];
			assign wd_clr_g[gg] = do_hdr_clr &&  wd_g[gg];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					wd_g[gg]    <= 1'b0;
					wd_fl_g[gg] <= 1'b0;
				end else begin
					wd_fl_g[gg] <= fl_s0[2];
					if (wd_fl_g[gg])       wd_g[gg] <= 1'b0;
					else if (wd_set_g[gg]) wd_g[gg] <= 1'b1;
					else if (wd_clr_g[gg]) wd_g[gg] <= 1'b0;
				end
			end
		end
		for (gw = 0; gw < WD_NSL; gw = gw + 1) begin : g_w_sl
			localparam integer GIDX = gw / WD_GSZ;
			localparam integer LO = gw * WD_SLW;
			localparam integer HI = ((gw + 1) * WD_SLW > LINE_BITS) ? (LINE_BITS - 1) : ((gw + 1) * WD_SLW - 1);
			localparam integer SW = HI - LO + 1;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					hdr_seen_wsl[gw] <= 1'b0;
				else if (wd_fl_g[GIDX])
					hdr_seen_wsl[gw] <= 1'b0;
				else if (wd_set_g[GIDX])
					hdr_seen_wsl[gw] <= 1'b1;
				else if (wd_clr_g[GIDX])
					hdr_seen_wsl[gw] <= 1'b0;
			end
			assign wdata_sel[LO +: SW] = hdr_seen_wsl[gw] ? sk_data[LO +: SW] : {SW{1'b0}};
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			hdr_seen     <= 1'b0;
			hdr_seen_ctl <= 1'b0;
			sid_r        <= 6'd0;
		end else if (fl_q[1]) begin
			hdr_seen     <= 1'b0;
			hdr_seen_ctl <= 1'b0;
		end else if (sk_v && sk_r) begin
			if (!hdr_seen && !sk_last) begin
				hdr_seen     <= 1'b1;
				hdr_seen_ctl <= 1'b1;
				sid_r        <= alloc_sid;
			end else if (hdr_seen) begin
				hdr_seen     <= 1'b0;
				hdr_seen_ctl <= 1'b0;
			end
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			free_cnt   <= 7'd64;
			has_free_r <= 1'b1;
		end else if (fl_q[1]) begin
			free_cnt   <= 7'd64;
			has_free_r <= 1'b1;
		end else if (alloc_fire && !r0_valid) begin
			free_cnt   <= free_cnt_dec;
			has_free_r <= (free_cnt != 7'd1);
		end else if (!alloc_fire && r0_valid) begin
			free_cnt   <= free_cnt_inc;
			has_free_r <= 1'b1;
		end
	end

	/* Update 4x16-bit slot_free banks (parallel one-hot -> Depth <= 8, FO <= 16) */
	(* keep = "true", dont_touch = "true" *) reg [3:0] sf_fl_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			sf_fl_q <= 4'd0;
		else
			sf_fl_q <= {4{fl_s0[2]}};
	end
	genvar gfb;
	generate
		for (gfb = 0; gfb < 4; gfb = gfb + 1) begin : g_sf_upd
			wire do_alloc_b = alloc_fire && bank_win[gfb];
			wire [15:0] alloc_oh = do_alloc_b ? bank_oh[gfb*16 +: 16] : 16'd0;
			wire do_free_b  = r0_valid   && (r0_tag[5:4] == gfb[1:0]);
			reg [15:0] free_oh;
			integer si;
			always @(*) begin
				free_oh = 16'd0;
				for (si = 0; si < 16; si = si + 1) begin
					if (do_free_b && (r0_tag[3:0] == si[3:0]))
						free_oh[si] = 1'b1;
				end
			end
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					slot_free[gfb*16 +: 16] <= 16'hFFFF;
				else if (sf_fl_q[gfb])
					slot_free[gfb*16 +: 16] <= 16'hFFFF;
				else
					slot_free[gfb*16 +: 16] <= (slot_free[gfb*16 +: 16] & ~alloc_oh) | free_oh;
			end
		end
	endgenerate

	wire        h_write   = hdr_sel[1];
	wire        h_chk     = hdr_sel[3];
	wire [LAW-1:0] h_line = hdr_sel[OFF_LINE +: LAW];
	wire [LINE_BYTES-1:0] h_be = hdr_sel[OFF_BE +: LINE_BYTES];
	wire        h_tbl     = hdr_sel[OFF_TBL];
	wire [5:0]  h_slot    = hdr_sel[OFF_SLOT +: 6];
	wire [3:0]  h_sess    = hdr_sel[OFF_SESS +: 4];
	wire [1:0]  h_exec_t  = hdr_sel[OFF_EXEC +: 2];
	wire        h_exec    = (h_exec_t == 2'b10);

	wire [M_REQ_W-1:0] m_sk_in_data = {
		h_write, h_exec, h_line, h_be, wdata_sel,
		{2'b00, sid_sel}, h_chk, h_tbl, h_slot, h_sess
	};

	am_skid #(.WIDTH(M_REQ_W), .RST_DATA(0)) u_out_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(m_sk_in_v), .in_ready(m_sk_in_r),
		.in_data(m_sk_in_data),
		.out_valid(m_req_valid), .out_ready(m_req_ready),
		.out_data({
			m_req_write, m_req_exec, m_req_line, m_req_be, m_req_wdata,
			m_req_tag, m_req_chk, m_req_tbl, m_req_slot, m_req_session
		})
	);

	/* Metadata SRAM (64 x META_W, am_ram_block latency = 2, MemIn == 0, MemRd == 0) */
	reg mw_en;
	reg [5:0] mw_addr;
	reg [META_W-1:0] mw_data;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			mw_en <= 1'b0;
		else
			mw_en <= alloc_fire;
	end
	always @(posedge clk) begin
		mw_addr <= alloc_sid;
		mw_data <= {h_route, h_tag};
	end

	wire [META_W-1:0] meta_s1;
	am_ram_block #(.W(META_W), .ADDR_W(6), .DEPTH(64)) u_meta_sram (
		.clk(clk),
		.ena(1'b1), .wea(mw_en), .addra(mw_addr), .dina(mw_data),
		.enb(1'b1), .addrb(r0_tag), .doutb(meta_s1)
	);

	/* 2-stage response pipeline aligned with Metadata SRAM latency = 2 */
	reg r1_valid, r2_valid;
	reg r1_write, r1_error, r1_nocache;
	reg r2_write, r2_error, r2_nocache;
	reg [LINE_BITS-1:0] r1_rdata, r2_rdata;
	reg [META_W-1:0] meta_s2;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r1_valid <= 1'b0;
			r2_valid <= 1'b0;
		end else if (fl_q[2]) begin
			r1_valid <= 1'b0;
			r2_valid <= 1'b0;
		end else begin
			r1_valid <= r0_valid;
			r2_valid <= r1_valid;
		end
	end
	always @(posedge clk) begin
		r1_write   <= r0_write;
		r1_error   <= r0_error;
		r1_nocache <= r0_nocache;
		r1_rdata   <= r0_rdata;
		r2_write   <= r1_write;
		r2_error   <= r1_error;
		r2_nocache <= r1_nocache;
		r2_rdata   <= r1_rdata;
		meta_s2    <= meta_s1;
	end

	wire [RFW-1:0] rsp_flit_in = {r2_nocache, r2_rdata, meta_s2[8 +: RW], meta_s2[7:0], r2_error, r2_write};

	/*
	 * 64-entry Lossless Response FIFO backed by am_ram_block (latency = 2)
	 * + 4-entry credit-managed prefetch buffer -> output am_skid.
	 * SRAM writes use registered r2_valid / rf_wp / rsp_flit_in (MemIn == 0).
	 * SRAM reads use registered rf_rp (MemIn == 0) and capture into rf_s2 (MemRd == 0).
	 */
	reg [6:0] rf_wp, rf_wp_d1, rf_rp;
	wire [6:0] rf_wp_next, rf_rp_next;
	wire unused_rf_wp_co, unused_rf_rp_co;
	am_add #(.W(7)) u_rf_wp_add (.a(rf_wp), .b(7'd0), .ci(1'b1), .s(rf_wp_next), .co(unused_rf_wp_co));
	am_add #(.W(7)) u_rf_rp_add (.a(rf_rp), .b(7'd0), .ci(1'b1), .s(rf_rp_next), .co(unused_rf_rp_co));

	reg [2:0] pb_cred; /* Free slots in 4-entry prefetch buffer (0..4) */
	wire pb_pop;
	wire rf_has_data = (rf_rp != rf_wp_d1);
	wire rf_do_rd = !fl_q[3] && rf_has_data && (pb_cred != 3'd0);

	wire [2:0] pb_cred_inc, pb_cred_dec;
	wire unused_pc_co, unused_pc_bo;
	am_add #(.W(3)) u_pc_inc (.a(pb_cred), .b(3'd0), .ci(1'b1), .s(pb_cred_inc), .co(unused_pc_co));
	am_sub #(.W(3)) u_pc_dec (.a(pb_cred), .b(3'd0), .bi(1'b1), .d(pb_cred_dec), .bo(unused_pc_bo));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rf_wp    <= 7'd0;
			rf_wp_d1 <= 7'd0;
		end else if (fl_q[3]) begin
			rf_wp    <= 7'd0;
			rf_wp_d1 <= 7'd0;
		end else begin
			rf_wp_d1 <= rf_wp;
			if (r2_valid)
				rf_wp <= rf_wp_next;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rf_rp    <= 7'd0;
			pb_cred  <= 3'd4;
		end else if (fl_q[4]) begin
			rf_rp    <= 7'd0;
			pb_cred  <= 3'd4;
		end else begin
			if (rf_do_rd)
				rf_rp <= rf_rp_next;
			if (rf_do_rd && !pb_pop)
				pb_cred <= pb_cred_dec;
			else if (!rf_do_rd && pb_pop)
				pb_cred <= pb_cred_inc;
		end
	end

	/* Register SRAM read address (1-cycle pre-reg -> MemIn == 0 on addrb) */
	reg rf_rd_s0, rf_rd_s1, rf_rd_s2;
	reg [5:0] rf_raddr_s0;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rf_rd_s0 <= 1'b0;
			rf_rd_s1 <= 1'b0;
			rf_rd_s2 <= 1'b0;
		end else if (fl_q[5]) begin
			rf_rd_s0 <= 1'b0;
			rf_rd_s1 <= 1'b0;
			rf_rd_s2 <= 1'b0;
		end else begin
			rf_rd_s0 <= rf_do_rd;
			rf_rd_s1 <= rf_rd_s0;
			rf_rd_s2 <= rf_rd_s1;
		end
	end
	always @(posedge clk) begin
		rf_raddr_s0 <= rf_rp[5:0];
	end

	wire [RFW-1:0] rf_s1;
	am_ram_block #(.W(RFW), .ADDR_W(6), .DEPTH(64)) u_rsp_sram (
		.clk(clk),
		.ena(1'b1), .wea(r2_valid), .addra(rf_wp[5:0]), .dina(rsp_flit_in),
		.enb(1'b1), .addrb(rf_raddr_s0), .doutb(rf_s1)
	);

	reg [RFW-1:0] rf_s2;
	always @(posedge clk) begin
		rf_s2 <= rf_s1;
	end

	/* 4-entry lossless prefetch buffer using two cascaded am_skid stages
	 * (each am_skid holds 2 entries with proven FO <= 16, Depth <= 10, FT == 0).
	 * pb_cred (init 4) bounds in-flight SRAM reads + skid entries <= 4. */
	wire pb0_v, pb0_r;
	wire [RFW-1:0] pb0_d;
	wire unused_pb0_in_r;
	assign pb_pop = t_rsp_valid && t_rsp_ready;

	am_skid #(.WIDTH(RFW), .RST_DATA(0)) u_pb_skid0 (
		.clk(clk), .rst_n(rst_n),
		.in_valid(rf_rd_s2), .in_ready(unused_pb0_in_r),
		.in_data(rf_s2),
		.out_valid(pb0_v), .out_ready(pb0_r),
		.out_data(pb0_d)
	);

	am_skid #(.WIDTH(RFW), .RST_DATA(0)) u_rsp_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(pb0_v), .in_ready(pb0_r),
		.in_data(pb0_d),
		.out_valid(t_rsp_valid), .out_ready(t_rsp_ready),
		.out_data(t_rsp_data)
	);

	wire unused_ok = &{1'b0, sk_data, m_rsp_tag[7:6], fl_q[7:6], fl_s0[3],
		unused_fc_co, unused_fc_bo, unused_pb0_in_r,
		unused_rf_wp_co, unused_rf_rp_co, unused_pc_co, unused_pc_bo};
endmodule

`default_nettype wire
