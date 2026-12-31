/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_index: VF index stage: walks FIRST..FIRST+COUNT (non-indexed) or
 * reads the index buffer (u16/u32), detects primitive restart, and repeats
 * for INSTANCE_COUNT instances.
 *
 * On kick the walk starts from the STATE words of the VF range (the CP does
 * not change them under a draw; a kick while busy is ignored).
 * Non-indexed: iv_index = FIRST + n, no memory access.  Indexed: the lines
 * of INDEX_BASE + (FIRST + n) * size are read in order (one line request
 * ahead, two line buffers, the tag names the buffer) and each line's
 * indices go out one per cycle; INDEX_BASE is aligned to the index size,
 * so an index never crosses a line.  With PRIM_RESTART[0], 0xFFFF (u16) or
 * 0xFFFFFFFF (u32) goes out as iv_restart.  The whole walk repeats for each
 * instance (iv_inst = FIRST_INSTANCE + i; the lines are read again).
 * iv_last marks the last item of the last instance.  COUNT 0 or
 * INSTANCE_COUNT 0 sends nothing.  rsp_error stops the walk without iv_last
 * (the MC faulted; the CP resets the VF); busy stays up until the requests
 * in flight are answered.  See spec/gpu/vf/atg_vf_index.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_index #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5	/* log2(LINE_BYTES) */
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire kick,
	input wire sess_abort,
`ifdef CFG_HAS_GPC
	input wire run_override,
	input wire [31:0] run_first,
	input wire [31:0] run_count,
	input wire [31:0] run_finst,
	input wire [31:0] run_icount,
`endif
	output wire busy,
	/* Index stream (atg_vf_index -> atg_vf_asm) */
	output wire iv_valid,
	input wire iv_ready,
	output wire [31:0] iv_index,
	output wire [31:0] iv_inst,
	output wire iv_restart,
	output wire iv_last,
	/* AMB client port (design §4.1) */
	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error
);
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam NHALVES = LB / 16;

	wire rst_sync = !rst_n;

	/* Carry-free 32-bit constant comparisons */
	function [5:0] cmp32_const_chunks;
		input [31:0] x;
		input [31:0] c;
		begin
			cmp32_const_chunks[0] = (x[5:0]   == c[5:0]);
			cmp32_const_chunks[1] = (x[11:6]  == c[11:6]);
			cmp32_const_chunks[2] = (x[17:12] == c[17:12]);
			cmp32_const_chunks[3] = (x[23:18] == c[23:18]);
			cmp32_const_chunks[4] = (x[29:24] == c[29:24]);
			cmp32_const_chunks[5] = (x[31:30] == c[31:30]);
		end
	endfunction

	/* STATE indices of the VF range (design §2.3) */
	reg [31:0] s_ibase, s_first, s_count, s_icount, s_finst;
	reg [1:0] s_ifmt;
	reg s_restart;
	reg s_count_nz, s_count_is1, s_icount_nz, s_icount_is1;

	/* Pipelined MMIO writes for static draw parameters */
	wire we_ifmt   = st_we && (st_idx == GHCI_S_INDEX_FORMAT);
	wire we_count  = st_we && (st_idx == GHCI_S_COUNT);
	wire we_icount = st_we && (st_idx == GHCI_S_INSTANCE_COUNT);

	wire [5:0] wdata_z_c = cmp32_const_chunks(st_wdata, 32'd0);
	wire [5:0] wdata_1_c = cmp32_const_chunks(st_wdata, 32'd1);
	wire wdata_is0 = &wdata_z_c;
	wire wdata_is1 = &wdata_1_c;

	reg [31:0] st_wd_r;
	reg we_ibase_r, we_first_r, we_count_r, we_icount_r, we_finst_r, we_rst_r, we_ifmt_r;
	reg st_wdata_is1_r;
	reg s_ind_r;
	reg s_ifmt_u32_sel;
	reg s_ifmt_u32_a, s_ifmt_u32_b;

	always @(posedge clk) begin
		st_wd_r        <= st_wdata;
		st_wdata_is1_r <= wdata_is1;
	end

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			we_ibase_r  <= 1'b0;
			we_first_r  <= 1'b0;
			we_count_r  <= 1'b0;
			we_icount_r <= 1'b0;
			we_finst_r  <= 1'b0;
			we_rst_r    <= 1'b0;
			we_ifmt_r   <= 1'b0;
			s_ibase     <= 32'd0;
			s_ifmt      <= 2'd0;
			s_ifmt_u32_sel <= 1'b0;
			s_ind_r        <= 1'b0;
			s_ifmt_u32_a   <= 1'b0;
			s_ifmt_u32_b   <= 1'b0;
			s_first     <= 32'd0;
			s_count     <= 32'd0;
			s_restart   <= 1'b0;
			s_icount    <= 32'd0;
			s_finst     <= 32'd0;
			s_count_nz   <= 1'b0;
			s_count_is1  <= 1'b0;
			s_icount_nz  <= 1'b0;
			s_icount_is1 <= 1'b0;
		end else begin
			we_ibase_r  <= st_we && (st_idx == GHCI_S_INDEX_BASE);
			we_first_r  <= st_we && (st_idx == GHCI_S_FIRST);
			we_count_r  <= st_we && (st_idx == GHCI_S_COUNT);
			we_icount_r <= st_we && (st_idx == GHCI_S_INSTANCE_COUNT);
			we_finst_r  <= st_we && (st_idx == GHCI_S_FIRST_INSTANCE);
			we_rst_r    <= st_we && (st_idx == GHCI_S_PRIM_RESTART);
			we_ifmt_r   <= we_ifmt;

			if (we_ifmt) begin
				s_ifmt         <= st_wdata[1:0];
				s_ifmt_u32_sel <= st_wdata[1];
				s_ind_r        <= (st_wdata[1:0] != 2'd0);
			end
			if (we_ifmt_r) begin
				s_ifmt_u32_a <= s_ifmt_u32_sel;
				s_ifmt_u32_b <= s_ifmt_u32_sel;
			end
			if (we_count)
				s_count_nz <= !wdata_is0;
			if (we_icount)
				s_icount_nz <= !wdata_is0;

			if (we_ibase_r)  s_ibase <= st_wd_r;
			if (we_first_r)  s_first <= st_wd_r;
			if (we_count_r) begin
				s_count     <= st_wd_r;
				s_count_is1 <= st_wdata_is1_r;
			end
			if (we_rst_r)    s_restart <= st_wd_r[0];
			if (we_icount_r) begin
				s_icount     <= st_wd_r;
				s_icount_is1 <= st_wdata_is1_r;
			end
			if (we_finst_r)  s_finst <= st_wd_r;
`ifdef CFG_HAS_GPC
			if (kick && run_override) begin
				s_first      <= run_first;
				s_count      <= run_count;
				s_count_nz   <= (run_count != 32'd0);
				s_count_is1  <= (run_count == 32'd1);
				s_finst      <= run_finst;
				s_icount     <= run_icount;
				s_icount_nz  <= (run_icount != 32'd0);
				s_icount_is1 <= (run_icount == 32'd1);
			end
`endif
		end
	end

	/* INDEX_FORMAT: 0 none, 1 u16, 2 (and the reserved 3) u32 */
	genvar gb;
	wire [31:0] first_sh = s_ifmt_u32_a ? {s_first[29:0], 2'b00} : {s_first[30:0], 1'b0};
	wire [31:0] k_a0;
	wire [31:0] k_cm1;
	wire        k_a0_co, cm1_bo_unused;
	am_add #(.W(32)) u_a0  (.a(s_ibase), .b(first_sh), .ci(1'b0), .s(k_a0),  .co(k_a0_co));
	am_sub #(.W(32)) u_cm1 (.a(s_count), .b(32'd0),    .bi(1'b1), .d(k_cm1), .bo(cm1_bo_unused));

	/* Explicit one-hot state flags */
	reg        st_is_idle;
	reg        st_is_init1;
	reg [3:0]  st_is_init2_r;
	reg [1:0]  st_is_init3_r;
	reg [3:0]  st_is_init4_r;
	reg [3:0]  st_is_walk_r;
	reg        st_is_drain;

	reg ind, u32;
	reg [1:0] ind_b;
	reg [7:0] ind_iv_b;
	reg [3:0] u32_b;
	reg [1:0] u32_cm1_b;

	reg [31:0] k_a0_r;
	reg k_a0_co_r;
	reg [31:0] k_cm1_r;
	reg [31:0] a0;
	reg [LA_W-1:0] l0, lend, lend_m1;
	reg l0_eq_lend;

	wire [31:0] k_alast;
	wire al_co;
	am_add #(.W(32)) al (.a(k_a0_r), .b(k_cm1_r), .ci(1'b0), .s(k_alast), .co(al_co));

	wire [LA_W-1:0] lend_m1_w;
	wire lm1_bo_unused;
	am_sub #(.W(LA_W)) u_lend_m1 (.a(lend), .b({{(LA_W-1){1'b0}}, 1'b1}), .bi(1'b0),
		.d(lend_m1_w), .bo(lm1_bo_unused));

	/* Upper address extension (only for ADDR_W > 32) */
	wire [ADDR_W-1:0] ka0_ext;
	wire [ADDR_W-1:0] kalast_ext;
	generate
		if (ADDR_W > 32) begin : g_ib_hi
			localparam integer HI_W = ADDR_W - 32;
			reg [HI_W-1:0] s_ibase_hi;
			wire [HI_W-1:0] s_ibase_hi_p1;
			wire s_ib_p1_co_unused;
			always @(posedge clk or posedge rst_sync) begin
				if (rst_sync)
					s_ibase_hi <= {HI_W{1'b0}};
				else if (st_we && (st_idx == GHCI_S_INDEX_BASE_HI))
					s_ibase_hi <= st_wdata[HI_W-1:0];
			end
			am_add #(.W(HI_W)) u_ib_p1 (.a(s_ibase_hi), .b({HI_W{1'b0}}), .ci(1'b1),
				.s(s_ibase_hi_p1), .co(s_ib_p1_co_unused));
			assign ka0_ext    = {k_a0_co_r ? s_ibase_hi_p1 : s_ibase_hi, k_a0_r};
			assign kalast_ext = {(k_a0_co_r || al_co) ? s_ibase_hi_p1 : s_ibase_hi, k_alast};
			wire unused_ib_hi = &{1'b0, s_ib_p1_co_unused};
		end else begin : g_ib_32
			assign ka0_ext    = k_a0_r;
			assign kalast_ext = k_alast;
		end
	endgenerate

	/* Request side: line sequence l0..lend, once per instance */
	reg rq_pend, rq_more, rq_slot;
	reg [LA_W-1:0] rq_l;
	reg [31:0] rq_ileft;
	reg rq_ileft_is1;
	reg rq_wrap_r;
	reg [1:0] rq_wrap_b;
	reg [1:0] nalloc;
	reg [1:0] inflight;

	/* Carry-free LA_W-bit equality checks: l0 == lend and rq_l == lend_m1 */
	localparam integer L_CHUNKS = (LA_W + 2) / 3;
	localparam integer L_CMP_W = L_CHUNKS * 3;
	wire [63:0] l0_pad      = {{(64-LA_W){1'b0}}, l0};
	wire [63:0] lend_pad    = {{(64-LA_W){1'b0}}, lend};
	wire [63:0] rql_pad     = {{(64-LA_W){1'b0}}, rq_l};
	wire [63:0] lend_m1_pad = {{(64-LA_W){1'b0}}, lend_m1};
	wire [L_CMP_W-1:0] l0_ext      = l0_pad[L_CMP_W-1:0];
	wire [L_CMP_W-1:0] lend_ext    = lend_pad[L_CMP_W-1:0];
	wire [L_CMP_W-1:0] rql_ext     = rql_pad[L_CMP_W-1:0];
	wire [L_CMP_W-1:0] lend_m1_ext = lend_m1_pad[L_CMP_W-1:0];
	wire [L_CHUNKS-1:0] l0_eq_c;
	wire [L_CHUNKS-1:0] rql_eq_c;
	genvar ge;
	generate
		for (ge = 0; ge < L_CHUNKS; ge = ge + 1) begin : g_eq_chunks
			assign l0_eq_c[ge]  = (l0_ext[3*ge +: 3]   == lend_ext[3*ge +: 3]);
			assign rql_eq_c[ge] = (rql_ext[3*ge +: 3] == lend_m1_ext[3*ge +: 3]);
		end
	endgenerate
	wire l0_eq_lend_w = &l0_eq_c;
	wire rql_eq_lm1_w = &rql_eq_c;

	wire [LA_W-1:0] rql_next;
	wire [31:0] rqileft_next;
	wire rql_hi_co_unused, rqi_bo_unused;
	am_add #(.W(LA_W)) u_rql_inc (.a(rq_l), .b({LA_W{1'b0}}), .ci(1'b1), .s(rql_next), .co(rql_hi_co_unused));
	am_sub #(.W(32))   u_rqi_dec (.a(rq_ileft), .b(32'd0), .bi(1'b1), .d(rqileft_next), .bo(rqi_bo_unused));

	wire [5:0] rqi_is2_c = cmp32_const_chunks(rq_ileft, 32'd2);
	wire rqi_is2 = &rqi_is2_c;

	/* Line buffers, filled by tag (16 replicated write-enables for 512b FF fanout) */
	reg [LB-1:0] buf0, buf1;
	reg [NHALVES-1:0] buf0_all1, buf1_all1;
	reg [1:0] bv;

	reg [15:0] rsp_v_r, rsp_tag0_r;
	reg rsp_err_r;
	reg [LB-1:0] rsp_d_r;
	reg [NHALVES-1:0] rsp_all1_r;
	wire rd_rsp_in = rsp_valid && !rsp_write;
	wire rd_rsp = rsp_v_r[0];
	wire rd_rsp_ok = rsp_v_r[0] && !rsp_err_r;
	wire we_buf0_a = rsp_v_r[0] && !rsp_tag0_r[0];
	wire we_buf1_a = rsp_v_r[1] &&  rsp_tag0_r[1];
	wire [NHALVES-1:0] we_buf0_b, we_buf1_b;
	generate
		for (gb = 0; gb < NHALVES; gb = gb + 1) begin : g_buf_we
			assign we_buf0_b[gb] = rsp_v_r[gb % 16] && !rsp_tag0_r[gb % 16];
			assign we_buf1_b[gb] = rsp_v_r[gb % 16] &&  rsp_tag0_r[gb % 16];
		end
	endgenerate

	wire [NHALVES-1:0] rdata_h_all1;
	generate
		for (gb = 0; gb < NHALVES; gb = gb + 1) begin : g_rh_all1
			wire [3:0] h_c;
			assign h_c[0] = &rsp_rdata[16*gb + 0  +: 4];
			assign h_c[1] = &rsp_rdata[16*gb + 4  +: 4];
			assign h_c[2] = &rsp_rdata[16*gb + 8  +: 4];
			assign h_c[3] = &rsp_rdata[16*gb + 12 +: 4];
			assign rdata_h_all1[gb] = &h_c;
		end
	endgenerate

	/* Emit side */
	reg e_slot;
	reg [7:0] e_slot_b;
	reg [31:0] e_a;
	reg [LINE_SHIFT-3:0] e_a_widx0, e_a_widx1;
	reg [1:0] e_a_w_rep [0:7];
	reg [7:0] e_a4_rep, e_a5_rep;
	reg [3:0] e_a1_rep;
	reg [31:0] e_v;
	reg [31:0] e_n;
	reg e_n_is1;
	reg [1:0] e_n_is1_b;
	reg e_line_cross;
	reg [31:0] e_inst, e_ileft;
	reg e_ileft_is1;

	/* Registered output stage for iv_* */
	reg iv_valid_r, iv_restart_r, iv_last_r;
	reg [1:0] iv_valid_b;
	reg [31:0] iv_index_r, iv_inst_r;

	/* Word selection from buf0 / buf1 (8 groups of 4 bits for 32:1 mux fanout) */
	wire [31:0] w32;
	generate
		for (gb = 0; gb < 32; gb = gb + 1) begin : g_w32_mux
			localparam integer SGRP = gb / 4;
			wire [1:0] wsel = e_a_w_rep[SGRP];
			if (LINE_BYTES == 64) begin : g_w32_64
				wire m0_00 = buf0[{2'b00, wsel, gb[4:0]}];
				wire m0_01 = buf0[{2'b01, wsel, gb[4:0]}];
				wire m0_10 = buf0[{2'b10, wsel, gb[4:0]}];
				wire m0_11 = buf0[{2'b11, wsel, gb[4:0]}];
				wire m1_00 = buf1[{2'b00, wsel, gb[4:0]}];
				wire m1_01 = buf1[{2'b01, wsel, gb[4:0]}];
				wire m1_10 = buf1[{2'b10, wsel, gb[4:0]}];
				wire m1_11 = buf1[{2'b11, wsel, gb[4:0]}];
				wire m0_w = e_a5_rep[SGRP] ? (e_a4_rep[SGRP] ? m0_11 : m0_10) : (e_a4_rep[SGRP] ? m0_01 : m0_00);
				wire m1_w = e_a5_rep[SGRP] ? (e_a4_rep[SGRP] ? m1_11 : m1_10) : (e_a4_rep[SGRP] ? m1_01 : m1_00);
				assign w32[gb] = e_slot_b[SGRP] ? m1_w : m0_w;
			end else begin : g_w32_32
				wire m0_lo = buf0[{1'b0, wsel, gb[4:0]}];
				wire m0_hi = buf0[{1'b1, wsel, gb[4:0]}];
				wire m1_lo = buf1[{1'b0, wsel, gb[4:0]}];
				wire m1_hi = buf1[{1'b1, wsel, gb[4:0]}];
				wire w_bit = e_slot_b[SGRP] ?
					(e_a4_rep[SGRP] ? m1_hi : m1_lo) :
					(e_a4_rep[SGRP] ? m0_hi : m0_lo);
				assign w32[gb] = w_bit;
			end
		end
	endgenerate

	wire h0_all1 = e_slot ? buf1_all1[{e_a_widx0, 1'b0}] : buf0_all1[{e_a_widx0, 1'b0}];
	wire h1_all1 = e_slot ? buf1_all1[{e_a_widx1, 1'b1}] : buf0_all1[{e_a_widx1, 1'b1}];
	wire raw_is_restart = ind && s_restart && (u32 ? (h0_all1 && h1_all1) : (e_a[1] ? h1_all1 : h0_all1));

	wire e_have_walk = st_is_walk_r[0] && !sess_abort && (!ind || (e_slot ? bv[1] : bv[0]));
	wire out_free = !iv_valid_r || iv_ready;
	wire take = e_have_walk && out_free;

	assign iv_valid   = iv_valid_r;
	assign iv_index   = iv_index_r;
	assign iv_inst    = iv_inst_r;
	assign iv_restart = iv_restart_r;
	assign iv_last    = iv_last_r;
	assign busy       = !st_is_idle || iv_valid_r;

	wire inst_end = e_n_is1;
	wire [31:0] e_anext;
	wire [31:0] ev_next;
	wire [31:0] einst_next;
	wire [31:0] en_next;
	wire [31:0] eileft_next;
	wire ad_co_unused, ev_co_unused, ei_co_unused, en_bo_unused, eil_bo_unused;

	assign e_anext[0] = e_a[0];
	am_add #(.W(31)) ad (.a(e_a[31:1]), .b({29'd0, u32_cm1_b[0], !u32_cm1_b[0]}), .ci(1'b0),
		.s(e_anext[31:1]), .co(ad_co_unused));
	am_add #(.W(32)) u_ev_inc    (.a(e_v),     .b(32'd0), .ci(1'b1), .s(ev_next),     .co(ev_co_unused));
	am_add #(.W(32)) u_einst_inc (.a(e_inst),  .b(32'd0), .ci(1'b1), .s(einst_next),  .co(ei_co_unused));
	am_sub #(.W(32)) u_en_dec    (.a(e_n),     .b(32'd0), .bi(1'b1), .d(en_next),     .bo(en_bo_unused));
	am_sub #(.W(32)) u_eil_dec   (.a(e_ileft), .b(32'd0), .bi(1'b1), .d(eileft_next), .bo(eil_bo_unused));

	wire [5:0] en_is2_c  = cmp32_const_chunks(e_n, 32'd2);
	wire [5:0] eil_is2_c = cmp32_const_chunks(e_ileft, 32'd2);
	wire en_is2  = &en_is2_c;
	wire eil_is2 = &eil_is2_c;

	/* Line boundary crossing pre-registered in e_line_cross */
	wire pop = st_is_walk_r[1] && !sess_abort && ind_b[0] && (e_slot_b[0] ? bv[1] : bv[0]) && (!iv_valid_b[0] || iv_ready) && (e_n_is1_b[0] || e_line_cross);
	wire rq_cand = !rq_pend && st_is_walk_r[1] && !sess_abort && ind_b[1] && rq_more;
	wire rq_new = rq_cand && (!nalloc[1] || pop);

	assign req_valid = rq_pend;
	assign req_write = 1'b0;
	assign req_line  = rq_l;
	assign req_be    = {LINE_BYTES{1'b0}};
	assign req_wdata = {LB{1'b0}};
	assign req_tag   = {7'd0, rq_slot};
	wire rq_take = rq_pend && req_ready;

	wire [1:0] inflight_next;
	assign inflight_next[1] = (inflight[1] && (rq_take || !rd_rsp)) ||
		(inflight[0] && rq_take && !rd_rsp);
	assign inflight_next[0] = (inflight[1] && !rq_take && rd_rsp) ||
		(inflight[0] && (rq_take == rd_rsp)) ||
		(!inflight[1] && !inflight[0] && rq_take && !rd_rsp);

	wire rq_pend_next     = !rq_take && (rq_pend || rq_new);
	wire rq_wrap_next     = st_is_init3_r[1] ? l0_eq_lend_w : (rq_take ? (rq_wrap_b[0] ? l0_eq_lend : rql_eq_lm1_w) : rq_wrap_b[0]);
	wire rq_ileft_is1_nxt = st_is_init2_r[0] ? s_icount_is1 : ((rq_take && rq_wrap_b[1]) ? rqi_is2 : rq_ileft_is1);

	/* Replicated walk/instance enables for wide datapath CEs */
	wire e_have_walk_a = st_is_walk_r[2] && (!ind_b[0] || (e_slot_b[0] ? bv[1] : bv[0])) && (!iv_valid_b[0] || iv_ready);
	wire e_have_walk_b = st_is_walk_r[3] && (!ind_b[1] || (e_slot_b[1] ? bv[1] : bv[0])) && (!iv_valid_b[1] || iv_ready);
	wire e_have_inst_w = st_is_walk_r[2] && e_n_is1_b[1] && (!ind_b[1] || (e_slot_b[2] ? bv[1] : bv[0])) && (!iv_valid_b[1] || iv_ready);

	wire ce_ea_a   = st_is_init4_r[0] || e_have_walk_a;
	wire ce_ea_b   = st_is_init4_r[1] || e_have_walk_b;
	wire ce_ev_w   = st_is_init4_r[2] || e_have_walk_a;
	wire ce_en_w   = st_is_init4_r[3] || e_have_walk_b;
	wire ce_inst_w = st_is_init4_r[2] || e_have_inst_w;
	wire ce_rql_w  = st_is_init2_r[1] || rq_take;
	wire ce_rqi_w  = st_is_init2_r[2] || (rq_take && rq_wrap_b[0]);

	wire sel_ea_a = st_is_init4_r[0] || e_n_is1_b[0];
	wire sel_ea_b = st_is_init4_r[1] || e_n_is1_b[1];

	wire [31:0] next_ea_val = {
		sel_ea_b ? a0[31:16] : e_anext[31:16],
		sel_ea_a ? a0[15:0]  : e_anext[15:0]
	};
	wire [31:0] next_ev_val  = sel_ea_a ? s_first  : ev_next;
	wire [31:0] next_en_val  = sel_ea_b ? s_count  : en_next;
	wire [31:0] next_ei_val  = st_is_init4_r[2] ? s_finst  : einst_next;
	wire [31:0] next_eil_val = st_is_init4_r[3] ? s_icount : eileft_next;
	wire [LA_W-1:0] next_rql_val = {
		st_is_init2_r[3] ? ka0_ext[ADDR_W-1:LINE_SHIFT+14] : (rq_wrap_b[1] ? l0[LA_W-1:14] : rql_next[LA_W-1:14]),
		st_is_init2_r[2] ? ka0_ext[LINE_SHIFT+13:LINE_SHIFT] : (rq_wrap_b[0] ? l0[13:0]    : rql_next[13:0])
	};
	wire [31:0] next_rqi_val = st_is_init2_r[3] ? s_icount : rqileft_next;

	wire [31:0] next_iv_index;
	generate
		for (gb = 0; gb < 16; gb = gb + 1) begin : g_iv_idx_mux
			localparam integer RGRP = gb / 8;
			localparam integer IGRP = gb / 4;
			assign next_iv_index[gb] = ind_iv_b[IGRP] ?
				(u32_b[RGRP] ? w32[gb] : (e_a1_rep[RGRP] ? w32[gb + 16] : w32[gb])) :
				e_v[gb];
			assign next_iv_index[gb + 16] = ind_iv_b[IGRP + 4] ?
				(u32_b[RGRP + 2] ? w32[gb + 16] : 1'b0) :
				e_v[gb + 16];
		end
	endgenerate

	integer bi, wi;
	always @(posedge clk) begin
		rsp_err_r  <= rsp_error;
		rsp_d_r    <= rsp_rdata;
		rsp_all1_r <= rdata_h_all1;
		for (bi = 0; bi < NHALVES; bi = bi + 1) begin
			if (we_buf0_b[bi])
				buf0[16*bi +: 16] <= rsp_d_r[16*bi +: 16];
			if (we_buf1_b[bi])
				buf1[16*bi +: 16] <= rsp_d_r[16*bi +: 16];
		end
		if (we_buf0_a)
			buf0_all1 <= rsp_all1_r;
		if (we_buf1_a)
			buf1_all1 <= rsp_all1_r;
	end

	wire drain_done = st_is_drain && !rq_pend && (rd_rsp ? (inflight == 2'd1) : (inflight == 2'd0));
	wire [1:0] nalloc_next;
	assign nalloc_next[1] = !drain_done && (
		(nalloc[1] && (rq_cand || !pop)) ||
		(nalloc[0] && rq_cand && !pop)
	);
	assign nalloc_next[0] = !drain_done && (
		(nalloc[1] && !rq_cand && pop) ||
		(nalloc[0] && (rq_cand == pop)) ||
		(!nalloc[1] && !nalloc[0] && rq_cand && !pop)
	);
	wire rq_more_next = sess_abort ? 1'b0 :
		st_is_init4_r[0] ? ind :
		(st_is_drain && drain_done) ? 1'b0 :
		(rq_take && rq_wrap_r && rq_ileft_is1) ? 1'b0 : rq_more;
	wire bv0_next = drain_done ? 1'b0 : (pop && !e_slot) ? 1'b0 : (rd_rsp_ok && !rsp_tag0_r[0]) ? 1'b1 : bv[0];
	wire bv1_next = drain_done ? 1'b0 : (pop &&  e_slot) ? 1'b0 : (rd_rsp_ok &&  rsp_tag0_r[1]) ? 1'b1 : bv[1];

	wire kick_go = st_is_idle && kick && s_count_nz && s_icount_nz;

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			rsp_v_r       <= 16'd0;
			rsp_tag0_r    <= 16'd0;
			st_is_idle    <= 1'b1;
			st_is_init1   <= 1'b0;
			st_is_init2_r <= 4'd0;
			st_is_init3_r <= 2'd0;
			st_is_init4_r <= 4'd0;
			st_is_walk_r  <= 4'd0;
			st_is_drain   <= 1'b0;
			ind           <= 1'b0;
			ind_b         <= 2'd0;
			ind_iv_b      <= 8'd0;
			u32           <= 1'b0;
			u32_b         <= 4'd0;
			u32_cm1_b     <= 2'd0;
			k_a0_r        <= 32'd0;
			k_a0_co_r     <= 1'b0;
			k_cm1_r       <= 32'd0;
			a0            <= 32'd0;
			l0            <= {LA_W{1'b0}};
			lend          <= {LA_W{1'b0}};
			lend_m1       <= {LA_W{1'b0}};
			l0_eq_lend    <= 1'b0;
			rq_pend       <= 1'b0;
			rq_more       <= 1'b0;
			rq_slot       <= 1'b0;
			rq_l          <= {LA_W{1'b0}};
			rq_ileft      <= 32'd0;
			rq_ileft_is1  <= 1'b0;
			rq_wrap_r     <= 1'b0;
			rq_wrap_b     <= 2'd0;
			nalloc        <= 2'd0;
			inflight      <= 2'd0;
			bv            <= 2'b00;
			e_slot        <= 1'b0;
			e_slot_b      <= 8'd0;
			e_a           <= 32'd0;
			e_a_widx0     <= {(LINE_SHIFT-2){1'b0}};
			e_a_widx1     <= {(LINE_SHIFT-2){1'b0}};
			for (wi = 0; wi < 8; wi = wi + 1)
				e_a_w_rep[wi] <= 2'd0;
			e_a4_rep      <= 8'd0;
			e_a5_rep      <= 8'd0;
			e_a1_rep      <= 4'd0;
			e_v           <= 32'd0;
			e_n           <= 32'd0;
			e_n_is1       <= 1'b0;
			e_n_is1_b     <= 2'd0;
			e_line_cross  <= 1'b0;
			e_inst        <= 32'd0;
			e_ileft       <= 32'd0;
			e_ileft_is1   <= 1'b0;
			iv_valid_r    <= 1'b0;
			iv_valid_b    <= 2'd0;
			iv_index_r    <= 32'd0;
			iv_inst_r     <= 32'd0;
			iv_restart_r  <= 1'b0;
			iv_last_r     <= 1'b0;
		end else begin
			rsp_v_r    <= {16{rd_rsp_in}};
			rsp_tag0_r <= {16{rsp_tag[0]}};
			bv         <= {bv1_next, bv0_next};
			inflight   <= inflight_next;

			k_a0_r    <= k_a0;
			k_a0_co_r <= k_a0_co;
			k_cm1_r   <= s_ifmt_u32_b ? {k_cm1[29:0], 2'b00} : {k_cm1[30:0], 1'b0};

			if (st_is_init2_r[0]) a0   <= k_a0_r;
			if (st_is_init2_r[1]) l0   <= ka0_ext[ADDR_W-1:LINE_SHIFT];
			if (st_is_init2_r[2]) lend <= kalast_ext[ADDR_W-1:LINE_SHIFT];
			if (st_is_init3_r[0]) begin
				lend_m1    <= lend_m1_w;
				l0_eq_lend <= l0_eq_lend_w;
			end

			if (ce_rql_w) rq_l     <= next_rql_val;
			if (ce_rqi_w) rq_ileft <= next_rqi_val;

			rq_pend      <= rq_pend_next;
			rq_wrap_r    <= rq_wrap_next;
			rq_wrap_b    <= {2{rq_wrap_next}};
			rq_ileft_is1 <= rq_ileft_is1_nxt;
			rq_more      <= rq_more_next;
			if (!rq_take && rq_new)
				rq_slot <= !rq_slot;
			nalloc <= nalloc_next;

			if (ce_ea_a) begin
				e_a[15:0] <= next_ea_val[15:0];
				for (wi = 0; wi < 4; wi = wi + 1)
					e_a_w_rep[wi] <= next_ea_val[3:2];
				e_a4_rep  <= {8{next_ea_val[4]}};
				e_a5_rep  <= {8{next_ea_val[5]}};
				e_a_widx0 <= next_ea_val[LINE_SHIFT-1:2];
				e_a_widx1 <= next_ea_val[LINE_SHIFT-1:2];
			end
			if (ce_ea_b) begin
				e_a[31:16] <= next_ea_val[31:16];
				for (wi = 4; wi < 8; wi = wi + 1)
					e_a_w_rep[wi] <= next_ea_val[3:2];
				e_a1_rep     <= {4{next_ea_val[1]}};
				e_line_cross <= u32_cm1_b[1] ? (&next_ea_val[LINE_SHIFT-1:2]) : (&next_ea_val[LINE_SHIFT-1:1]);
			end
			if (ce_ev_w)   e_v     <= next_ev_val;
			if (ce_en_w)   e_n     <= next_en_val;
			if (ce_inst_w) begin
				e_inst  <= next_ei_val;
				e_ileft <= next_eil_val;
			end

			if (e_have_walk_a) iv_index_r <= next_iv_index;
			if (e_have_walk_b) iv_inst_r  <= e_inst;
			if (take) begin
				iv_valid_r   <= 1'b1;
				iv_valid_b   <= 2'b11;
				iv_restart_r <= raw_is_restart;
				iv_last_r    <= e_n_is1 && e_ileft_is1;
			end else if (iv_valid_r && iv_ready) begin
				iv_valid_r <= 1'b0;
				iv_valid_b <= 2'b00;
			end

			st_is_init1   <= kick_go;
			st_is_init2_r <= {4{st_is_init1}};
			st_is_init3_r <= {2{st_is_init2_r[0]}};
			st_is_init4_r <= {4{st_is_init3_r[0]}};

			if (kick_go) begin
				st_is_idle <= 1'b0;
				ind        <= s_ind_r;
				ind_b      <= {2{s_ind_r}};
				ind_iv_b   <= {8{s_ind_r}};
				u32        <= s_ifmt_u32_sel;
				u32_b      <= {4{s_ifmt_u32_sel}};
				u32_cm1_b  <= {2{s_ifmt_u32_sel}};
			end

			if (st_is_walk_r[0]) begin
				if (rd_rsp && rsp_err_r) begin
					st_is_walk_r <= 4'd0;
					st_is_drain  <= 1'b1;
					iv_valid_r   <= 1'b0;
					iv_valid_b   <= 2'b00;
				end else if (take && inst_end && e_ileft_is1) begin
					st_is_walk_r <= 4'd0;
					st_is_idle   <= 1'b1;
				end
				if (!(rd_rsp && rsp_err_r) && take && pop) begin
					e_slot   <= !e_slot;
					e_slot_b <= {8{!e_slot}};
				end
			end

			if (st_is_drain && drain_done) begin
				st_is_drain <= 1'b0;
				st_is_idle  <= 1'b1;
			end

			if (st_is_init4_r[0]) begin
				st_is_walk_r <= 4'hF;
				rq_slot      <= 1'b1;
				e_slot       <= 1'b0;
				e_slot_b     <= 8'd0;
				e_n_is1      <= s_count_is1;
				e_n_is1_b    <= {2{s_count_is1}};
				e_ileft_is1  <= s_icount_is1;
			end else if (e_have_walk_a) begin
				e_n_is1   <= e_n_is1_b[0] ? s_count_is1 : en_is2;
				e_n_is1_b <= {2{e_n_is1_b[0] ? s_count_is1 : en_is2}};
				if (e_n_is1_b[0])
					e_ileft_is1 <= eil_is2;
			end

			if (sess_abort) begin
				st_is_init1   <= 1'b0;
				st_is_init2_r <= 4'd0;
				st_is_init3_r <= 2'd0;
				st_is_init4_r <= 4'd0;
				st_is_walk_r  <= 4'd0;
				iv_valid_r    <= 1'b0;
				iv_valid_b    <= 2'b00;
				if (st_is_walk_r[0]) begin
					st_is_drain <= 1'b1;
					st_is_idle  <= 1'b0;
				end else if (!st_is_drain) begin
					st_is_idle  <= 1'b1;
				end
			end
		end
	end

	wire unused_ok = &{1'b0, s_ifmt, rsp_tag[7:1], k_alast[LINE_SHIFT-1:0], e_a[0], e_a[31:5],
		s_first[31:30], k_cm1[31:30], k_a0_co_r, al_co,
		cm1_bo_unused, lm1_bo_unused,
		rql_hi_co_unused, rqi_bo_unused, ad_co_unused, ev_co_unused,
		ei_co_unused, en_bo_unused, eil_bo_unused};
endmodule

`default_nettype wire
