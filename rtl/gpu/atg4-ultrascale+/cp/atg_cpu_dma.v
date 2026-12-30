`ifdef SYNTH_ASIC
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_dma: The CPU's line DMA between GPU memory (AMB) and IMEM/DMEM:
 * the firmware's heap <-> DMEM copies (window DMA_*) and the CPFW image
 * load (from atg_cpu_fw).
 *
 * Window (sub-bus, data at once): 0x10 DMA_AMB and 0x11 DMA_MEM (RW,
 * line aligned; the low bits are ignored), 0x12 DMA_GO (W: [15:0] lines,
 * [16] 1 = DMEM -> memory, [17] chk: session protection checks the
 * copy's memory accesses for dma_slot, the slot of the class V packet the
 * firmware works on (none when that slot is 0), [18] tbl: the copy writes
 * the protection table; ignored while busy or with 0 lines), 0x13
 * DMA_STATUS (R: [0] busy, [1] error of the last copy, [15:8] writes not
 * yet answered).  An image load (ld_start) copies ld_words words from
 * ld_addr to offset 0 of IMEM or DMEM; it waits until a window copy has
 * finished, then pulses ld_done (with ld_error).
 *
 * Reads: up to 4 line reads outstanding (tags 0-3, one line buffer each:
 * a read is issued only for a free buffer, so the responses, which have
 * no back-pressure, always have a place), each line stored into the BRAM
 * one word per cycle.  Writes: a line is gathered from DMEM (one word per
 * cycle), then written (all bytes); the writes are counted until their
 * responses.  An error response stops the copy: no more requests, the
 * ones in flight are waited for and dropped, and error is set.  The AMB
 * request holds its payload until req_ready, and req_chk, req_tbl and
 * req_slot those of its copy (an image load: 0).
 * See spec/gpu/cp/atg_cpu_dma.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_dma #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter HAS_SB_REP = 0
) (
	input wire clk,
	input wire rst_n,
	/* Window sub-bus (from atg_cpu_win) */
	input wire sb_we,
	input wire sb_re,
	input wire [5:0] sb_idx,
	input wire [35:0] sb_idx_rep,
	input wire [31:0] sb_wdata,
	output reg [31:0] sb_rdata,
	/* Image load (from atg_cpu_fw) */
	input wire ld_start,
	input wire ld_imem,
	input wire [31:0] ld_addr,
	input wire [31:0] ld_words,
	output reg ld_done,
	output reg ld_error,
	/* Memory port (atg_cpu_mem x_*) */
	output wire x_en,
	output wire x_we,
	output wire x_imem,
	output wire [31:0] x_addr,
	output wire [31:0] x_wdata,
	input wire [31:0] x_rdata,
	output wire wait_amb,
	/* AMB client port (design §4.1) */
	output reg req_valid,
	input wire req_ready,
	output reg req_write,
	output reg [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output reg [7:0] req_tag,
	output wire req_chk,	/* session protection, held with the copy */
	output wire req_tbl,
	output wire [5:0] req_slot,
	output wire req_nocache,
	output wire req_prot,
	output wire req_virt,
	output wire [3:0] req_session,
	input wire [5:0] dma_slot,	/* the class V packet's protection slot */
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error
);
	localparam WPL = LINE_BYTES / 4;	/* words per line */
	localparam WS = LINE_SHIFT - 2;	/* log2(WPL) */
	localparam LW = ADDR_W - LINE_SHIFT;

	localparam [5:0] W_AMB = 6'h10;
	localparam [5:0] W_MEM = 6'h11;
	localparam [5:0] W_GO = 6'h12;
	localparam [5:0] W_STATUS = 6'h13;
	localparam [5:0] W_AMB_HI = 6'h14;

	localparam [1:0] S_IDLE = 2'd0;
	localparam [1:0] S_READ = 2'd1;	/* issue reads, store lines */
	localparam [1:0] S_GATHER = 2'd2;	/* read a line from DMEM */
	localparam [1:0] S_WRITE = 2'd3;	/* write it */

	reg is_idle_r, is_read_r, is_gather_r, is_write_r;
	reg [31:0] dma_amb, dma_amb_hi, dma_mem;
	reg err;
	reg [7:0] wr_out;	/* writes not yet answered */
	reg ld_pend, ld_job;	/* an image load waits / runs */
	reg ld_pimem;
	reg [31:0] ld_paddr, ld_pwords;

	/* The current copy. */
	reg j_imem;
	reg [LW-1:0] j_line;	/* next line to request */
	reg [31:0] j_mem;	/* BRAM byte offset of that line */
	reg [31:0] j_rem;	/* words not yet requested */
	reg j_chk, j_tbl;	/* session protection of the copy */
	reg [5:0] j_slot;
	reg j_nocache, j_prot, j_virt;
	reg [3:0] j_session;

	assign req_chk = j_chk;
	assign req_tbl = j_tbl;
	assign req_slot = j_slot;
	assign req_nocache = j_nocache;
	assign req_prot = j_prot;
	assign req_virt = j_virt;
	assign req_session = j_session;

	/* Read side: 4 line buffers (stored in discrete lbuf0..3 registers below). */
	reg [3:0] s_busy;	/* requested, not yet stored */
	reg [3:0] s_full;	/* data arrived */
	reg [31:0] s_dst [0:3];
	reg [WS:0] s_nw [0:3];	/* words to store */
	reg st_act, st_act_wd, st_act_wd_lo, st_act_wd_hi;
	reg [127:0] st_act_w_b;
	reg [3:0] st_act_w_hi;
	reg [15:0] st_act_wl;
	reg [4:0] st_act_xa_b;
	reg [4:0] st_act_xp_b;
	reg [1:0] st_slot;
	reg [1:0] st_slot_b [0:16];
	reg [WS:0] st_w;
	reg [WS:0] st_w_c [0:57];
	reg [WS:0] st_w_grp [0:15];
	reg [WS-1:0] st_w_l0 [0:15], st_w_l1 [0:15], st_w_l2 [0:15], st_w_l3 [0:15];
	reg [3:0] s_full_lo0, s_full_lo1, s_full_hi0, s_full_hi1;
	reg [3:0] s_full_b0, s_full_b1, s_full_b2, s_full_b3;
	reg [3:0] s_full_st_r [0:39];

	/* Write side: the gathered line. */
	reg [LINE_BYTES*8-1:0] wline;
	reg [WS:0] g_w, g_w_lo0_r, g_w_lo1_r, g_w_hi0_r, g_w_hi1_r, g_w_ms_src_r;	/* next word to read */
	reg g_cap;	/* x_rdata holds word to capture into wline */
`ifdef SYNTH_ASIC
	reg g_cap_d1, g_cap_d1_b;
	reg [WPL-1:0] g_cap_d1_lo, g_cap_d1_hi;
`endif
	reg [WPL-1:0] g_cap_lo, g_cap_hi;

	reg [8:0] ld_start_r;
	reg ld_imem_r;
	reg [31:0] ld_addr_r, ld_words_r;

	reg [WS:0] st_nw_m1_r;
	reg [WS:0] st_nw_m1_c [0:57];
	reg [21:0] j_rem_eq_wpl_b;
	reg [16:0] j_rem_ge_wpl_b;
	reg [7:0] wr_out_lt_ff_r;
	wire busy = !is_idle_r;
	wire sb_is_go     = (sb_idx == W_GO);
	wire sb_wdata_nz  = (sb_wdata[15:0] != 16'd0);
	wire go = sb_we && sb_is_go && is_idle_r && !ld_pend && sb_wdata_nz;
	wire [21:0] go_b;
	genvar g_gob;
	generate
		for (g_gob = 0; g_gob < 22; g_gob = g_gob + 1) begin : g_go_rep
			assign go_b[g_gob] = sb_we && sb_is_go && is_idle_j[g_gob] && !ld_pend_j[g_gob] && sb_wdata_nz;
		end
	endgenerate

	/* Flat 1-hot slot selection (replaces k=3..0 priority loops). */
	wire free0 = !s_busy[0];
	wire free1 = s_busy[0] && !s_busy[1];
	wire free2 = s_busy[0] && s_busy[1] && !s_busy[2];
	wire free3 = s_busy[0] && s_busy[1] && s_busy[2] && !s_busy[3];
	wire have_free = !(&s_busy);
	wire [1:0] free_s = free0 ? 2'd0 : (free1 ? 2'd1 : (free2 ? 2'd2 : 2'd3));
	wire [1:0] free_s_b [0:10];
	genvar g_fs;
	generate
		for (g_fs = 0; g_fs < 11; g_fs = g_fs + 1) begin : g_free_rep
			wire f0_k = !rd_s_busy_b[22 + g_fs][0];
			wire f1_k = rd_s_busy_b[22 + g_fs][0] && !rd_s_busy_b[22 + g_fs][1];
			wire f2_k = rd_s_busy_b[22 + g_fs][0] && rd_s_busy_b[22 + g_fs][1] && !rd_s_busy_b[22 + g_fs][2];
			assign free_s_b[g_fs] = f0_k ? 2'd0 : (f1_k ? 2'd1 : (f2_k ? 2'd2 : 2'd3));
		end
	endgenerate

	wire full0_lo0 = s_full_lo0[0];
	wire full1_lo0 = !s_full_lo0[0] && s_full_lo0[1];
	wire full2_lo0 = !s_full_lo0[0] && !s_full_lo0[1] && s_full_lo0[2];
	wire full3_lo0 = !s_full_lo0[0] && !s_full_lo0[1] && !s_full_lo0[2] && s_full_lo0[3];
	wire full0_lo1 = s_full_lo1[0];
	wire full1_lo1 = !s_full_lo1[0] && s_full_lo1[1];
	wire full2_lo1 = !s_full_lo1[0] && !s_full_lo1[1] && s_full_lo1[2];
	wire full3_lo1 = !s_full_lo1[0] && !s_full_lo1[1] && !s_full_lo1[2] && s_full_lo1[3];
	wire full0_hi0 = s_full_hi0[0];
	wire full1_hi0 = !s_full_hi0[0] && s_full_hi0[1];
	wire full2_hi0 = !s_full_hi0[0] && !s_full_hi0[1] && s_full_hi0[2];
	wire full3_hi0 = !s_full_hi0[0] && !s_full_hi0[1] && !s_full_hi0[2] && s_full_hi0[3];
	wire full0_hi1 = s_full_hi1[0];
	wire full1_hi1 = !s_full_hi1[0] && s_full_hi1[1];
	wire full2_hi1 = !s_full_hi1[0] && !s_full_hi1[1] && s_full_hi1[2];
	wire full3_hi1 = !s_full_hi1[0] && !s_full_hi1[1] && !s_full_hi1[2] && s_full_hi1[3];
	wire full0 = s_full[0];
	wire full1 = !s_full[0] && s_full[1];
	wire full2 = !s_full[0] && !s_full[1] && s_full[2];
	wire full3 = !s_full[0] && !s_full[1] && !s_full[2] && s_full[3];
	wire full0_nw0 = s_full_b0[0];
	wire full1_nw0 = !s_full_b0[0] && s_full_b0[1];
	wire full2_nw0 = !s_full_b0[0] && !s_full_b0[1] && s_full_b0[2];
	wire full3_nw0 = !s_full_b0[0] && !s_full_b0[1] && !s_full_b0[2] && s_full_b0[3];
	wire full0_nw1 = s_full_b1[0];
	wire full1_nw1 = !s_full_b1[0] && s_full_b1[1];
	wire full2_nw1 = !s_full_b1[0] && !s_full_b1[1] && s_full_b1[2];
	wire full3_nw1 = !s_full_b1[0] && !s_full_b1[1] && !s_full_b1[2] && s_full_b1[3];
	wire full0_nw2 = s_full_b2[0];
	wire full1_nw2 = !s_full_b2[0] && s_full_b2[1];
	wire full2_nw2 = !s_full_b2[0] && !s_full_b2[1] && s_full_b2[2];
	wire full3_nw2 = !s_full_b2[0] && !s_full_b2[1] && !s_full_b2[2] && s_full_b2[3];
	wire full0_nw3 = s_full_b3[0];
	wire full1_nw3 = !s_full_b3[0] && s_full_b3[1];
	wire full2_nw3 = !s_full_b3[0] && !s_full_b3[1] && s_full_b3[2];
	wire full3_nw3 = !s_full_b3[0] && !s_full_b3[1] && !s_full_b3[2] && s_full_b3[3];
	wire have_full    = |s_full;
	wire have_full_b0 = |s_full_b0;
	wire have_full_b1 = |s_full_b1;
	wire have_full_b2 = |s_full_b2;
	wire have_full_b3 = |s_full_b3;
	wire [1:0] full_s    = full0     ? 2'd0 : (full1     ? 2'd1 : (full2     ? 2'd2 : 2'd3));
	wire [1:0] full_s_b0 = full0_nw0 ? 2'd0 : (full1_nw0 ? 2'd1 : (full2_nw0 ? 2'd2 : 2'd3));
	wire [1:0] full_s_b1 = full0_nw1 ? 2'd0 : (full1_nw1 ? 2'd1 : (full2_nw1 ? 2'd2 : 2'd3));
	wire [1:0] full_s_b2 = full0_nw2 ? 2'd0 : (full1_nw2 ? 2'd1 : (full2_nw2 ? 2'd2 : 2'd3));
	wire [1:0] full_s_b3 = full0_nw3 ? 2'd0 : (full1_nw3 ? 2'd1 : (full2_nw3 ? 2'd2 : 2'd3));
	wire [31:0] s_dst_full = {
		({8{full0_hi1}} & s_dst[0][31:24]) | ({8{full1_hi1}} & s_dst[1][31:24]) |
		({8{full2_hi1}} & s_dst[2][31:24]) | ({8{full3_hi1}} & s_dst[3][31:24]),
		({8{full0_hi0}} & s_dst[0][23:16]) | ({8{full1_hi0}} & s_dst[1][23:16]) |
		({8{full2_hi0}} & s_dst[2][23:16]) | ({8{full3_hi0}} & s_dst[3][23:16]),
		({8{full0_lo1}} & s_dst[0][15:8])  | ({8{full1_lo1}} & s_dst[1][15:8])  |
		({8{full2_lo1}} & s_dst[2][15:8])  | ({8{full3_lo1}} & s_dst[3][15:8]),
		({8{full0_lo0}} & s_dst[0][7:0])   | ({8{full1_lo0}} & s_dst[1][7:0])   |
		({8{full2_lo0}} & s_dst[2][7:0])   | ({8{full3_lo0}} & s_dst[3][7:0])
	};
	integer k;

	reg j_rem_nz_r, j_rem_ge_wpl_r;
	wire [WS:0] words_now = j_rem_ge_wpl_r ? WPL[WS:0] : j_rem[WS:0];
	wire rd_issue = is_read_r && !req_valid && j_rem_nz_r && have_free && !err;
	wire rd_rsp = rsp_valid && !rsp_write;
	wire wr_rsp = rsp_valid && rsp_write;

	/* Memory port: dedicated x_port_addr_r avoids muxing x_we onto WR_ADDR (Check 4 = 0). */
	wire st_we = st_act;
	wire [9:0] g_en_b = {
		is_gather_xa_b & ~g_w_ms_w_b[14],
		is_gather_w_r  & ~g_w_ms_w_b[13],
		is_gather_r    & ~g_w_ms_w_b[7],
		is_gather_r    & ~g_w_ms_w_b[6],
		is_gather_w_r  & ~g_w_ms_w_b[5],
		is_gather_w_r  & ~g_w_ms_w_b[4],
		is_gather_xa_b & ~g_w_ms_w_b[3],
		is_gather_xa_b & ~g_w_ms_w_b[2],
		is_gather_xp_b & ~g_w_ms_w_b[1],
		is_gather_xp_b & ~g_w_ms_w_b[0]
	};
	wire g_en = g_en_b[0];
	wire [31:0] st_word;

	reg [31:0] st_wr_wdata_r;
	reg st_wr_v_r;
	reg [31:0] x_port_addr_r;

	reg [1:0] is_read_j;
	reg [2:0] rd_is_read_b;
	reg [30:0] req_valid_j, j_rem_nz_j, is_write_j;
	reg [3:0] s_busy_err_r;
	reg err_err_r;
	reg [7:0] err_b;
	reg err_clr_q0, err_clr_q1;
	reg [20:0] err_clr_b;
	reg [3:0] s_busy_j [0:30];
	reg [30:0] is_idle_j, ld_pend_j;
	reg [38:0] rd_req_v_b, rd_jrem_nz_b;
	reg [3:0] rd_s_busy_b [0:38];
	reg is_gather_w_r;
	reg [3:0] is_gather_wr_b;
	reg [12:0] g_cap_w_b, g_cap_d1_w_b;
	reg [15:0] g_w_ms_w_b;
	reg is_gather_xa_b;
	reg is_gather_xp_b;
	reg [4:0] g_w_ms_xa_b;
	reg [4:0] g_w_ms_xp_b;
	reg [3:0] is_write_xa_b, is_write_xp_b;
	reg [3:0] is_idle_xa_b, is_idle_xp_b;
	reg [3:0] ld_pend_xa_b, ld_pend_xp_b;
	reg [3:0] s_full_xa_b [0:3];

	assign x_en = st_wr_v_r || g_en;
	assign x_we = st_wr_v_r;
	assign x_imem = j_imem;
	/*
	 * Fast 8x4b carry-select arithmetic for 32-bit x_addr_r, j_mem, j_rem, and j_line.
	 */
	reg [31:0] x_addr_r;
	wire [31:0] x_addr_inc, j_mem_n, j_rem_n;
	wire [WS:0] st_w_n, g_w_n;
	wire [LW-1:0] j_line_n;
	wire [7:0] wr_out_n;
	wire [7:0] ar_co;
	wire wr_inc = req_valid && req_ready && req_write && !wr_rsp;
	wire wr_dec = !(req_valid && req_ready && req_write) && wr_rsp && wr_out != 8'd0;

	/* Pure-Boolean 32-bit Kogge-Stone adder (alternating AOI/OAI, <= 8 cmos3, zero + operators). */
	function [32:0] fn_ks_add32;
		input [31:0] a_in;
		input [31:0] b_in;
		input ci_in;
		reg [31:0] g0, p0, g1_n, p1_n, g2, p2, g3_n, p3_n, g4, p4, g5_n, sum_w;
		begin
			p0 = a_in ^ b_in;
			g0 = a_in & b_in;
			g0[0] = g0[0] | (p0[0] & ci_in);
			g1_n = ~(g0 | (p0 & {g0[30:0], 1'b0}));
			p1_n = ~(p0 & {p0[30:0], 1'b0});
			g2   = ~(g1_n & (p1_n | {g1_n[29:0], 2'b11}));
			p2   = ~(p1_n | {p1_n[29:0], 2'b11});
			g3_n = ~(g2 | (p2 & {g2[27:0], 4'h0}));
			p3_n = ~(p2 & {p2[27:0], 4'h0});
			g4   = ~(g3_n & (p3_n | {g3_n[23:0], 8'hFF}));
			p4   = ~(p3_n | {p3_n[23:0], 8'hFF});
			g5_n = ~(g4 | (p4 & {g4[15:0], 16'h0000}));
			sum_w = p0 ^ {~g5_n[30:0], ci_in};
			fn_ks_add32 = {~g5_n[31], sum_w};
		end
	endfunction

	/* Pure-Boolean 48-bit alternating NAND/NOR +1 incrementer (supports LW <= 48, zero + operators). */
	function [47:0] fn_inc48;
		input [47:0] x;
		reg [47:0] s1_n, s2, s3_n, s4, s5_n, s6;
		begin
			s1_n = ~(x    & {x[46:0],     1'b1});
			s2   = ~(s1_n | {s1_n[45:0],  2'b00});
			s3_n = ~(s2   & {s2[43:0],    4'hF});
			s4   = ~(s3_n | {s3_n[39:0],  8'h00});
			s5_n = ~(s4   & {s4[31:0],   16'hFFFF});
			s6   = ~(s5_n | {s5_n[15:0], 32'h0000_0000});
			fn_inc48 = x ^ {s6[46:0], 1'b1};
		end
	endfunction

	/* Pure-Boolean 32-bit alternating NAND/NOR +1 incrementer (<= 6 cmos3, zero + operators). */
	function [31:0] fn_inc32;
		input [31:0] x;
		reg [31:0] s1_n, s2, s3_n, s4, s5_n;
		begin
			s1_n = ~(x    & {x[30:0],     1'b1});
			s2   = ~(s1_n | {s1_n[29:0],  2'b00});
			s3_n = ~(s2   & {s2[27:0],    4'hF});
			s4   = ~(s3_n | {s3_n[23:0],  8'h00});
			s5_n = ~(s4   & {s4[15:0],   16'hFFFF});
			fn_inc32 = x ^ {~s5_n[30:0], 1'b1};
		end
	endfunction

	/* x_addr_r + 4: low 2 bits unchanged, upper 30 bits + 1. */
	wire [31:0] xa_hi_pad = fn_inc32({2'd0, x_addr_r[31:2]});
	assign ar_co[0]   = 1'b0;
	assign x_addr_inc = {xa_hi_pad[29:0], x_addr_r[1:0]};

	am_add #(.W(WS + 1)) st_w_add (
		.a(st_w), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(st_w_n), .co(ar_co[1])
	);
	wire [WS:0] st_w_grp_n [0:15];
	wire [15:0] st_w_grp_co;
	genvar gw_i;
	generate
		for (gw_i = 0; gw_i < 16; gw_i = gw_i + 1) begin : g_stw_grp
			am_add #(.W(WS + 1)) u_stw_g (
				.a(st_w_grp[gw_i]), .b({(WS + 1){1'b0}}), .ci(1'b1),
				.s(st_w_grp_n[gw_i]), .co(st_w_grp_co[gw_i])
			);
		end
	endgenerate
	wire [WS:0] g_w_n_ms, g_w_n_ms_w, g_w_n_1;
	wire [2:0] g_w_co_extra;
	am_add #(.W(WS + 1)) g_w_add (
		.a(g_w), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(g_w_n), .co(ar_co[2])
	);
	am_add #(.W(WS + 1)) g_w_add_ms (
		.a(g_w_ms_src_r), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(g_w_n_ms), .co(g_w_co_extra[0])
	);
	am_add #(.W(WS + 1)) g_w_add_ms_w (
		.a(g_w_hi1_r), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(g_w_n_ms_w), .co(g_w_co_extra[2])
	);
	am_add #(.W(WS + 1)) g_w_add_1 (
		.a(g_w_hi0_r), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(g_w_n_1), .co(g_w_co_extra[1])
	);
	reg [WS:0] s_nw_m1 [0:3];
	wire [WS:0] s_nw_m1_full_0 = ({(WS+1){full0_nw0}} & s_nw_m1[0]) | ({(WS+1){full1_nw0}} & s_nw_m1[1]) |
		({(WS+1){full2_nw0}} & s_nw_m1[2]) | ({(WS+1){full3_nw0}} & s_nw_m1[3]);
	wire [WS:0] s_nw_m1_full_1 = ({(WS+1){full0_nw1}} & s_nw_m1[0]) | ({(WS+1){full1_nw1}} & s_nw_m1[1]) |
		({(WS+1){full2_nw1}} & s_nw_m1[2]) | ({(WS+1){full3_nw1}} & s_nw_m1[3]);
	wire [WS:0] s_nw_m1_full_2 = ({(WS+1){full0_nw2}} & s_nw_m1[0]) | ({(WS+1){full1_nw2}} & s_nw_m1[1]) |
		({(WS+1){full2_nw2}} & s_nw_m1[2]) | ({(WS+1){full3_nw2}} & s_nw_m1[3]);
	wire [WS:0] s_nw_m1_full_3 = ({(WS+1){full0_nw3}} & s_nw_m1[0]) | ({(WS+1){full1_nw3}} & s_nw_m1[1]) |
		({(WS+1){full2_nw3}} & s_nw_m1[2]) | ({(WS+1){full3_nw3}} & s_nw_m1[3]);
	wire [WS:0] words_now_m1;
	wire unused_wnm1_bo;
	am_sub #(.W(WS + 1)) u_wnm1 (.a(words_now), .b({{WS{1'b0}}, 1'b1}), .bi(1'b0), .d(words_now_m1), .bo(unused_wnm1_bo));

	/* j_line + 1 (<= 6 cmos3, supports LW > 32). */
	reg [47:0] jl_ext;
	always @(*) begin
		jl_ext = 48'd0;
		jl_ext[LW-1:0] = j_line;
	end
	wire [47:0] jl_res = fn_inc48(jl_ext);
	assign ar_co[3] = 1'b0;
	assign j_line_n = jl_res[LW-1:0];

	/* j_mem + LINE_BYTES (LINE_SHIFT bits unchanged, upper bits + 1, <= 6 cmos3). */
	wire [31:0] jm_pad = fn_inc32({{LINE_SHIFT{1'b0}}, j_mem[31:LINE_SHIFT]});
	assign ar_co[4] = 1'b0;
	assign j_mem_n  = {jm_pad[31-LINE_SHIFT:0], j_mem[LINE_SHIFT-1:0]};

	/* j_rem - WPL: alternating NAND/NOR decrementer (<= 6 cmos3). */
	function [31-WS:0] fn_dec_hi;
		input [31-WS:0] x;
		reg [31-WS:0] z, s1_n, s2, s3_n, s4, s5_n;
		begin
			z    = ~x;
			s1_n = ~(z    & {z[30-WS:0],     1'b1});
			s2   = ~(s1_n | {s1_n[29-WS:0],  2'b00});
			s3_n = ~(s2   & {s2[27-WS:0],    4'hF});
			s4   = ~(s3_n | {s3_n[23-WS:0],  8'h00});
			s5_n = ~(s4   & {s4[15-WS:0],   16'hFFFF});
			fn_dec_hi = x ^ {~s5_n[30-WS:0], 1'b1};
		end
	endfunction
	wire [31:0] wpl_w = WPL;
	wire [31:0] two_wpl_w = {wpl_w[30:0], 1'b0};
	assign ar_co[5] = 1'b0;
	wire [31:0] j_rem_m_wpl = {fn_dec_hi(j_rem[31:WS]), j_rem[WS-1:0]};
	wire j_rem_m_wpl_ge_wpl = |j_rem[31:WS + 1];
	wire j_rem_n_ge_wpl = j_rem_ge_wpl_r && j_rem_m_wpl_ge_wpl;
	wire j_rem_n_eq_wpl = j_rem_ge_wpl_r && (j_rem == two_wpl_w);
	assign j_rem_n = {
		j_rem_ge_wpl_b[3] ? j_rem_m_wpl[31:24] : 8'd0,
		j_rem_ge_wpl_b[2] ? j_rem_m_wpl[23:16] : 8'd0,
		j_rem_ge_wpl_b[1] ? j_rem_m_wpl[15:8]  : 8'd0,
		j_rem_ge_wpl_b[0] ? j_rem_m_wpl[7:0]   : 8'd0
	};

	wire [7:0] wr_out_p1, wr_out_m1;
	am_add #(.W(8)) wr_out_add_p1 (.a(wr_out), .b(8'd0), .ci(1'b1), .s(wr_out_p1), .co(ar_co[6]));
	am_add #(.W(8)) wr_out_add_m1 (.a(wr_out), .b(8'hFF), .ci(1'b0), .s(wr_out_m1), .co(ar_co[7]));
	assign wr_out_n = wr_inc ? wr_out_p1 : wr_out_m1;

	assign x_addr = x_port_addr_r;
	assign x_wdata = st_wr_wdata_r;

	assign req_be = {LINE_BYTES{1'b1}};
	assign req_wdata = wline;
	assign wait_amb = s_busy != 4'd0 || wr_out != 8'd0 || req_valid;

`ifdef SYNTH_ASIC
	wire [5:0] sb_idx_amb_lo = (HAS_SB_REP != 0) ? sb_idx_rep[5:0]   : sb_idx;
	wire [5:0] sb_idx_amb_hi = (HAS_SB_REP != 0) ? sb_idx_rep[11:6]  : sb_idx;
	wire [5:0] sb_idx_mem_lo = (HAS_SB_REP != 0) ? sb_idx_rep[17:12] : sb_idx;
	wire [5:0] sb_idx_mem_hi = (HAS_SB_REP != 0) ? sb_idx_rep[23:18] : sb_idx;
	wire [5:0] sb_idx_rd_lo  = (HAS_SB_REP != 0) ? sb_idx_rep[29:24] : sb_idx;
	wire [5:0] sb_idx_rd_hi  = (HAS_SB_REP != 0) ? sb_idx_rep[35:30] : sb_idx;
`else
	wire [5:0] sb_idx_amb_lo = sb_idx;
	wire [5:0] sb_idx_amb_hi = sb_idx;
	wire [5:0] sb_idx_mem_lo = sb_idx;
	wire [5:0] sb_idx_mem_hi = sb_idx;
	wire [5:0] sb_idx_rd_lo  = sb_idx;
	wire [5:0] sb_idx_rd_hi  = sb_idx;
	wire unused_sb_idx_rep = &{1'b0, sb_idx_rep};
`endif
	wire dma_hit_lo = sb_re && (sb_idx_rd_lo[5:2] == 4'b0100);
	wire dma_hit_hi = sb_re && (sb_idx_rd_hi[5:2] == 4'b0100);
	reg [15:0] sb_rdata_raw_lo, sb_rdata_raw_hi;
	always @(*) begin
		case (sb_idx_rd_lo[1:0])
		2'd0: sb_rdata_raw_lo = dma_amb[15:0];
		2'd1: sb_rdata_raw_lo = dma_mem[15:0];
		2'd3: sb_rdata_raw_lo = {wr_out, 6'd0, err, busy};
		default: sb_rdata_raw_lo = 16'd0;
		endcase
		case (sb_idx_rd_hi[1:0])
		2'd0: sb_rdata_raw_hi = dma_amb[31:16];
		2'd1: sb_rdata_raw_hi = dma_mem[31:16];
		default: sb_rdata_raw_hi = 16'd0;
		endcase
		sb_rdata = {{16{dma_hit_hi}} & sb_rdata_raw_hi, {16{dma_hit_lo}} & sb_rdata_raw_lo};
	end

	/* Discrete 4-slot line buffers + 16x2b replicated selectors & registered 16b write enables. */
	localparam integer NSL = LINE_BYTES / 2;
	reg [LINE_BYTES*8-1:0] lbuf0, lbuf1, lbuf2, lbuf3;
	wire [31:0] lw0, lw1, lw2, lw3;
	genvar gb2;
	generate
		for (gb2 = 0; gb2 < 16; gb2 = gb2 + 1) begin : g_lbuf_mux
			assign lw0[gb2*2 +: 2] = lbuf0[{st_w_l0[gb2], 5'd0} + gb2*2 +: 2];
			assign lw1[gb2*2 +: 2] = lbuf1[{st_w_l1[gb2], 5'd0} + gb2*2 +: 2];
			assign lw2[gb2*2 +: 2] = lbuf2[{st_w_l2[gb2], 5'd0} + gb2*2 +: 2];
			assign lw3[gb2*2 +: 2] = lbuf3[{st_w_l3[gb2], 5'd0} + gb2*2 +: 2];
			assign st_word[gb2*2 +: 2] =
				(st_slot_b[gb2 >> 2] == 2'd0) ? lw0[gb2*2 +: 2] :
				(st_slot_b[gb2 >> 2] == 2'd1) ? lw1[gb2*2 +: 2] :
				(st_slot_b[gb2 >> 2] == 2'd2) ? lw2[gb2*2 +: 2] : lw3[gb2*2 +: 2];
		end
	endgenerate

	reg [3:0] rd_slot_v_lo, rd_slot_v_hi, rd_slot_v_fs, rd_slot_v_st0, rd_slot_v_st1, rd_slot_v_st2, rd_slot_v_st3, rd_slot_v_st4, rd_slot_v_st5, rd_slot_v_st6, rd_slot_v_st7;
	reg [3:0] s_full_d1_r, s_full_d1_st0, s_full_d1_st1, s_full_d1_st2, s_full_d1_st3, s_full_d1_st4, s_full_d1_st5, s_full_d1_st6, s_full_d1_st7;
	reg [LINE_BYTES*8-1:0] rd_data_r, rd_data_d1_r;
	reg [NSL-1:0] lbuf0_we_r, lbuf1_we_r, lbuf2_we_r, lbuf3_we_r;

	wire [2:0] rd_rsp_ok_b;
	genvar g_rro;
	generate
		for (g_rro = 0; g_rro < 3; g_rro = g_rro + 1) begin : g_rro_rep
			assign rd_rsp_ok_b[g_rro] = rd_rsp && rd_s_busy_b[18 + g_rro][rsp_tag[1:0]] && !(rsp_error || err_b[g_rro]);
		end
	endgenerate
	integer si;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rd_slot_v_lo <= 4'd0;
			rd_slot_v_hi <= 4'd0;
			rd_slot_v_fs <= 4'd0;
			rd_slot_v_st0 <= 4'd0; rd_slot_v_st1 <= 4'd0;
			rd_slot_v_st2 <= 4'd0; rd_slot_v_st3 <= 4'd0;
			rd_slot_v_st4 <= 4'd0; rd_slot_v_st5 <= 4'd0;
			rd_slot_v_st6 <= 4'd0; rd_slot_v_st7 <= 4'd0;
			s_full_d1_r  <= 4'd0;
			s_full_d1_st0 <= 4'd0; s_full_d1_st1 <= 4'd0;
			s_full_d1_st2 <= 4'd0; s_full_d1_st3 <= 4'd0;
			s_full_d1_st4 <= 4'd0; s_full_d1_st5 <= 4'd0;
			s_full_d1_st6 <= 4'd0; s_full_d1_st7 <= 4'd0;
			lbuf0_we_r   <= {NSL{1'b0}};
			lbuf1_we_r   <= {NSL{1'b0}};
			lbuf2_we_r   <= {NSL{1'b0}};
			lbuf3_we_r   <= {NSL{1'b0}};
		end else begin
			for (si = 0; si < 4; si = si + 1) begin
				rd_slot_v_lo[si]  <= rd_rsp_ok_b[0] && (rsp_tag[1:0] == si[1:0]);
				rd_slot_v_hi[si]  <= rd_rsp_ok_b[0] && (rsp_tag[1:0] == si[1:0]);
				rd_slot_v_fs[si]  <= rd_rsp_ok_b[0] && (rsp_tag[1:0] == si[1:0]);
				rd_slot_v_st0[si] <= rd_rsp_ok_b[0] && (rsp_tag[1:0] == si[1:0]);
				rd_slot_v_st1[si] <= rd_rsp_ok_b[1] && (rsp_tag[1:0] == si[1:0]);
				rd_slot_v_st2[si] <= rd_rsp_ok_b[1] && (rsp_tag[1:0] == si[1:0]);
				rd_slot_v_st3[si] <= rd_rsp_ok_b[1] && (rsp_tag[1:0] == si[1:0]);
				rd_slot_v_st4[si] <= rd_rsp_ok_b[2] && (rsp_tag[1:0] == si[1:0]);
				rd_slot_v_st5[si] <= rd_rsp_ok_b[2] && (rsp_tag[1:0] == si[1:0]);
				rd_slot_v_st6[si] <= rd_rsp_ok_b[2] && (rsp_tag[1:0] == si[1:0]);
				rd_slot_v_st7[si] <= rd_rsp_ok_b[2] && (rsp_tag[1:0] == si[1:0]);
				s_full_d1_r[si]   <= rd_slot_v_fs[si];
				s_full_d1_st0[si] <= rd_slot_v_st0[si];
				s_full_d1_st1[si] <= rd_slot_v_st1[si];
				s_full_d1_st2[si] <= rd_slot_v_st2[si];
				s_full_d1_st3[si] <= rd_slot_v_st3[si];
				s_full_d1_st4[si] <= rd_slot_v_st4[si];
				s_full_d1_st5[si] <= rd_slot_v_st5[si];
				s_full_d1_st6[si] <= rd_slot_v_st6[si];
				s_full_d1_st7[si] <= rd_slot_v_st7[si];
			end
			for (si = 0; si < NSL; si = si + 1) begin
				lbuf0_we_r[si] <= (si < 16) ? rd_slot_v_lo[0] : rd_slot_v_hi[0];
				lbuf1_we_r[si] <= (si < 16) ? rd_slot_v_lo[1] : rd_slot_v_hi[1];
				lbuf2_we_r[si] <= (si < 16) ? rd_slot_v_lo[2] : rd_slot_v_hi[2];
				lbuf3_we_r[si] <= (si < 16) ? rd_slot_v_lo[3] : rd_slot_v_hi[3];
			end
		end
	end

	always @(posedge clk) begin
		rd_data_r    <= rsp_rdata;
		rd_data_d1_r <= rd_data_r;
		for (k = 0; k < NSL; k = k + 1) begin
			if (lbuf0_we_r[k]) lbuf0[k*16 +: 16] <= rd_data_d1_r[k*16 +: 16];
			if (lbuf1_we_r[k]) lbuf1[k*16 +: 16] <= rd_data_d1_r[k*16 +: 16];
			if (lbuf2_we_r[k]) lbuf2[k*16 +: 16] <= rd_data_d1_r[k*16 +: 16];
			if (lbuf3_we_r[k]) lbuf3[k*16 +: 16] <= rd_data_d1_r[k*16 +: 16];
		end
		/* Each 16b half of each wline word has its own registered enable FF (ff_fo = 16, gate_fo = 0). */
		for (k = 0; k < WPL; k = k + 1) begin
			if (g_cap_lo[k]) wline[k*32 +: 16]      <= x_rdata[15:0];
			if (g_cap_hi[k]) wline[k*32 + 16 +: 16] <= x_rdata[31:16];
		end
	end

	wire [63:0] dma_amb_ext = {dma_amb_hi, dma_amb};
	wire [63:0] ld_paddr_ext = {32'd0, ld_paddr};

	wire [4:0] xa_inc_en_b = st_act_xa_b | ({5{is_gather_xa_b}} & ~g_w_ms_xa_b);
	wire [4:0] xp_inc_en_b = st_act_xp_b | ({5{is_gather_xp_b}} & ~g_w_ms_xp_b);
	wire [36:0] j_step_en_s;
	wire [39:0] have_full_st;
	wire [65:0] st_fin_b;
	wire [50:0] rd_issue_b;
	wire [9:0] wr_issue_b;
	genvar gj;
	generate
		for (gj = 0; gj < 37; gj = gj + 1) begin : g_jstep
			localparam integer JS_IDX = (gj >= 31) ? (gj - 7) : gj;
			wire rdi_s = is_read_j[JS_IDX & 1] && !req_valid_j[JS_IDX] && j_rem_nz_j[JS_IDX] && !(&s_busy_j[JS_IDX]) && !err_b[4 + (JS_IDX >> 3)];
			wire wrs_s = is_write_j[JS_IDX] && req_ready;
			assign j_step_en_s[gj] = rdi_s || wrs_s;
		end
		for (gj = 0; gj < 40; gj = gj + 1) begin : g_hfst
			assign have_full_st[gj] = |s_full_st_r[gj];
		end
		for (gj = 0; gj < 66; gj = gj + 1) begin : g_stfin
			localparam integer FIN_IDX = (gj >= 58) ? (gj - 58) : (gj >= 52) ? (gj - 40) : gj;
			assign st_fin_b[gj] = (st_w_c[FIN_IDX] == st_nw_m1_c[FIN_IDX]);
		end
		for (gj = 0; gj < 51; gj = gj + 1) begin : g_rdis
			localparam integer RDB_IDX = (gj >= 47) ? (gj - 19) : (gj >= 39) ? (gj - 39) : gj;
			assign rd_issue_b[gj] = rd_is_read_b[RDB_IDX / 13] && !rd_req_v_b[RDB_IDX] && rd_jrem_nz_b[RDB_IDX] && !(&rd_s_busy_b[RDB_IDX]) && !err_b[1 + (RDB_IDX / 10)];
		end
		for (gj = 0; gj < 10; gj = gj + 1) begin : g_wris
			assign wr_issue_b[gj] = is_gather_wr_b[gj & 3] && !err_b[7] && !g_cap_w_b[gj & 3] && !g_cap_d1_w_b[gj & 3] && g_w_ms_w_b[8 + (gj & 3)] && wr_out_lt_ff_r[gj & 3];
		end
	endgenerate
	wire wr_step_en  = is_write_r && req_ready;
	wire go_idle_ld  = is_idle_r && ld_pend;
	wire go_idle_req = go;
	wire [3:0] free_lo0 = {rd_s_busy_b[4][0] && rd_s_busy_b[4][1] && rd_s_busy_b[4][2] && !rd_s_busy_b[4][3], rd_s_busy_b[4][0] && rd_s_busy_b[4][1] && !rd_s_busy_b[4][2], rd_s_busy_b[4][0] && !rd_s_busy_b[4][1], !rd_s_busy_b[4][0]};
	wire [3:0] free_lo1 = {rd_s_busy_b[5][0] && rd_s_busy_b[5][1] && rd_s_busy_b[5][2] && !rd_s_busy_b[5][3], rd_s_busy_b[5][0] && rd_s_busy_b[5][1] && !rd_s_busy_b[5][2], rd_s_busy_b[5][0] && !rd_s_busy_b[5][1], !rd_s_busy_b[5][0]};
	wire [3:0] free_hi0 = {rd_s_busy_b[6][0] && rd_s_busy_b[6][1] && rd_s_busy_b[6][2] && !rd_s_busy_b[6][3], rd_s_busy_b[6][0] && rd_s_busy_b[6][1] && !rd_s_busy_b[6][2], rd_s_busy_b[6][0] && !rd_s_busy_b[6][1], !rd_s_busy_b[6][0]};
	wire [3:0] free_hi1 = {rd_s_busy_b[7][0] && rd_s_busy_b[7][1] && rd_s_busy_b[7][2] && !rd_s_busy_b[7][3], rd_s_busy_b[7][0] && rd_s_busy_b[7][1] && !rd_s_busy_b[7][2], rd_s_busy_b[7][0] && !rd_s_busy_b[7][1], !rd_s_busy_b[7][0]};

	wire [7:0] j_mem_init_lo = {dma_mem[7:LINE_SHIFT], {LINE_SHIFT{1'b0}}};
	wire [19:0] go_words_w = ({4'd0, sb_wdata[15:0]} << WS);
	integer rpi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			is_idle_r <= 1'b1;
			is_read_r <= 1'b0;
			is_gather_r <= 1'b0;
			is_write_r <= 1'b0;
			dma_amb <= 32'd0;
			dma_amb_hi <= 32'd0;
			dma_mem <= 32'd0;
			err <= 1'b0;
			err_err_r <= 1'b0;
			wr_out <= 8'd0;
			ld_pend <= 1'b0;
			ld_start_r <= 9'd0;
			ld_imem_r <= 1'b0;
			ld_addr_r <= 32'd0;
			ld_words_r <= 32'd0;
			ld_job <= 1'b0;
			ld_done <= 1'b0;
			ld_error <= 1'b0;
			ld_pimem <= 1'b0;
			ld_paddr <= 32'd0;
			ld_pwords <= 32'd0;
			req_valid <= 1'b0;
			req_write <= 1'b0;
			req_line <= {(ADDR_W-LINE_SHIFT){1'b0}};
			req_tag <= 8'd0;
			j_imem <= 1'b0;
			j_line <= {LW{1'b0}};
			j_mem <= 32'd0;
			j_rem <= 32'd0;
			j_rem_nz_r <= 1'b0;
			j_rem_ge_wpl_r <= 1'b0;
			j_rem_ge_wpl_b <= 17'd0;
			j_rem_eq_wpl_b <= 22'd0;
			wr_out_lt_ff_r <= 8'hFF;
			j_chk <= 1'b0;
			j_tbl <= 1'b0;
			j_slot <= 6'd0;
			j_nocache <= 1'b0;
			j_prot <= 1'b0;
			j_virt <= 1'b0;
			j_session <= 4'd0;
			s_busy <= 4'd0;
			s_busy_err_r <= 4'd0;
			s_full <= 4'd0;
			s_full_lo0 <= 4'd0; s_full_lo1 <= 4'd0;
			s_full_hi0 <= 4'd0; s_full_hi1 <= 4'd0;
			s_full_b0 <= 4'd0; s_full_b1 <= 4'd0; s_full_b2 <= 4'd0; s_full_b3 <= 4'd0;
			for (k = 0; k < 40; k = k + 1)
				s_full_st_r[k] <= 4'd0;
			for (k = 0; k < 58; k = k + 1) begin
				st_w_c[k] <= {(WS + 1){1'b0}};
				st_nw_m1_c[k] <= {(WS + 1){1'b0}};
			end
			for (k = 0; k < 4; k = k + 1) begin
				s_dst[k]  <= 32'd0;
				s_nw[k]   <= {(WS + 1){1'b0}};
				s_nw_m1[k] <= {(WS + 1){1'b0}};
			end
			for (k = 0; k < 17; k = k + 1)
				st_slot_b[k] <= 2'd0;
			for (k = 0; k < 16; k = k + 1)
				st_w_grp[k] <= {(WS + 1){1'b0}};
			st_act <= 1'b0;
			st_act_w_b <= 128'd0;
			st_act_w_hi <= 4'd0;
			st_act_wd <= 1'b0;
			st_act_wd_lo <= 1'b0;
			st_act_wd_hi <= 1'b0;
			st_act_wl <= 16'd0;
			st_act_xa_b <= 5'd0;
			st_act_xp_b <= 5'd0;
			st_slot <= 2'd0;
			st_w <= {(WS + 1){1'b0}};
			for (rpi = 0; rpi < 16; rpi = rpi + 1) begin
				st_w_l0[rpi] <= {WS{1'b0}};
				st_w_l1[rpi] <= {WS{1'b0}};
				st_w_l2[rpi] <= {WS{1'b0}};
				st_w_l3[rpi] <= {WS{1'b0}};
			end
			st_nw_m1_r <= {(WS + 1){1'b0}};
			st_wr_v_r <= 1'b0;
			st_wr_wdata_r <= 32'd0;
			x_port_addr_r <= 32'd0;
			x_addr_r <= 32'd0;
			g_w <= {(WS + 1){1'b0}};
			g_w_lo0_r <= {(WS + 1){1'b0}};
			g_w_lo1_r <= {(WS + 1){1'b0}};
			g_w_hi0_r <= {(WS + 1){1'b0}};
			g_w_hi1_r <= {(WS + 1){1'b0}};
			g_w_ms_src_r <= {(WS + 1){1'b0}};
			g_cap    <= 1'b0;
			g_cap_d1 <= 1'b0;
			g_w_cap  <= {(WS + 1){1'b0}};
`ifdef SYNTH_ASIC
			g_cap_d1 <= 1'b0;
			g_cap_d1_b <= 1'b0;
			g_cap_d1_lo <= {WPL{1'b0}};
			g_cap_d1_hi <= {WPL{1'b0}};
`endif
			g_cap_lo <= {WPL{1'b0}};
			g_cap_hi <= {WPL{1'b0}};
			is_read_j <= 2'd0;
			req_valid_j <= 31'd0;
			j_rem_nz_j <= 31'd0;
			err_b <= 8'd0;
			err_clr_q0 <= 1'b0;
			err_clr_q1 <= 1'b0;
			err_clr_b <= 21'd0;
			is_write_j <= 31'd0;
			is_idle_j <= 31'h7FFFFFFF;
			ld_pend_j <= 31'd0;
			for (rpi = 0; rpi < 31; rpi = rpi + 1)
				s_busy_j[rpi] <= 4'd0;
			rd_is_read_b <= 3'd0; rd_req_v_b <= 39'd0; rd_jrem_nz_b <= 39'd0;
			for (rpi = 0; rpi < 39; rpi = rpi + 1)
				rd_s_busy_b[rpi] <= 4'd0;
			is_gather_w_r <= 1'b0; is_gather_wr_b <= 4'd0; g_cap_w_b <= 13'd0; g_cap_d1_w_b <= 13'd0; g_w_ms_w_b <= 16'd0;
			is_gather_xa_b <= 1'b0; is_gather_xp_b <= 1'b0;
			g_w_ms_xa_b <= 5'd0; g_w_ms_xp_b <= 5'd0;
			is_write_xa_b <= 4'd0; is_write_xp_b <= 4'd0;
			is_idle_xa_b <= 4'hF; is_idle_xp_b <= 4'hF;
			ld_pend_xa_b <= 4'd0; ld_pend_xp_b <= 4'd0;
			for (rpi = 0; rpi < 4; rpi = rpi + 1)
				s_full_xa_b[rpi] <= 4'd0;
		end else begin
			ld_done <= 1'b0;
			st_wr_v_r <= st_act_wd;
			if (st_act_wd_lo)
				st_wr_wdata_r[15:0]  <= st_word[15:0];
			if (st_act_wd_hi)
				st_wr_wdata_r[31:16] <= st_word[31:16];
			if (sb_we && sb_idx_amb_lo == W_AMB)
				dma_amb[15:0] <= sb_wdata[15:0];
			if (sb_we && sb_idx_amb_hi == W_AMB)
				dma_amb[31:16] <= sb_wdata[31:16];
			if (sb_we && sb_idx_amb_lo == W_AMB_HI)
				dma_amb_hi[15:0] <= sb_wdata[15:0];
			if (sb_we && sb_idx_amb_hi == W_AMB_HI)
				dma_amb_hi[31:16] <= sb_wdata[31:16];
			if (sb_we && sb_idx_mem_lo == W_MEM)
				dma_mem[15:0] <= sb_wdata[15:0];
			if (sb_we && sb_idx_mem_hi == W_MEM)
				dma_mem[31:16] <= sb_wdata[31:16];
			ld_start_r <= {9{ld_start}};
			ld_imem_r  <= ld_imem;
			ld_addr_r  <= ld_addr;
			ld_words_r <= ld_words;
			if (ld_start_r[0]) begin
				ld_pend        <= 1'b1;
				ld_pend_j[5:0] <= 6'h3F;
				ld_pimem       <= ld_imem_r;
			end else if (go_idle_ld) begin
				ld_pend        <= 1'b0;
				ld_pend_j[5:0] <= 6'd0;
			end
			if (ld_start_r[6]) begin
				ld_pend_xa_b <= 4'hF;
				ld_pend_xp_b <= 4'hF;
			end else if (go_idle_ld) begin
				ld_pend_xa_b <= 4'd0;
				ld_pend_xp_b <= 4'd0;
			end
			if (ld_start_r[5])
				ld_pend_j[18:6] <= 13'h1FFF;
			else if (is_idle_j[1] && ld_pend_j[1])
				ld_pend_j[18:6] <= 13'd0;
			if (ld_start_r[7])
				ld_pend_j[22:19] <= 4'hF;
			else if (is_idle_j[19] && ld_pend_j[19])
				ld_pend_j[22:19] <= 4'd0;
			if (ld_start_r[8])
				ld_pend_j[30:23] <= 8'hFF;
			else if (is_idle_j[23] && ld_pend_j[23])
				ld_pend_j[30:23] <= 8'd0;
			if (ld_start_r[1]) ld_paddr[15:0]  <= ld_addr_r[15:0];
			if (ld_start_r[2]) ld_paddr[31:16] <= ld_addr_r[31:16];
			if (ld_start_r[3]) ld_pwords[15:0] <= ld_words_r[15:0];
			if (ld_start_r[4]) ld_pwords[31:16] <= ld_words_r[31:16];
			/* Write responses count down whenever they come. */
			if (wr_rsp && rsp_error) begin
				err       <= 1'b1;
				err_err_r <= 1'b1;
			end else if (go_b[0] || go_idle_ld) begin
				err       <= 1'b0;
				err_err_r <= 1'b0;
			end
			if (wr_rsp && rsp_error)
				err_b <= 8'hFF;
			else if (go_b[0] || go_idle_ld)
				err_b <= 8'd0;
			if (wr_inc || wr_dec) begin
				wr_out <= wr_out_n;
				wr_out_lt_ff_r <= {8{(wr_out_n != 8'hFF)}};
			end
			if (req_valid && req_ready)
				req_valid <= 1'b0;
			else if (rd_issue_b[0] || wr_issue_b[0])
				req_valid <= 1'b1;
			if (req_valid_j[0] && req_ready)
				req_valid_j[5:0] <= 6'd0;
			else if (rd_issue_b[0] || wr_issue_b[6])
				req_valid_j[5:0] <= 6'h3F;
			if (req_valid_j[6] && req_ready)
				req_valid_j[11:6] <= 6'd0;
			else if (rd_issue_b[47] || wr_issue_b[7])
				req_valid_j[11:6] <= 6'h3F;
			if (req_valid_j[12] && req_ready)
				req_valid_j[15:12] <= 4'd0;
			else if (rd_issue_b[8] || wr_issue_b[8])
				req_valid_j[15:12] <= 4'hF;
			if (req_valid_j[16] && req_ready)
				req_valid_j[22:16] <= 7'd0;
			else if (rd_issue_b[39] || wr_issue_b[9])
				req_valid_j[22:16] <= 7'h7F;
			if (req_valid_j[23] && req_ready)
				req_valid_j[30:23] <= 8'd0;
			else if (rd_issue_b[43] || wr_issue_b[4])
				req_valid_j[30:23] <= 8'hFF;
			if (rd_req_v_b[0] && req_ready)
				rd_req_v_b[12:0] <= 13'd0;
			else if (rd_issue_b[36] || wr_issue_b[9])
				rd_req_v_b[12:0] <= 13'h1FFF;
			if (rd_req_v_b[13] && req_ready)
				rd_req_v_b[25:13] <= 13'd0;
			else if (rd_issue_b[37] || wr_issue_b[1])
				rd_req_v_b[25:13] <= 13'h1FFF;
			if (rd_req_v_b[26] && req_ready)
				rd_req_v_b[38:26] <= 13'd0;
			else if (rd_issue_b[38] || wr_issue_b[2])
				rd_req_v_b[38:26] <= 13'h1FFF;
			/* Read side: responses and storing (2-cycle capture pipeline for s_full). */
			err_clr_q0 <= rd_rsp && s_busy[rsp_tag[1:0]] && (rsp_error || err);
			err_clr_q1 <= rd_rsp && s_busy[rsp_tag[1:0]] && (rsp_error || err);
			err_clr_b[8:0]   <= {9{err_clr_q0}};
			err_clr_b[20:9]  <= {12{err_clr_q1}};
			if (rd_rsp && s_busy[rsp_tag[1:0]] && (rsp_error || err)) begin
				err   <= 1'b1;
				s_busy[rsp_tag[1:0]] <= 1'b0;
			end
			if (rd_rsp && s_busy_err_r[rsp_tag[1:0]] && (rsp_error || err_err_r)) begin
				err_err_r <= 1'b1;
				err_b <= 8'hFF;
				s_busy_err_r[rsp_tag[1:0]] <= 1'b0;
			end
			for (rpi = 0; rpi < 4; rpi = rpi + 1) begin
				if (err_clr_b[rpi]) begin
					s_busy_j[rpi*4]     <= 4'd0;
					s_busy_j[rpi*4 + 1] <= 4'd0;
					s_busy_j[rpi*4 + 2] <= 4'd0;
					s_busy_j[rpi*4 + 3] <= 4'd0;
				end
			end
			if (err_clr_b[17]) begin
				s_busy_j[16] <= 4'd0;
				s_busy_j[17] <= 4'd0;
				s_busy_j[18] <= 4'd0;
				s_busy_j[19] <= 4'd0;
			end
			if (err_clr_b[18]) begin
				s_busy_j[20] <= 4'd0;
				s_busy_j[21] <= 4'd0;
				s_busy_j[22] <= 4'd0;
			end
			if (err_clr_b[19]) begin
				s_busy_j[23] <= 4'd0;
				s_busy_j[24] <= 4'd0;
				s_busy_j[25] <= 4'd0;
				s_busy_j[26] <= 4'd0;
			end
			if (err_clr_b[20]) begin
				s_busy_j[27] <= 4'd0;
				s_busy_j[28] <= 4'd0;
				s_busy_j[29] <= 4'd0;
				s_busy_j[30] <= 4'd0;
			end
			for (rpi = 0; rpi < 12; rpi = rpi + 1) begin
				if (err_clr_b[4 + rpi]) begin
					rd_s_busy_b[rpi*3]     <= 4'd0;
					rd_s_busy_b[rpi*3 + 1] <= 4'd0;
					rd_s_busy_b[rpi*3 + 2] <= 4'd0;
				end
			end
			if (err_clr_b[16]) begin
				rd_s_busy_b[36] <= 4'd0;
				rd_s_busy_b[37] <= 4'd0;
				rd_s_busy_b[38] <= 4'd0;
			end
			for (rpi = 0; rpi < 4; rpi = rpi + 1) begin
				if (s_full_d1_r[rpi]) begin
					s_full[rpi] <= 1'b1;
					s_full_lo0[rpi] <= 1'b1; s_full_lo1[rpi] <= 1'b1;
					s_full_hi0[rpi] <= 1'b1; s_full_hi1[rpi] <= 1'b1;
					s_full_b0[rpi] <= 1'b1; s_full_b1[rpi] <= 1'b1;
					s_full_b2[rpi] <= 1'b1; s_full_b3[rpi] <= 1'b1;
					s_full_xa_b[0][rpi] <= 1'b1; s_full_xa_b[1][rpi] <= 1'b1;
					s_full_xa_b[2][rpi] <= 1'b1; s_full_xa_b[3][rpi] <= 1'b1;
				end
				if (s_full_d1_st0[rpi]) begin
					s_full_st_r[0][rpi] <= 1'b1; s_full_st_r[1][rpi] <= 1'b1;
					s_full_st_r[2][rpi] <= 1'b1; s_full_st_r[38][rpi] <= 1'b1;
					s_full_st_r[3][rpi] <= 1'b1; s_full_st_r[39][rpi] <= 1'b1;
				end
				if (s_full_d1_st1[rpi]) begin
					s_full_st_r[4][rpi] <= 1'b1; s_full_st_r[5][rpi] <= 1'b1;
					s_full_st_r[6][rpi] <= 1'b1; s_full_st_r[7][rpi] <= 1'b1;
				end
				if (s_full_d1_st2[rpi]) begin
					s_full_st_r[8][rpi]  <= 1'b1; s_full_st_r[9][rpi]  <= 1'b1;
					s_full_st_r[10][rpi] <= 1'b1; s_full_st_r[11][rpi] <= 1'b1;
				end
				if (s_full_d1_st3[rpi]) begin
					s_full_st_r[12][rpi] <= 1'b1; s_full_st_r[13][rpi] <= 1'b1;
					s_full_st_r[14][rpi] <= 1'b1; s_full_st_r[15][rpi] <= 1'b1;
				end
				if (s_full_d1_st4[rpi]) begin
					s_full_st_r[16][rpi] <= 1'b1; s_full_st_r[17][rpi] <= 1'b1;
					s_full_st_r[18][rpi] <= 1'b1; s_full_st_r[19][rpi] <= 1'b1;
				end
				if (s_full_d1_st5[rpi]) begin
					s_full_st_r[20][rpi] <= 1'b1; s_full_st_r[21][rpi] <= 1'b1;
					s_full_st_r[22][rpi] <= 1'b1; s_full_st_r[23][rpi] <= 1'b1;
				end
				if (s_full_d1_st6[rpi]) begin
					s_full_st_r[24][rpi] <= 1'b1; s_full_st_r[25][rpi] <= 1'b1;
					s_full_st_r[26][rpi] <= 1'b1; s_full_st_r[27][rpi] <= 1'b1;
				end
				if (s_full_d1_st7[rpi]) begin
					s_full_st_r[28][rpi] <= 1'b1; s_full_st_r[29][rpi] <= 1'b1;
					s_full_st_r[30][rpi] <= 1'b1; s_full_st_r[31][rpi] <= 1'b1;
					s_full_st_r[32][rpi] <= 1'b1; s_full_st_r[33][rpi] <= 1'b1;
					s_full_st_r[34][rpi] <= 1'b1; s_full_st_r[35][rpi] <= 1'b1;
					s_full_st_r[36][rpi] <= 1'b1; s_full_st_r[37][rpi] <= 1'b1;
				end
			end
			for (rpi = 0; rpi < 4; rpi = rpi + 1) begin
				st_w_l0[rpi]      <= st_act_wl[0]  ? st_w_grp_n[0][WS-1:0] : {WS{1'b0}};
				st_w_l0[rpi + 4]  <= st_act_wl[1]  ? st_w_grp_n[0][WS-1:0] : {WS{1'b0}};
				st_w_l0[rpi + 8]  <= st_act_wl[2]  ? st_w_grp_n[1][WS-1:0] : {WS{1'b0}};
				st_w_l0[rpi + 12] <= st_act_wl[3]  ? st_w_grp_n[1][WS-1:0] : {WS{1'b0}};
				st_w_l1[rpi]      <= st_act_wl[4]  ? st_w_grp_n[2][WS-1:0] : {WS{1'b0}};
				st_w_l1[rpi + 4]  <= st_act_wl[5]  ? st_w_grp_n[2][WS-1:0] : {WS{1'b0}};
				st_w_l1[rpi + 8]  <= st_act_wl[6]  ? st_w_grp_n[3][WS-1:0] : {WS{1'b0}};
				st_w_l1[rpi + 12] <= st_act_wl[7]  ? st_w_grp_n[3][WS-1:0] : {WS{1'b0}};
				st_w_l2[rpi]      <= st_act_wl[8]  ? st_w_grp_n[4][WS-1:0] : {WS{1'b0}};
				st_w_l2[rpi + 4]  <= st_act_wl[9]  ? st_w_grp_n[4][WS-1:0] : {WS{1'b0}};
				st_w_l2[rpi + 8]  <= st_act_wl[10] ? st_w_grp_n[5][WS-1:0] : {WS{1'b0}};
				st_w_l2[rpi + 12] <= st_act_wl[11] ? st_w_grp_n[5][WS-1:0] : {WS{1'b0}};
				st_w_l3[rpi]      <= st_act_wl[12] ? st_w_grp_n[6][WS-1:0] : {WS{1'b0}};
				st_w_l3[rpi + 4]  <= st_act_wl[13] ? st_w_grp_n[6][WS-1:0] : {WS{1'b0}};
				st_w_l3[rpi + 8]  <= st_act_wl[14] ? st_w_grp_n[7][WS-1:0] : {WS{1'b0}};
				st_w_l3[rpi + 12] <= st_act_wl[15] ? st_w_grp_n[7][WS-1:0] : {WS{1'b0}};
			end
			if (st_act_w_b[8]) begin
				if (st_fin_b[4]) begin
					st_act <= 1'b0;
					st_act_wd <= 1'b0;
					st_act_wd_lo <= 1'b0;
					st_act_wd_hi <= 1'b0;
				end
			end else if (have_full_b0) begin
				st_act <= 1'b1;
				st_act_wd <= 1'b1;
				st_act_wd_lo <= 1'b1;
				st_act_wd_hi <= 1'b1;
			end
			if (st_act_w_b[123]) begin
				if (st_fin_b[50]) begin
					st_act_xa_b <= 5'd0;
					st_act_xp_b <= 5'd0;
				end
			end else if (have_full_st[33]) begin
				st_act_xa_b <= 5'h1F;
				st_act_xp_b <= 5'h1F;
			end
			if (st_act_w_b[9]) begin
				if (st_fin_b[5]) st_act_wl[7:0] <= 8'd0;
			end else if (have_full_b1) begin
				st_act_wl[7:0] <= 8'hFF;
			end
			if (st_act_w_b[10]) begin
				if (st_fin_b[6]) st_act_wl[15:8] <= 8'd0;
			end else if (have_full_st[4]) begin
				st_act_wl[15:8] <= 8'hFF;
			end
			if (st_act_w_b[11]) begin
				if (st_fin_b[7]) begin
					s_busy[st_slot_b[4]]       <= 1'b0;
					s_busy_err_r[st_slot_b[4]] <= 1'b0;
				end
			end else if (have_full_st[5]) begin
				st_slot <= full_s;
			end
			if (!st_act_w_b[12] && have_full_st[6]) begin
				for (rpi = 0; rpi < 4; rpi = rpi + 1)
					st_slot_b[rpi] <= full_s_b0;
				st_nw_m1_r <= s_nw_m1_full_0;
			end
			if (!st_act_w_b[32] && have_full_st[5]) begin
				for (rpi = 4; rpi < 10; rpi = rpi + 1)
					st_slot_b[rpi] <= full_s_b1;
			end
			if (!st_act_w_b[33] && have_full_b0) begin
				for (rpi = 10; rpi < 14; rpi = rpi + 1)
					st_slot_b[rpi] <= full_s_b2;
			end
			if (!st_act_w_b[123] && have_full_st[33]) begin
				for (rpi = 14; rpi < 17; rpi = rpi + 1)
					st_slot_b[rpi] <= full_s_b3;
			end
			if (st_act_w_b[13])
				st_w <= st_w_n;
			else if (have_full_b2)
				st_w <= {(WS + 1){1'b0}};
			if (st_act_w_b[13] && st_fin_b[48]) begin
				rd_s_busy_b[37][st_slot_b[4]] <= 1'b0;
				rd_s_busy_b[38][st_slot_b[4]] <= 1'b0;
			end
			if (st_act_w_b[14]) begin
				if (st_fin_b[0]) begin
					st_act_w_b[7:0] <= 8'd0;
					st_act_w_b[14]  <= 1'b0;
				end
			end else if (have_full_st[0]) begin
				st_act_w_b[7:0] <= 8'hFF;
				st_act_w_b[14]  <= 1'b1;
			end
			if (st_act_w_hi[0]) begin
				if (st_fin_b[62]) begin
					st_act_w_b[13:8] <= 6'd0;
					st_act_w_hi[0]   <= 1'b0;
				end
			end else if (have_full_st[37]) begin
				st_act_w_b[13:8] <= 6'h3F;
				st_act_w_hi[0]   <= 1'b1;
			end
			if (st_act_w_b[15]) begin
				if (st_fin_b[1]) st_act_w_b[22:15] <= 8'd0;
			end else if (have_full_st[1]) begin
				st_act_w_b[22:15] <= 8'hFF;
			end
			if (st_act_w_hi[1]) begin
				if (st_fin_b[63]) begin
					st_act_w_b[29:23] <= 7'd0;
					st_act_w_hi[1]    <= 1'b0;
				end
			end else if (have_full_st[1]) begin
				st_act_w_b[29:23] <= 7'h7F;
				st_act_w_hi[1]    <= 1'b1;
			end
			if (st_act_w_b[16]) begin
				if (st_fin_b[2]) begin
					st_act_w_b[36:30] <= 7'd0;
					st_act_w_b[16]    <= 1'b0;
				end
			end else if (have_full_st[2]) begin
				st_act_w_b[36:30] <= 7'h7F;
				st_act_w_b[16]    <= 1'b1;
			end
			if (st_act_w_hi[2]) begin
				if (st_fin_b[64]) begin
					st_act_w_b[44:37] <= 8'd0;
					st_act_w_hi[2]    <= 1'b0;
				end
			end else if (have_full_st[38]) begin
				st_act_w_b[44:37] <= 8'hFF;
				st_act_w_hi[2]    <= 1'b1;
			end
			if (st_act_w_b[17]) begin
				if (st_fin_b[3]) begin
					st_act_w_b[51:45] <= 7'd0;
					st_act_w_b[17]    <= 1'b0;
				end
			end else if (have_full_st[3]) begin
				st_act_w_b[51:45] <= 7'h7F;
				st_act_w_b[17]    <= 1'b1;
			end
			if (st_act_w_hi[3]) begin
				if (st_fin_b[65]) begin
					st_act_w_b[59:52] <= 8'd0;
					st_act_w_hi[3]    <= 1'b0;
				end
			end else if (have_full_st[39]) begin
				st_act_w_b[59:52] <= 8'hFF;
				st_act_w_hi[3]    <= 1'b1;
			end
			if (st_act_w_b[18]) begin
				if (st_fin_b[8]) st_act_w_b[67:60] <= 8'd0;
			end else if (have_full_st[7]) begin
				st_act_w_b[67:60] <= 8'hFF;
			end
			if (st_act_w_b[68]) begin
				if (st_fin_b[8]) st_act_w_b[74:68] <= 7'd0;
			end else if (have_full_st[34]) begin
				st_act_w_b[74:68] <= 7'h7F;
			end
			if (st_act_w_b[19]) begin
				if (st_fin_b[9]) st_act_w_b[82:75] <= 8'd0;
			end else if (have_full_st[8]) begin
				st_act_w_b[82:75] <= 8'hFF;
			end
			if (st_act_w_b[83]) begin
				if (st_fin_b[9]) st_act_w_b[89:83] <= 7'd0;
			end else if (have_full_st[35]) begin
				st_act_w_b[89:83] <= 7'h7F;
			end
			if (st_act_w_b[20]) begin
				if (st_fin_b[10]) st_act_w_b[97:90] <= 8'd0;
			end else if (have_full_st[9]) begin
				st_act_w_b[97:90] <= 8'hFF;
			end
			if (st_act_w_b[98]) begin
				if (st_fin_b[10]) st_act_w_b[104:98] <= 7'd0;
			end else if (have_full_st[36]) begin
				st_act_w_b[104:98] <= 7'h7F;
			end
			if (st_act_w_b[21]) begin
				if (st_fin_b[11]) st_act_w_b[112:105] <= 8'd0;
			end else if (have_full_st[10]) begin
				st_act_w_b[112:105] <= 8'hFF;
			end
			if (st_act_w_b[121]) begin
				if (st_fin_b[51]) st_act_w_b[120:113] <= 8'd0;
			end else if (have_full_st[32]) begin
				st_act_w_b[120:113] <= 8'hFF;
			end
			if (st_act_w_b[122]) begin
				if (st_fin_b[51]) st_act_w_b[127:121] <= 7'd0;
			end else if (have_full_st[32]) begin
				st_act_w_b[127:121] <= 7'h7F;
			end
			for (rpi = 0; rpi < 4; rpi = rpi + 1) begin
				if (st_act_w_b[22 + rpi] && st_fin_b[12 + rpi]) begin
					s_busy_j[rpi*2][st_slot_b[5]]     <= 1'b0;
					s_busy_j[rpi*2 + 1][st_slot_b[5]] <= 1'b0;
				end
			end
			for (rpi = 4; rpi < 8; rpi = rpi + 1) begin
				if (st_act_w_b[22 + rpi] && st_fin_b[12 + rpi]) begin
					s_busy_j[rpi*2][st_slot_b[6]]     <= 1'b0;
					s_busy_j[rpi*2 + 1][st_slot_b[6]] <= 1'b0;
				end
			end
			if (st_act_w_b[124] && st_fin_b[58]) begin
				s_busy_j[16][st_slot_b[5]] <= 1'b0;
				s_busy_j[17][st_slot_b[5]] <= 1'b0;
			end
			if (st_act_w_b[125] && st_fin_b[59]) begin
				s_busy_j[18][st_slot_b[5]] <= 1'b0;
				s_busy_j[19][st_slot_b[5]] <= 1'b0;
			end
			if (st_act_w_b[126] && st_fin_b[60]) begin
				s_busy_j[20][st_slot_b[6]] <= 1'b0;
				s_busy_j[21][st_slot_b[6]] <= 1'b0;
			end
			if (st_act_w_b[127] && st_fin_b[61]) begin
				s_busy_j[22][st_slot_b[6]] <= 1'b0;
				s_busy_j[23][st_slot_b[6]] <= 1'b0;
				s_busy_j[24][st_slot_b[6]] <= 1'b0;
			end
			if (st_act_w_b[124] && st_fin_b[62]) begin
				s_busy_j[25][st_slot_b[16]] <= 1'b0;
				s_busy_j[26][st_slot_b[16]] <= 1'b0;
				s_busy_j[27][st_slot_b[16]] <= 1'b0;
			end
			if (st_act_w_b[125] && st_fin_b[63]) begin
				s_busy_j[28][st_slot_b[16]] <= 1'b0;
				s_busy_j[29][st_slot_b[16]] <= 1'b0;
				s_busy_j[30][st_slot_b[16]] <= 1'b0;
			end
			for (rpi = 0; rpi < 5; rpi = rpi + 1) begin
				if (st_act_w_b[30 + rpi] && st_fin_b[20 + rpi]) begin
					rd_s_busy_b[rpi*2][st_slot_b[7]]     <= 1'b0;
					rd_s_busy_b[rpi*2 + 1][st_slot_b[7]] <= 1'b0;
				end
			end
			for (rpi = 5; rpi < 10; rpi = rpi + 1) begin
				if (st_act_w_b[30 + rpi] && st_fin_b[20 + rpi]) begin
					rd_s_busy_b[rpi*2][st_slot_b[8]]     <= 1'b0;
					rd_s_busy_b[rpi*2 + 1][st_slot_b[8]] <= 1'b0;
				end
			end
			for (rpi = 10; rpi < 15; rpi = rpi + 1) begin
				if (st_act_w_b[30 + rpi] && st_fin_b[20 + rpi]) begin
					rd_s_busy_b[rpi*2][st_slot_b[9]]     <= 1'b0;
					rd_s_busy_b[rpi*2 + 1][st_slot_b[9]] <= 1'b0;
				end
			end
			for (rpi = 15; rpi < 17; rpi = rpi + 1) begin
				if (st_act_w_b[30 + rpi] && st_fin_b[20 + rpi]) begin
					rd_s_busy_b[rpi*2][st_slot_b[10]]     <= 1'b0;
					rd_s_busy_b[rpi*2 + 1][st_slot_b[10]] <= 1'b0;
				end
			end
			if (st_act_w_b[119] && st_fin_b[49]) begin
				rd_s_busy_b[34][st_slot_b[10]] <= 1'b0;
				rd_s_busy_b[35][st_slot_b[10]] <= 1'b0;
				rd_s_busy_b[36][st_slot_b[10]] <= 1'b0;
			end
			if (st_act_w_b[47] && st_fin_b[37]) begin
				s_full[st_slot_b[11]]     <= 1'b0;
				s_full_lo0[st_slot_b[11]] <= 1'b0;
				s_full_lo1[st_slot_b[11]] <= 1'b0;
			end
			if (st_act_w_b[48] && st_fin_b[38]) begin
				s_full_hi0[st_slot_b[11]] <= 1'b0;
				s_full_hi1[st_slot_b[11]] <= 1'b0;
				s_full_b0[st_slot_b[11]]  <= 1'b0;
			end
			if (st_act_w_b[49] && st_fin_b[39]) begin
				s_full_b1[st_slot_b[11]]    <= 1'b0;
				s_full_b2[st_slot_b[11]]    <= 1'b0;
				s_full_b3[st_slot_b[11]]    <= 1'b0;
			end
			if (st_act_w_b[120] && st_fin_b[38]) begin
				s_full_xa_b[0][st_slot_b[11]] <= 1'b0;
				s_full_xa_b[1][st_slot_b[11]] <= 1'b0;
			end
			if (st_act_w_b[121] && st_fin_b[39]) begin
				s_full_xa_b[2][st_slot_b[11]] <= 1'b0;
				s_full_xa_b[3][st_slot_b[11]] <= 1'b0;
			end
			for (rpi = 0; rpi < 16; rpi = rpi + 1) begin
				if (st_act_w_b[50 + rpi] && st_fin_b[40 + rpi]) begin
					s_full_st_r[rpi*2][st_slot_b[12 + (rpi >> 2)]]     <= 1'b0;
					s_full_st_r[rpi*2 + 1][st_slot_b[12 + (rpi >> 2)]] <= 1'b0;
				end
			end
			if (st_act_w_b[65] && st_fin_b[36]) begin
				s_full_st_r[32][st_slot_b[15]] <= 1'b0;
				s_full_st_r[33][st_slot_b[15]] <= 1'b0;
				s_full_st_r[38][st_slot_b[16]] <= 1'b0;
			end
			if (st_act_w_b[21] && st_fin_b[37]) begin
				s_full_st_r[34][st_slot_b[15]] <= 1'b0;
				s_full_st_r[35][st_slot_b[15]] <= 1'b0;
			end
			if (st_act_w_b[22] && st_fin_b[12]) begin
				s_full_st_r[36][st_slot_b[15]] <= 1'b0;
				s_full_st_r[37][st_slot_b[15]] <= 1'b0;
				s_full_st_r[39][st_slot_b[16]] <= 1'b0;
			end
			for (rpi = 0; rpi < 7; rpi = rpi + 1) begin
				if (!st_act_w_b[66 + rpi] && have_full_st[4 + (rpi & 15)]) begin
					st_nw_m1_c[rpi*2]     <= s_nw_m1_full_0;
					st_nw_m1_c[rpi*2 + 1] <= s_nw_m1_full_0;
				end
				if (!st_act_w_b[73 + rpi] && have_full_st[11 + (rpi & 15)]) begin
					st_nw_m1_c[14 + rpi*2]     <= s_nw_m1_full_1;
					st_nw_m1_c[14 + rpi*2 + 1] <= s_nw_m1_full_1;
				end
				if (!st_act_w_b[80 + rpi] && have_full_st[18 + rpi]) begin
					st_nw_m1_c[28 + rpi*2]     <= s_nw_m1_full_2;
					st_nw_m1_c[28 + rpi*2 + 1] <= s_nw_m1_full_2;
				end
				if (!st_act_w_b[87 + rpi] && have_full_st[25 + rpi]) begin
					st_nw_m1_c[42 + rpi*2]     <= s_nw_m1_full_3;
					st_nw_m1_c[42 + rpi*2 + 1] <= s_nw_m1_full_3;
				end
			end
			for (rpi = 0; rpi < 26; rpi = rpi + 1) begin
				if (st_act_w_b[94 + rpi]) begin
					st_w_c[rpi*2]     <= st_w_grp_n[8 + (rpi >> 2)];
					st_w_c[rpi*2 + 1] <= st_w_grp_n[8 + (rpi >> 2)];
				end else if (have_full_st[16 + (rpi & 15)]) begin
					st_w_c[rpi*2]     <= {(WS + 1){1'b0}};
					st_w_c[rpi*2 + 1] <= {(WS + 1){1'b0}};
				end
			end
			for (rpi = 0; rpi < 4; rpi = rpi + 1) begin
				if (st_act_w_b[rpi])
					st_w_grp[rpi] <= st_w_grp_n[rpi];
				else if (have_full_b2)
					st_w_grp[rpi] <= {(WS + 1){1'b0}};
			end
			for (rpi = 4; rpi < 8; rpi = rpi + 1) begin
				if (st_act_w_b[rpi])
					st_w_grp[rpi] <= st_w_grp_n[rpi];
				else if (have_full_b3)
					st_w_grp[rpi] <= {(WS + 1){1'b0}};
			end
			for (rpi = 8; rpi < 12; rpi = rpi + 1) begin
				if (st_act_w_b[16 + rpi])
					st_w_grp[rpi] <= st_w_grp_n[rpi];
				else if (have_full_st[rpi - 8])
					st_w_grp[rpi] <= {(WS + 1){1'b0}};
			end
			for (rpi = 12; rpi < 16; rpi = rpi + 1) begin
				if (st_act_w_b[16 + rpi])
					st_w_grp[rpi] <= st_w_grp_n[rpi];
				else if (have_full_b1)
					st_w_grp[rpi] <= {(WS + 1){1'b0}};
			end

			if (rd_issue_b[6]  || wr_issue_b[4]) req_line[3:0]     <= j_line[3:0];
			if (rd_issue_b[48] || wr_issue_b[4]) req_line[7:4]     <= j_line[7:4];
			if (rd_issue_b[1]  || wr_issue_b[1]) req_line[11:8]    <= j_line[11:8];
			if (rd_issue_b[49] || wr_issue_b[1]) req_line[15:12]   <= j_line[15:12];
			if (rd_issue_b[2]  || wr_issue_b[2]) req_line[19:16]   <= j_line[19:16];
			if (rd_issue_b[50] || wr_issue_b[2]) req_line[23:20]   <= j_line[23:20];
			if (rd_issue_b[3]  || wr_issue_b[3]) req_line[LW-1:24] <= j_line[LW-1:24];

			if (rd_issue_b[7]) begin
				req_write <= 1'b0;
				req_tag <= {6'd0, free_s_b[0]};
			end else if (wr_issue_b[5]) begin
				req_write <= 1'b1;
				req_tag <= 8'h80;
			end
			if (rd_issue_b[8]) begin
				s_busy[free_s_b[0]]       <= 1'b1;
				s_busy_err_r[free_s_b[0]] <= 1'b1;
			end
			for (rpi = 0; rpi < 4; rpi = rpi + 1) begin
				if (rd_issue_b[9 + rpi]) begin
					s_busy_j[rpi*2][free_s_b[1]]     <= 1'b1;
					s_busy_j[rpi*2 + 1][free_s_b[1]] <= 1'b1;
				end
			end
			for (rpi = 4; rpi < 8; rpi = rpi + 1) begin
				if (rd_issue_b[9 + rpi]) begin
					s_busy_j[rpi*2][free_s_b[2]]     <= 1'b1;
					s_busy_j[rpi*2 + 1][free_s_b[2]] <= 1'b1;
				end
			end
			if (rd_issue_b[39]) begin
				s_busy_j[16][free_s_b[0]] <= 1'b1;
				s_busy_j[17][free_s_b[0]] <= 1'b1;
			end
			if (rd_issue_b[40]) begin
				s_busy_j[18][free_s_b[0]] <= 1'b1;
				s_busy_j[19][free_s_b[0]] <= 1'b1;
			end
			if (rd_issue_b[41]) begin
				s_busy_j[20][free_s_b[0]] <= 1'b1;
				s_busy_j[21][free_s_b[0]] <= 1'b1;
			end
			if (rd_issue_b[42])
				s_busy_j[22][free_s_b[0]] <= 1'b1;
			if (rd_issue_b[43]) begin
				s_busy_j[23][free_s_b[1]] <= 1'b1;
				s_busy_j[24][free_s_b[1]] <= 1'b1;
			end
			if (rd_issue_b[44]) begin
				s_busy_j[25][free_s_b[1]] <= 1'b1;
				s_busy_j[26][free_s_b[1]] <= 1'b1;
			end
			if (rd_issue_b[45]) begin
				s_busy_j[27][free_s_b[2]] <= 1'b1;
				s_busy_j[28][free_s_b[2]] <= 1'b1;
			end
			if (rd_issue_b[46]) begin
				s_busy_j[29][free_s_b[2]] <= 1'b1;
				s_busy_j[30][free_s_b[2]] <= 1'b1;
			end
			for (rpi = 0; rpi < 10; rpi = rpi + 1) begin
				if (rd_issue_b[17 + rpi]) begin
					rd_s_busy_b[rpi*3][free_s_b[3 + (rpi >> 1)]]     <= 1'b1;
					rd_s_busy_b[rpi*3 + 1][free_s_b[3 + (rpi >> 1)]] <= 1'b1;
					rd_s_busy_b[rpi*3 + 2][free_s_b[3 + (rpi >> 1)]] <= 1'b1;
				end
			end
			for (rpi = 10; rpi < 13; rpi = rpi + 1) begin
				if (rd_issue_b[17 + rpi]) begin
					rd_s_busy_b[rpi*3][free_s_b[8]]     <= 1'b1;
					rd_s_busy_b[rpi*3 + 1][free_s_b[8]] <= 1'b1;
					rd_s_busy_b[rpi*3 + 2][free_s_b[8]] <= 1'b1;
				end
			end
			if (rd_issue_b[30]) begin
				if (free_s_b[9] == 2'd0) s_nw[0] <= words_now;
				if (free_s_b[9] == 2'd1) s_nw[1] <= words_now;
			end
			if (rd_issue_b[31]) begin
				if (free_s_b[9] == 2'd2) s_nw[2] <= words_now;
				if (free_s_b[9] == 2'd3) s_nw[3] <= words_now;
			end
			if (rd_issue_b[34]) begin
				if (free_s_b[10] == 2'd0) s_nw_m1[0] <= words_now_m1;
				if (free_s_b[10] == 2'd1) s_nw_m1[1] <= words_now_m1;
			end
			if (rd_issue_b[35]) begin
				if (free_s_b[10] == 2'd2) s_nw_m1[2] <= words_now_m1;
				if (free_s_b[10] == 2'd3) s_nw_m1[3] <= words_now_m1;
			end
			for (rpi = 0; rpi < 2; rpi = rpi + 1) begin
				if (rd_issue_b[4] && free_lo0[rpi]) s_dst[rpi][15:0] <= j_mem[15:0];
				if (rd_issue_b[32] && free_hi0[rpi]) s_dst[rpi][31:16] <= j_mem[31:16];
			end
			for (rpi = 2; rpi < 4; rpi = rpi + 1) begin
				if (rd_issue_b[5] && free_lo1[rpi]) s_dst[rpi][15:0] <= j_mem[15:0];
				if (rd_issue_b[33] && free_hi1[rpi]) s_dst[rpi][31:16] <= j_mem[31:16];
			end

			/* Split x_addr_r and x_port_addr_r into 8b slices driven by replicated FFs. */
			if (xa_inc_en_b[0])
				x_addr_r[7:0] <= x_addr_inc[7:0];
			else if (|s_full_xa_b[0])
				x_addr_r[7:0] <= s_dst_full[7:0];
			else if (is_write_xa_b[0] && req_ready && !j_rem_eq_wpl_b[8])
				x_addr_r[7:0] <= j_mem_n[7:0];
			else if (is_idle_xa_b[0] && !ld_pend_xa_b[0])
				x_addr_r[7:0] <= {dma_mem[7:LINE_SHIFT], {LINE_SHIFT{1'b0}}};

			if (xa_inc_en_b[1])
				x_addr_r[15:8] <= x_addr_inc[15:8];
			else if (|s_full_xa_b[1])
				x_addr_r[15:8] <= s_dst_full[15:8];
			else if (is_write_xa_b[1] && req_ready && !j_rem_eq_wpl_b[8])
				x_addr_r[15:8] <= j_mem_n[15:8];
			else if (is_idle_xa_b[1] && !ld_pend_xa_b[1])
				x_addr_r[15:8] <= dma_mem[15:8];

			if (xa_inc_en_b[2])
				x_addr_r[23:16] <= x_addr_inc[23:16];
			else if (|s_full_xa_b[2])
				x_addr_r[23:16] <= s_dst_full[23:16];
			else if (is_write_xa_b[2] && req_ready && !j_rem_eq_wpl_b[8])
				x_addr_r[23:16] <= j_mem_n[23:16];
			else if (is_idle_xa_b[2] && !ld_pend_xa_b[2])
				x_addr_r[23:16] <= dma_mem[23:16];

			if (xa_inc_en_b[3])
				x_addr_r[27:24] <= x_addr_inc[27:24];
			else if (|s_full_xa_b[3])
				x_addr_r[27:24] <= s_dst_full[27:24];
			else if (is_write_xa_b[3] && req_ready && !j_rem_eq_wpl_b[8])
				x_addr_r[27:24] <= j_mem_n[27:24];
			else if (is_idle_xa_b[3] && !ld_pend_xa_b[3])
				x_addr_r[27:24] <= dma_mem[27:24];

			if (xa_inc_en_b[4])
				x_addr_r[31:28] <= x_addr_inc[31:28];
			else if (|s_full_xa_b[3])
				x_addr_r[31:28] <= s_dst_full[31:28];
			else if (is_write_xa_b[3] && req_ready && !j_rem_eq_wpl_b[8])
				x_addr_r[31:28] <= j_mem_n[31:28];
			else if (is_idle_xa_b[3] && !ld_pend_xa_b[3])
				x_addr_r[31:28] <= dma_mem[31:28];

			if (xp_inc_en_b[0])
				x_port_addr_r[7:0] <= st_act_xp_b[0] ? x_addr_r[7:0] : x_addr_inc[7:0];
			else if (is_write_xp_b[0] && req_ready && !j_rem_eq_wpl_b[9])
				x_port_addr_r[7:0] <= j_mem_n[7:0];
			else if (is_idle_xp_b[0] && !ld_pend_xp_b[0])
				x_port_addr_r[7:0] <= {dma_mem[7:LINE_SHIFT], {LINE_SHIFT{1'b0}}};

			if (xp_inc_en_b[1])
				x_port_addr_r[15:8] <= st_act_xp_b[1] ? x_addr_r[15:8] : x_addr_inc[15:8];
			else if (is_write_xp_b[1] && req_ready && !j_rem_eq_wpl_b[9])
				x_port_addr_r[15:8] <= j_mem_n[15:8];
			else if (is_idle_xp_b[1] && !ld_pend_xp_b[1])
				x_port_addr_r[15:8] <= dma_mem[15:8];

			if (xp_inc_en_b[2])
				x_port_addr_r[23:16] <= st_act_xp_b[2] ? x_addr_r[23:16] : x_addr_inc[23:16];
			else if (is_write_xp_b[2] && req_ready && !j_rem_eq_wpl_b[9])
				x_port_addr_r[23:16] <= j_mem_n[23:16];
			else if (is_idle_xp_b[2] && !ld_pend_xp_b[2])
				x_port_addr_r[23:16] <= dma_mem[23:16];

			if (xp_inc_en_b[3])
				x_port_addr_r[27:24] <= st_act_xp_b[3] ? x_addr_r[27:24] : x_addr_inc[27:24];
			else if (is_write_xp_b[3] && req_ready && !j_rem_eq_wpl_b[9])
				x_port_addr_r[27:24] <= j_mem_n[27:24];
			else if (is_idle_xp_b[3] && !ld_pend_xp_b[3])
				x_port_addr_r[27:24] <= dma_mem[27:24];

			if (xp_inc_en_b[4])
				x_port_addr_r[31:28] <= st_act_xp_b[4] ? x_addr_r[31:28] : x_addr_inc[31:28];
			else if (is_write_xp_b[3] && req_ready && !j_rem_eq_wpl_b[9])
				x_port_addr_r[31:28] <= j_mem_n[31:28];
			else if (is_idle_xp_b[3] && !ld_pend_xp_b[3])
				x_port_addr_r[31:28] <= dma_mem[31:28];

			/* Flat j_line / j_mem / j_rem split across replicated j_step_en_s[0..18] (<= 16 loads each). */
			if (j_step_en_s[0]) j_line[3:0] <= j_line_n[3:0];
			else if (is_idle_j[0] && !ld_pend_j[0]) j_line[3:0] <= dma_amb_ext[LINE_SHIFT +: 4];
			else if (is_idle_j[0] && ld_pend_j[0])  j_line[3:0] <= ld_paddr_ext[LINE_SHIFT +: 4];

			if (j_step_en_s[16]) j_line[7:4] <= j_line_n[7:4];
			else if (is_idle_j[16] && !ld_pend_j[16]) j_line[7:4] <= dma_amb_ext[LINE_SHIFT + 4 +: 4];
			else if (is_idle_j[16] && ld_pend_j[16])  j_line[7:4] <= ld_paddr_ext[LINE_SHIFT + 4 +: 4];

			if (j_step_en_s[1]) j_line[11:8] <= j_line_n[11:8];
			else if (is_idle_j[1] && !ld_pend_j[1]) j_line[11:8] <= dma_amb_ext[LINE_SHIFT + 8 +: 4];
			else if (is_idle_j[1] && ld_pend_j[1])  j_line[11:8] <= ld_paddr_ext[LINE_SHIFT + 8 +: 4];

			if (j_step_en_s[17]) j_line[15:12] <= j_line_n[15:12];
			else if (is_idle_j[17] && !ld_pend_j[17]) j_line[15:12] <= dma_amb_ext[LINE_SHIFT + 12 +: 4];
			else if (is_idle_j[17] && ld_pend_j[17])  j_line[15:12] <= ld_paddr_ext[LINE_SHIFT + 12 +: 4];

			if (j_step_en_s[2]) j_line[19:16] <= j_line_n[19:16];
			else if (is_idle_j[2] && !ld_pend_j[2]) j_line[19:16] <= dma_amb_ext[LINE_SHIFT + 16 +: 4];
			else if (is_idle_j[2] && ld_pend_j[2])  j_line[19:16] <= ld_paddr_ext[LINE_SHIFT + 16 +: 4];

			if (j_step_en_s[18]) j_line[23:20] <= j_line_n[23:20];
			else if (is_idle_j[18] && !ld_pend_j[18]) j_line[23:20] <= dma_amb_ext[LINE_SHIFT + 20 +: 4];
			else if (is_idle_j[18] && ld_pend_j[18])  j_line[23:20] <= ld_paddr_ext[LINE_SHIFT + 20 +: 4];

			if (j_step_en_s[3]) j_line[LW-1:24] <= j_line_n[LW-1:24];
			else if (is_idle_j[3] && !ld_pend_j[3]) j_line[LW-1:24] <= dma_amb_ext[ADDR_W-1:LINE_SHIFT+24];
			else if (is_idle_j[3] && ld_pend_j[3])  j_line[LW-1:24] <= ld_paddr_ext[ADDR_W-1:LINE_SHIFT+24];

			if (j_step_en_s[4]) j_mem[3:0] <= j_mem_n[3:0];
			else if (is_idle_j[4] && !ld_pend_j[4]) j_mem[3:0] <= j_mem_init_lo[3:0];
			else if (is_idle_j[4] && ld_pend_j[4])  j_mem[3:0] <= 4'd0;

			if (j_step_en_s[23]) j_mem[7:4] <= j_mem_n[7:4];
			else if (is_idle_j[23] && !ld_pend_j[23]) j_mem[7:4] <= j_mem_init_lo[7:4];
			else if (is_idle_j[23] && ld_pend_j[23])  j_mem[7:4] <= 4'd0;

			if (j_step_en_s[5]) j_mem[11:8] <= j_mem_n[11:8];
			else if (is_idle_j[5] && !ld_pend_j[5]) j_mem[11:8] <= dma_mem[11:8];
			else if (is_idle_j[5] && ld_pend_j[5])  j_mem[11:8] <= 4'd0;

			if (j_step_en_s[24]) j_mem[15:12] <= j_mem_n[15:12];
			else if (is_idle_j[24] && !ld_pend_j[24]) j_mem[15:12] <= dma_mem[15:12];
			else if (is_idle_j[24] && ld_pend_j[24])  j_mem[15:12] <= 4'd0;

			if (j_step_en_s[6]) j_mem[19:16] <= j_mem_n[19:16];
			else if (is_idle_j[6] && !ld_pend_j[6]) j_mem[19:16] <= dma_mem[19:16];
			else if (is_idle_j[6] && ld_pend_j[6])  j_mem[19:16] <= 4'd0;

			if (j_step_en_s[25]) j_mem[23:20] <= j_mem_n[23:20];
			else if (is_idle_j[25] && !ld_pend_j[25]) j_mem[23:20] <= dma_mem[23:20];
			else if (is_idle_j[25] && ld_pend_j[25])  j_mem[23:20] <= 4'd0;

			if (j_step_en_s[7]) j_mem[27:24] <= j_mem_n[27:24];
			else if (is_idle_j[7] && !ld_pend_j[7]) j_mem[27:24] <= dma_mem[27:24];
			else if (is_idle_j[7] && ld_pend_j[7])  j_mem[27:24] <= 4'd0;

			if (j_step_en_s[19]) j_mem[31:28] <= j_mem_n[31:28];
			else if (is_idle_j[19] && !ld_pend_j[19]) j_mem[31:28] <= dma_mem[31:28];
			else if (is_idle_j[19] && ld_pend_j[19])  j_mem[31:28] <= 4'd0;

			if (j_step_en_s[8]) j_rem[3:0] <= j_rem_n[3:0];
			else if (is_idle_j[8] && !ld_pend_j[8]) j_rem[3:0] <= go_words_w[3:0];
			else if (is_idle_j[8] && ld_pend_j[8])  j_rem[3:0] <= ld_pwords[3:0];

			if (j_step_en_s[26]) j_rem[7:4] <= j_rem_n[7:4];
			else if (is_idle_j[26] && !ld_pend_j[26]) j_rem[7:4] <= go_words_w[7:4];
			else if (is_idle_j[26] && ld_pend_j[26])  j_rem[7:4] <= ld_pwords[7:4];

			if (j_step_en_s[9]) j_rem[11:8] <= j_rem_n[11:8];
			else if (is_idle_j[9] && !ld_pend_j[9]) j_rem[11:8] <= go_words_w[11:8];
			else if (is_idle_j[9] && ld_pend_j[9])  j_rem[11:8] <= ld_pwords[11:8];

			if (j_step_en_s[33]) j_rem[15:12] <= j_rem_n[15:12];
			else if (is_idle_j[20] && !ld_pend_j[20]) j_rem[15:12] <= go_words_w[15:12];
			else if (is_idle_j[20] && ld_pend_j[20])  j_rem[15:12] <= ld_pwords[15:12];

			if (j_step_en_s[10]) j_rem[19:16] <= j_rem_n[19:16];
			else if (is_idle_j[10] && !ld_pend_j[10]) j_rem[19:16] <= go_words_w[19:16];
			else if (is_idle_j[10] && ld_pend_j[10])  j_rem[19:16] <= ld_pwords[19:16];

			if (j_step_en_s[21]) j_rem[23:20] <= j_rem_n[23:20];
			else if (is_idle_j[21] && !ld_pend_j[21]) j_rem[23:20] <= 4'd0;
			else if (is_idle_j[21] && ld_pend_j[21])  j_rem[23:20] <= ld_pwords[23:20];

			if (j_step_en_s[11]) j_rem[27:24] <= j_rem_n[27:24];
			else if (is_idle_j[11] && !ld_pend_j[11]) j_rem[27:24] <= 4'd0;
			else if (is_idle_j[11] && ld_pend_j[11])  j_rem[27:24] <= ld_pwords[27:24];

			if (j_step_en_s[22]) j_rem[31:28] <= j_rem_n[31:28];
			else if (is_idle_j[22] && !ld_pend_j[22]) j_rem[31:28] <= 4'd0;
			else if (is_idle_j[22] && ld_pend_j[22])  j_rem[31:28] <= ld_pwords[31:28];

			if (j_step_en_s[12]) begin
				j_rem_nz_r <= j_rem_ge_wpl_b[5] && !j_rem_eq_wpl_b[10];
				rd_jrem_nz_b[4:0] <= {5{j_rem_ge_wpl_b[5] && !j_rem_eq_wpl_b[10]}};
			end else if (go_b[0]) begin
				j_rem_nz_r <= 1'b1;
				rd_jrem_nz_b[4:0] <= 5'h1F;
			end else if (go_idle_ld) begin
				j_rem_nz_r <= (ld_pwords != 32'd0);
				rd_jrem_nz_b[4:0] <= {5{(ld_pwords != 32'd0)}};
			end
			if (j_step_en_s[27]) begin
				rd_jrem_nz_b[7:5] <= {3{j_rem_ge_wpl_b[6] && !j_rem_eq_wpl_b[11]}};
				j_rem_ge_wpl_r      <= j_rem_n_ge_wpl;
				j_rem_ge_wpl_b[3:0] <= {4{j_rem_n_ge_wpl}};
			end else if (go_b[10]) begin
				rd_jrem_nz_b[7:5] <= 3'd7;
				j_rem_ge_wpl_r      <= 1'b1;
				j_rem_ge_wpl_b[3:0] <= 4'hF;
			end else if (is_idle_j[27] && ld_pend_j[27]) begin
				rd_jrem_nz_b[7:5] <= {3{(ld_pwords != 32'd0)}};
				j_rem_ge_wpl_r      <= (|ld_pwords[31:WS]);
				j_rem_ge_wpl_b[3:0] <= {4{(|ld_pwords[31:WS])}};
			end
			if (j_step_en_s[13])
				rd_jrem_nz_b[14:8] <= {7{j_rem_ge_wpl_b[7] && !j_rem_eq_wpl_b[12]}};
			else if (go_b[1])
				rd_jrem_nz_b[14:8] <= 7'h7F;
			else if (is_idle_j[13] && ld_pend_j[13])
				rd_jrem_nz_b[14:8] <= {7{(ld_pwords != 32'd0)}};
			if (j_step_en_s[28])
				rd_jrem_nz_b[20:15] <= {6{j_rem_ge_wpl_b[8] && !j_rem_eq_wpl_b[13]}};
			else if (go_b[11])
				rd_jrem_nz_b[20:15] <= 6'h3F;
			else if (is_idle_j[28] && ld_pend_j[28])
				rd_jrem_nz_b[20:15] <= {6{(ld_pwords != 32'd0)}};
			if (j_step_en_s[14])
				rd_jrem_nz_b[27:21] <= {7{j_rem_ge_wpl_b[9] && !j_rem_eq_wpl_b[14]}};
			else if (go_b[2])
				rd_jrem_nz_b[27:21] <= 7'h7F;
			else if (is_idle_j[14] && ld_pend_j[14])
				rd_jrem_nz_b[27:21] <= {7{(ld_pwords != 32'd0)}};
			if (j_step_en_s[29])
				rd_jrem_nz_b[33:28] <= {6{j_rem_ge_wpl_b[10] && !j_rem_eq_wpl_b[15]}};
			else if (go_b[12])
				rd_jrem_nz_b[33:28] <= 6'h3F;
			else if (is_idle_j[29] && ld_pend_j[29])
				rd_jrem_nz_b[33:28] <= {6{(ld_pwords != 32'd0)}};
			if (j_step_en_s[15])
				rd_jrem_nz_b[38:34] <= {5{j_rem_ge_wpl_b[11] && !j_rem_eq_wpl_b[16]}};
			else if (go_b[3])
				rd_jrem_nz_b[38:34] <= 5'h1F;
			else if (is_idle_j[15] && ld_pend_j[15])
				rd_jrem_nz_b[38:34] <= {5{(ld_pwords != 32'd0)}};
			if (j_step_en_s[30])
				j_rem_nz_j[3:0] <= {4{j_rem_ge_wpl_b[12] && !j_rem_eq_wpl_b[17]}};
			else if (go_b[13])
				j_rem_nz_j[3:0] <= 4'hF;
			else if (is_idle_j[30] && ld_pend_j[30])
				j_rem_nz_j[3:0] <= {4{(ld_pwords != 32'd0)}};
			if (j_step_en_s[34])
				j_rem_nz_j[7:4] <= {4{j_rem_ge_wpl_b[13] && !j_rem_eq_wpl_b[18]}};
			else if (go_b[13])
				j_rem_nz_j[7:4] <= 4'hF;
			else if (is_idle_j[30] && ld_pend_j[30])
				j_rem_nz_j[7:4] <= {4{(ld_pwords != 32'd0)}};
			if (j_step_en_s[3])
				j_rem_nz_j[15:8] <= {8{j_rem_ge_wpl_b[14] && !j_rem_eq_wpl_b[19]}};
			else if (go_b[4])
				j_rem_nz_j[15:8] <= 8'hFF;
			else if (is_idle_j[12] && ld_pend_j[12])
				j_rem_nz_j[15:8] <= {8{(ld_pwords != 32'd0)}};
			if (j_step_en_s[17])
				j_rem_nz_j[22:16] <= {7{j_rem_ge_wpl_b[15] && !j_rem_eq_wpl_b[20]}};
			else if (go_b[14])
				j_rem_nz_j[22:16] <= 7'h7F;
			else if (is_idle_j[17] && ld_pend_j[17])
				j_rem_nz_j[22:16] <= {7{(ld_pwords != 32'd0)}};
			if (j_step_en_s[20])
				j_rem_nz_j[30:23] <= {8{j_rem_ge_wpl_b[16] && !j_rem_eq_wpl_b[21]}};
			else if (go_b[10])
				j_rem_nz_j[30:23] <= 8'hFF;
			else if (is_idle_j[20] && ld_pend_j[20])
				j_rem_nz_j[30:23] <= {8{(ld_pwords != 32'd0)}};
			if (j_step_en_s[31])
				j_rem_eq_wpl_b[4:0] <= {5{j_rem_n_eq_wpl}};
			else if (go_b[14])
				j_rem_eq_wpl_b[4:0] <= {5{(sb_wdata[15:0] == 16'd1)}};
			else if (is_idle_j[21] && ld_pend_j[21])
				j_rem_eq_wpl_b[4:0] <= {5{(ld_pwords == wpl_w)}};
			if (j_step_en_s[32])
				j_rem_eq_wpl_b[9:5] <= {5{j_rem_n_eq_wpl}};
			else if (go_b[15])
				j_rem_eq_wpl_b[9:5] <= {5{(sb_wdata[15:0] == 16'd1)}};
			else if (is_idle_j[22] && ld_pend_j[22])
				j_rem_eq_wpl_b[9:5] <= {5{(ld_pwords == wpl_w)}};
			if (j_step_en_s[35])
				j_rem_eq_wpl_b[21:10] <= {12{j_rem_n_eq_wpl}};
			else if (go_b[16])
				j_rem_eq_wpl_b[21:10] <= {12{(sb_wdata[15:0] == 16'd1)}};
			else if (is_idle_j[24] && ld_pend_j[24])
				j_rem_eq_wpl_b[21:10] <= {12{(ld_pwords == wpl_w)}};
			if (j_step_en_s[36])
				j_rem_ge_wpl_b[16:4] <= {13{j_rem_n_ge_wpl}};
			else if (go_b[17])
				j_rem_ge_wpl_b[16:4] <= 13'h1FFF;
			else if (is_idle_j[25] && ld_pend_j[25])
				j_rem_ge_wpl_b[16:4] <= {13{(|ld_pwords[31:WS])}};

			/* Write side: gather WPL words, then the request (1- or 2-cycle x_rdata). */
`ifdef SYNTH_ASIC
			g_cap_d1 <= g_en_b[0];
			g_cap_d1_b <= g_en_b[1];
			g_cap <= g_cap_d1;
			g_cap_w_b[6:0]  <= {7{g_cap_d1}};
			g_cap_w_b[12:7] <= {6{g_cap_d1_b}};
			g_cap_d1_w_b[6:0]  <= {7{g_en_b[0]}};
			g_cap_d1_w_b[12:7] <= {6{g_en_b[1]}};
			for (rpi = 0; rpi < WPL; rpi = rpi + 1) begin
				if (rpi < (WPL / 2)) begin
					g_cap_d1_lo[rpi] <= g_en_b[2] && (g_w_lo0_r[WS-1:0] == rpi[WS-1:0]);
					g_cap_d1_hi[rpi] <= g_en_b[3] && (g_w_hi0_r[WS-1:0] == rpi[WS-1:0]);
				end else begin
					g_cap_d1_lo[rpi] <= g_en_b[4] && (g_w_lo1_r[WS-1:0] == rpi[WS-1:0]);
					g_cap_d1_hi[rpi] <= g_en_b[5] && (g_w_hi1_r[WS-1:0] == rpi[WS-1:0]);
				end
				g_cap_lo[rpi] <= g_cap_d1_lo[rpi];
				g_cap_hi[rpi] <= g_cap_d1_hi[rpi];
			end
`else
			g_cap <= g_en_b[0];
			g_cap_w_b[6:0]  <= {7{g_en_b[0]}};
			g_cap_w_b[12:7] <= {6{g_en_b[1]}};
			g_cap_d1_w_b <= 13'd0;
			for (rpi = 0; rpi < WPL; rpi = rpi + 1) begin
				if (rpi < (WPL / 2)) begin
					g_cap_lo[rpi] <= g_en_b[2] && (g_w_lo0_r[WS-1:0] == rpi[WS-1:0]);
					g_cap_hi[rpi] <= g_en_b[3] && (g_w_hi0_r[WS-1:0] == rpi[WS-1:0]);
				end else begin
					g_cap_lo[rpi] <= g_en_b[4] && (g_w_lo1_r[WS-1:0] == rpi[WS-1:0]);
					g_cap_hi[rpi] <= g_en_b[5] && (g_w_hi1_r[WS-1:0] == rpi[WS-1:0]);
				end
			end
`endif
			if (g_en_b[6]) begin
				g_w       <= g_w_n;
				g_w_lo0_r <= g_w_n;
				g_w_hi0_r <= g_w_n;
			end else if (go_b[5] || wr_step_en) begin
				g_w       <= {(WS + 1){1'b0}};
				g_w_lo0_r <= {(WS + 1){1'b0}};
				g_w_hi0_r <= {(WS + 1){1'b0}};
			end
			if (g_en_b[7]) begin
				g_w_lo1_r    <= g_w_n_1;
				g_w_hi1_r    <= g_w_n_1;
				g_w_ms_src_r <= g_w_n_1;
			end else if (go_b[5] || wr_step_en) begin
				g_w_lo1_r    <= {(WS + 1){1'b0}};
				g_w_hi1_r    <= {(WS + 1){1'b0}};
				g_w_ms_src_r <= {(WS + 1){1'b0}};
			end
			if (g_en_b[8]) begin
				g_w_ms_xa_b <= {5{g_w_n_ms[WS]}};
				g_w_ms_xp_b <= {5{g_w_n_ms[WS]}};
			end else if (go_b[5] || wr_step_en) begin
				g_w_ms_xa_b <= 5'd0;
				g_w_ms_xp_b <= 5'd0;
			end
			if (g_en_b[8]) begin
				g_w_ms_w_b[7:0]  <= {8{g_w_n_ms_w[WS]}};
			end else if (go_b[5] || wr_step_en) begin
				g_w_ms_w_b[7:0]  <= 8'd0;
			end
			if (g_en_b[9]) begin
				g_w_ms_w_b[15:8] <= {8{g_w_n_ms_w[WS]}};
			end else if (go_b[5] || wr_step_en) begin
				g_w_ms_w_b[15:8] <= 8'd0;
			end

			if (is_idle_r) begin
				if (go_b[6]) begin
					j_imem <= 1'b0;
`ifdef MUT_CPPROT_DMACHK
					j_chk <= 1'b0;
`else
					j_chk <= sb_wdata[17] && dma_slot != 6'd0;
`endif
					j_tbl <= sb_wdata[18];
					j_slot <= dma_slot;
					j_nocache <= sb_wdata[19];
					j_prot <= sb_wdata[20];
					j_virt <= sb_wdata[21];
					j_session <= sb_wdata[25:22];
					is_idle_r <= 1'b0;
					is_read_r <= !sb_wdata[16];
					is_gather_r <= sb_wdata[16];
				end else if (ld_pend) begin
					ld_job <= 1'b1;
					j_chk <= 1'b0;
					j_tbl <= 1'b0;
					j_slot <= 6'd0;
					j_nocache <= 1'b0;
					j_prot <= 1'b0;
					j_virt <= 1'b0;
					j_session <= 4'd0;
					j_imem <= ld_pimem;
					is_idle_r <= 1'b0;
					is_read_r <= 1'b1;
					is_gather_r <= 1'b0;
				end
			end else if (is_read_r) begin
				/* Done when nothing is left to request, in flight or to store. */
				if ((!j_rem_nz_r || err) && !req_valid && s_busy == 4'd0 && !rd_issue && !st_wr_v_r) begin
					is_idle_r <= 1'b1;
					is_read_r <= 1'b0;
					if (ld_job) begin
						ld_job <= 1'b0;
						ld_done <= 1'b1;
						ld_error <= err;
					end
				end
			end else if (is_gather_r) begin
				if (err) begin
					is_idle_r <= 1'b1;
					is_gather_r <= 1'b0;
				end else if (!g_cap
`ifdef SYNTH_ASIC
					&& !g_cap_d1
`endif
					&& g_w_ms_w_b[4] && wr_out_lt_ff_r[4]) begin
					is_gather_r <= 1'b0;
					is_write_r <= 1'b1;
				end
			end else begin	/* S_WRITE */
				if (req_ready) begin
					is_idle_r <= j_rem_eq_wpl_b[0];
					is_gather_r <= !j_rem_eq_wpl_b[0];
					is_write_r <= 1'b0;
				end
			end

			if (!is_gather_r)
				is_gather_wr_b <= 4'd0;
			else if (err || (!g_cap
`ifdef SYNTH_ASIC
				&& !g_cap_d1
`endif
				&& g_w_ms_w_b[4] && wr_out_lt_ff_r[4]))
				is_gather_wr_b <= 4'd0;
			else
				is_gather_wr_b <= 4'hF;

			if (go_b[8]) begin
				is_idle_j[7:0] <= 8'd0;
				is_read_j      <= {2{!sb_wdata[16]}};
				is_gather_w_r  <= sb_wdata[16];
			end else if (is_idle_j[1] && ld_pend_j[1]) begin
				is_idle_j[7:0] <= 8'd0;
				is_read_j      <= 2'd3;
				is_gather_w_r  <= 1'b0;
			end else if (is_read_r && (!j_rem_nz_r || err) && !req_valid && s_busy == 4'd0 && !rd_issue && !st_wr_v_r) begin
				is_idle_j[7:0] <= 8'hFF;
				is_read_j      <= 2'd0;
			end else if (is_gather_r && err) begin
				is_idle_j[7:0] <= 8'hFF;
				is_gather_w_r  <= 1'b0;
			end else if (is_gather_r && !g_cap
`ifdef SYNTH_ASIC
				&& !g_cap_d1
`endif
				&& g_w_ms_w_b[5] && wr_out_lt_ff_r[5]) begin
				is_gather_w_r   <= 1'b0;
				is_write_j[7:0] <= 8'hFF;
			end else if (is_write_r && req_ready) begin
				is_idle_j[7:0]  <= {8{j_rem_eq_wpl_b[1]}};
				is_gather_w_r   <= !j_rem_eq_wpl_b[2];
				is_write_j[7:0] <= 8'd0;
			end

			if (go_b[19]) begin
				is_idle_xa_b   <= 4'd0;
				is_gather_xa_b <= sb_wdata[16];
			end else if (ld_pend_xa_b[0] && is_idle_xa_b[0]) begin
				is_idle_xa_b   <= 4'd0;
				is_gather_xa_b <= 1'b0;
			end else if (is_read_r && (!j_rem_nz_r || err_b[2]) && !req_valid_j[0] && s_busy_j[0] == 4'd0 && !rd_issue_b[4] && !st_wr_v_r) begin
				is_idle_xa_b <= 4'hF;
			end else if (is_gather_r && err_b[2]) begin
				is_idle_xa_b   <= 4'hF;
				is_gather_xa_b <= 1'b0;
			end else if (is_gather_r && !g_cap_w_b[6] && !g_cap_d1_w_b[6] && g_w_ms_w_b[6] && wr_out_lt_ff_r[6]) begin
				is_gather_xa_b <= 1'b0;
				is_write_xa_b  <= 4'hF;
			end else if (is_write_xa_b[0] && req_ready) begin
				is_idle_xa_b   <= {4{j_rem_eq_wpl_b[3]}};
				is_gather_xa_b <= !j_rem_eq_wpl_b[3];
				is_write_xa_b  <= 4'd0;
			end

			if (go_b[7]) begin
				is_idle_xp_b   <= 4'd0;
				is_gather_xp_b <= sb_wdata[16];
			end else if (is_idle_j[12] && ld_pend_j[12]) begin
				is_idle_xp_b   <= 4'd0;
				is_gather_xp_b <= 1'b0;
			end else if (is_read_r && (!j_rem_nz_r || err_b[0]) && !req_valid_j[1] && s_busy_j[1] == 4'd0 && !rd_issue_b[5] && !st_wr_v_r) begin
				is_idle_xp_b <= 4'hF;
			end else if (is_gather_r && err_b[0]) begin
				is_idle_xp_b   <= 4'hF;
				is_gather_xp_b <= 1'b0;
			end else if (is_gather_r && !g_cap_w_b[6] && !g_cap_d1_w_b[6] && g_w_ms_w_b[6] && wr_out_lt_ff_r[6]) begin
				is_gather_xp_b <= 1'b0;
				is_write_xp_b  <= 4'hF;
			end else if (is_write_xp_b[0] && req_ready) begin
				is_idle_xp_b   <= {4{j_rem_eq_wpl_b[4]}};
				is_gather_xp_b <= !j_rem_eq_wpl_b[4];
				is_write_xp_b  <= 4'd0;
			end

			if (go_b[20]) begin
				is_idle_j[11:8] <= 4'd0;
			end else if (is_idle_j[12] && ld_pend_j[12]) begin
				is_idle_j[11:8] <= 4'd0;
			end else if (is_read_j[0] && (!j_rem_nz_r || err_b[0]) && !req_valid && s_busy == 4'd0 && !rd_issue && !st_wr_v_r) begin
				is_idle_j[11:8] <= 4'hF;
			end else if (is_gather_r && err_b[0]) begin
				is_idle_j[11:8] <= 4'hF;
			end else if (is_gather_wr_b[2] && !g_cap_w_b[7] && !g_cap_d1_w_b[7] && g_w_ms_w_b[7] && wr_out_lt_ff_r[7]) begin
				is_write_j[11:8] <= 4'hF;
			end else if (is_write_xa_b[0] && req_ready) begin
				is_idle_j[11:8] <= {4{j_rem_eq_wpl_b[5]}};
				is_write_j[11:8] <= 4'd0;
			end
			if (go_b[21]) begin
				is_idle_j[15:12] <= 4'd0;
			end else if (is_idle_j[12] && ld_pend_j[12]) begin
				is_idle_j[15:12] <= 4'd0;
			end else if (is_read_j[0] && (!j_rem_nz_r || err_b[0]) && !req_valid && s_busy == 4'd0 && !rd_issue && !st_wr_v_r) begin
				is_idle_j[15:12] <= 4'hF;
			end else if (is_gather_r && err_b[0]) begin
				is_idle_j[15:12] <= 4'hF;
			end else if (is_gather_wr_b[3] && !g_cap_w_b[8] && !g_cap_d1_w_b[8] && g_w_ms_w_b[8] && wr_out_lt_ff_r[7]) begin
				is_write_j[15:12] <= 4'hF;
			end else if (is_write_xa_b[0] && req_ready) begin
				is_idle_j[15:12] <= {4{j_rem_eq_wpl_b[5]}};
				is_write_j[15:12] <= 4'd0;
			end
			if (go_b[9]) begin
				is_idle_j[19:16] <= 4'd0;
			end else if (is_idle_j[16] && ld_pend_j[16]) begin
				is_idle_j[19:16] <= 4'd0;
			end else if (is_read_j[1] && (!j_rem_nz_r || err_b[1]) && !req_valid && s_busy == 4'd0 && !rd_issue && !st_wr_v_r) begin
				is_idle_j[19:16] <= 4'hF;
			end else if (is_gather_r && err_b[1]) begin
				is_idle_j[19:16] <= 4'hF;
			end else if (is_gather_wr_b[2] && !g_cap_w_b[9] && !g_cap_d1_w_b[9] && g_w_ms_w_b[9] && wr_out_lt_ff_r[4]) begin
				is_write_j[19:16] <= 4'hF;
			end else if (is_write_xa_b[1] && req_ready) begin
				is_idle_j[19:16] <= {4{j_rem_eq_wpl_b[6]}};
				is_write_j[19:16] <= 4'd0;
			end
			if (go_b[9]) begin
				is_idle_j[22:20] <= 3'd0;
			end else if (is_idle_j[16] && ld_pend_j[16]) begin
				is_idle_j[22:20] <= 3'd0;
			end else if (is_read_j[1] && (!j_rem_nz_r || err_b[1]) && !req_valid && s_busy == 4'd0 && !rd_issue && !st_wr_v_r) begin
				is_idle_j[22:20] <= 3'h7;
			end else if (is_gather_r && err_b[1]) begin
				is_idle_j[22:20] <= 3'h7;
			end else if (is_gather_wr_b[0] && !g_cap_w_b[10] && !g_cap_d1_w_b[10] && g_w_ms_w_b[10] && wr_out_lt_ff_r[7]) begin
				is_write_j[22:20] <= 3'h7;
			end else if (is_write_xa_b[1] && req_ready) begin
				is_idle_j[22:20] <= {3{j_rem_eq_wpl_b[6]}};
				is_write_j[22:20] <= 3'd0;
			end
			if (go_b[18]) begin
				is_idle_j[26:23] <= 4'd0;
			end else if (is_idle_j[16] && ld_pend_j[16]) begin
				is_idle_j[26:23] <= 4'd0;
			end else if (is_read_j[0] && (!j_rem_nz_r || err_b[1]) && !req_valid && s_busy == 4'd0 && !rd_issue && !st_wr_v_r) begin
				is_idle_j[26:23] <= 4'hF;
			end else if (is_gather_r && err_b[1]) begin
				is_idle_j[26:23] <= 4'hF;
			end else if (is_gather_wr_b[1] && !g_cap_w_b[11] && !g_cap_d1_w_b[11] && g_w_ms_w_b[11] && wr_out_lt_ff_r[5]) begin
				is_write_j[26:23] <= 4'hF;
			end else if (is_write_xa_b[1] && req_ready) begin
				is_idle_j[26:23] <= {4{j_rem_eq_wpl_b[7]}};
				is_write_j[26:23] <= 4'd0;
			end
			if (go_b[18]) begin
				is_idle_j[30:27] <= 4'd0;
			end else if (is_idle_j[16] && ld_pend_j[16]) begin
				is_idle_j[30:27] <= 4'd0;
			end else if (is_read_j[1] && (!j_rem_nz_r || err_b[1]) && !req_valid && s_busy == 4'd0 && !rd_issue && !st_wr_v_r) begin
				is_idle_j[30:27] <= 4'hF;
			end else if (is_gather_r && err_b[1]) begin
				is_idle_j[30:27] <= 4'hF;
			end else if (is_gather_wr_b[3] && !g_cap_w_b[12] && !g_cap_d1_w_b[12] && g_w_ms_w_b[12] && wr_out_lt_ff_r[0]) begin
				is_write_j[30:27] <= 4'hF;
			end else if (is_write_xa_b[1] && req_ready) begin
				is_idle_j[30:27] <= {4{j_rem_eq_wpl_b[7]}};
				is_write_j[30:27] <= 4'd0;
			end
			if (go_b[1]) rd_is_read_b <= {3{!sb_wdata[16]}};
			else if (is_idle_j[13] && ld_pend_j[13]) rd_is_read_b <= 3'h7;
			else if (is_read_j[1] && (!j_rem_nz_r || err_b[2]) && !req_valid && s_busy == 4'd0 && !rd_issue && !st_wr_v_r) rd_is_read_b <= 3'd0;
		end
	end

	wire unused_ok = &{1'b0, rsp_tag[7:2], dma_mem[LINE_SHIFT-1:0], dma_amb[LINE_SHIFT-1:0],
		ld_paddr[LINE_SHIFT-1:0], ar_co, unused_wnm1_bo, st_w_grp_co, g_w_co_extra};
endmodule

`default_nettype wire
`else
/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_dma: The CPU's line DMA between GPU memory (AMB) and IMEM/DMEM:
 * the firmware's heap <-> DMEM copies (window DMA_*) and the CPFW image
 * load (from atg_cpu_fw).
 *
 * Window (sub-bus, data at once): 0x10 DMA_AMB and 0x11 DMA_MEM (RW,
 * line aligned; the low bits are ignored), 0x12 DMA_GO (W: [15:0] lines,
 * [16] 1 = DMEM -> memory, [17] chk: session protection checks the
 * copy's memory accesses for dma_slot, the slot of the class V packet the
 * firmware works on (none when that slot is 0), [18] tbl: the copy writes
 * the protection table; ignored while busy or with 0 lines), 0x13
 * DMA_STATUS (R: [0] busy, [1] error of the last copy, [15:8] writes not
 * yet answered).  An image load (ld_start) copies ld_words words from
 * ld_addr to offset 0 of IMEM or DMEM; it waits until a window copy has
 * finished, then pulses ld_done (with ld_error).
 *
 * Reads: up to 4 line reads outstanding (tags 0-3, one line buffer each:
 * a read is issued only for a free buffer, so the responses, which have
 * no back-pressure, always have a place), each line stored into the BRAM
 * one word per cycle.  Writes: a line is gathered from DMEM (one word per
 * cycle), then written (all bytes); the writes are counted until their
 * responses.  An error response stops the copy: no more requests, the
 * ones in flight are waited for and dropped, and error is set.  The AMB
 * request holds its payload until req_ready, and req_chk, req_tbl and
 * req_slot those of its copy (an image load: 0).
 * See spec/gpu/cp/atg_cpu_dma.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_dma #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5	/* log2(LINE_BYTES) */
) (
	input wire clk,
	input wire rst_n,
	/* Window sub-bus (from atg_cpu_win) */
	input wire sb_we,
	input wire sb_re,
	input wire [5:0] sb_idx,
	input wire [35:0] sb_idx_rep,
	input wire [31:0] sb_wdata,
	output reg [31:0] sb_rdata,
	/* Image load (from atg_cpu_fw) */
	input wire ld_start,
	input wire ld_imem,
	input wire [31:0] ld_addr,
	input wire [31:0] ld_words,
	output reg ld_done,
	output reg ld_error,
	/* Memory port (atg_cpu_mem x_*) */
	output wire x_en,
	output wire x_we,
	output wire x_imem,
	output wire [31:0] x_addr,
	output wire [31:0] x_wdata,
	input wire [31:0] x_rdata,
	output wire wait_amb,
	/* AMB client port (design §4.1) */
	output reg req_valid,
	input wire req_ready,
	output reg req_write,
	output reg [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output reg [7:0] req_tag,
	output wire req_chk,	/* session protection, held with the copy */
	output wire req_tbl,
	output wire [5:0] req_slot,
	output wire req_nocache,
	output wire req_prot,
	output wire req_virt,
	output wire [3:0] req_session,
	input wire [5:0] dma_slot,	/* the class V packet's protection slot */
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error
);
	localparam WPL = LINE_BYTES / 4;	/* words per line */
	localparam WS = LINE_SHIFT - 2;	/* log2(WPL) */
	localparam LW = ADDR_W - LINE_SHIFT;

	localparam [5:0] W_AMB = 6'h10;
	localparam [5:0] W_MEM = 6'h11;
	localparam [5:0] W_GO = 6'h12;
	localparam [5:0] W_STATUS = 6'h13;
	localparam [5:0] W_AMB_HI = 6'h14;

	localparam [1:0] S_IDLE = 2'd0;
	localparam [1:0] S_READ = 2'd1;	/* issue reads, store lines */
	localparam [1:0] S_GATHER = 2'd2;	/* read a line from DMEM */
	localparam [1:0] S_WRITE = 2'd3;	/* write it */

	reg [1:0] state;
	reg [31:0] dma_amb, dma_amb_hi, dma_mem;
	reg err;
	reg [7:0] wr_out;	/* writes not yet answered */
	reg ld_pend, ld_job;	/* an image load waits / runs */
	reg ld_pimem;
	reg [31:0] ld_paddr, ld_pwords;

	/* The current copy. */
	reg j_imem;
	reg [LW-1:0] j_line;	/* next line to request */
	reg [31:0] j_mem;	/* BRAM byte offset of that line */
	reg [31:0] j_rem;	/* words not yet requested */
	reg j_chk, j_tbl;	/* session protection of the copy */
	reg [5:0] j_slot;
	reg j_nocache, j_prot, j_virt;
	reg [3:0] j_session;

	assign req_chk = j_chk;
	assign req_tbl = j_tbl;
	assign req_slot = j_slot;
	assign req_nocache = j_nocache;
	assign req_prot = j_prot;
	assign req_virt = j_virt;
	assign req_session = j_session;

	/* Read side: 4 line buffers (stored in discrete lbuf0..3 registers below). */
	reg [3:0] s_busy;	/* requested, not yet stored */
	reg [3:0] s_full;	/* data arrived */
	reg [31:0] s_dst [0:3];
	reg [WS:0] s_nw [0:3];	/* words to store */
	reg st_act;
	reg [1:0] st_slot;
	reg [WS:0] st_w;

	/* Write side: the gathered line. */
	reg [LINE_BYTES*8-1:0] wline;
	reg [WS:0] g_w;	/* next word to read */
	reg g_cap;	/* x_rdata holds word g_w - 1 (captured into wline) */
	reg g_cap_d1;
	reg [WS:0] g_w_cap;
	reg [31:0] x_rdata_r;

	reg [WS:0] st_nw_m1_r;
	reg is_idle_r, is_read_r, is_gather_r, is_write_r;
	wire busy = !is_idle_r;
	wire sb_is_go     = (sb_idx == W_GO);
	wire sb_wdata_nz  = (sb_wdata[15:0] != 16'd0);
	wire go = sb_we && sb_is_go && is_idle_r && !ld_pend && sb_wdata_nz;

	/* Flat 1-hot slot selection (replaces k=3..0 priority loops). */
	wire free0 = !s_busy[0];
	wire free1 = s_busy[0] && !s_busy[1];
	wire free2 = s_busy[0] && s_busy[1] && !s_busy[2];
	wire free3 = s_busy[0] && s_busy[1] && s_busy[2] && !s_busy[3];
	wire have_free = !(&s_busy);
	wire [1:0] free_s = free0 ? 2'd0 : (free1 ? 2'd1 : (free2 ? 2'd2 : 2'd3));

	wire full0 = s_full[0];
	wire full1 = !s_full[0] && s_full[1];
	wire full2 = !s_full[0] && !s_full[1] && s_full[2];
	wire full3 = !s_full[0] && !s_full[1] && !s_full[2] && s_full[3];
	wire have_full = |s_full;
	wire [1:0] full_s = full0 ? 2'd0 : (full1 ? 2'd1 : (full2 ? 2'd2 : 2'd3));
	wire [31:0] s_dst_full = ({32{full0}} & s_dst[0]) | ({32{full1}} & s_dst[1]) |
		({32{full2}} & s_dst[2]) | ({32{full3}} & s_dst[3]);
	integer k;

	reg j_rem_nz_r, j_rem_ge_wpl_r;
	wire [WS:0] words_now = j_rem_ge_wpl_r ? WPL[WS:0] : j_rem[WS:0];
	wire rd_issue = is_read_r && !req_valid && j_rem_nz_r && have_free && !err;
	wire rd_rsp = rsp_valid && !rsp_write;
	wire wr_rsp = rsp_valid && rsp_write;

	/* Memory port: dedicated x_port_addr_r avoids muxing x_we onto WR_ADDR (Check 4 = 0). */
	wire st_we = st_act;
	wire g_en = is_gather_r && !g_w[WS];
`ifndef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] st_word;
	reg [31:0] st_wr_wdata_r;
`endif
	reg st_wr_v_r;
	reg [31:0] x_port_addr_r;

	assign x_en = st_wr_v_r || g_en;
	assign x_we = st_wr_v_r;
	assign x_imem = j_imem;
	/*
	 * Fast 8x4b carry-select arithmetic for 32-bit x_addr_r, j_mem, j_rem, and j_line.
	 */
	reg [31:0] x_addr_r;
	wire [31:0] x_addr_inc, j_mem_n, j_rem_n;
	wire [WS:0] st_w_n, g_w_n;
	wire [LW-1:0] j_line_n;
	wire [7:0] wr_out_n;
	wire [7:0] ar_co;
	wire wr_inc = req_valid && req_ready && req_write && !wr_rsp;
	wire wr_dec = !(req_valid && req_ready && req_write) && wr_rsp && wr_out != 8'd0;

`ifdef SYNTH_KINTEX_ULTRASCALE
	/* Carry-chain incrementers/decrementer via am_add/am_sub. */
	wire [29:0] xa_hi_inc;
	am_add #(.W(30)) u_xa_add (
		.a(x_addr_r[31:2]), .b(30'd0), .ci(1'b1), .s(xa_hi_inc), .co(ar_co[0])
	);
	assign x_addr_inc = {xa_hi_inc, x_addr_r[1:0]};

	am_add #(.W(WS + 1)) st_w_add (
		.a(st_w), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(st_w_n), .co(ar_co[1])
	);
	am_add #(.W(WS + 1)) g_w_add (
		.a(g_w), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(g_w_n), .co(ar_co[2])
	);
	reg [WS:0] s_nw_m1 [0:3];
	wire [WS:0] s_nw_m1_full = ({(WS+1){full0}} & s_nw_m1[0]) | ({(WS+1){full1}} & s_nw_m1[1]) |
		({(WS+1){full2}} & s_nw_m1[2]) | ({(WS+1){full3}} & s_nw_m1[3]);
	wire [WS:0] words_now_m1;
	wire unused_wnm1_bo;
	am_sub #(.W(WS + 1)) u_wnm1 (.a(words_now), .b({{WS{1'b0}}, 1'b1}), .bi(1'b0), .d(words_now_m1), .bo(unused_wnm1_bo));

	am_add #(.W(LW)) u_jl_add (
		.a(j_line), .b({LW{1'b0}}), .ci(1'b1), .s(j_line_n), .co(ar_co[3])
	);

	wire [31-LINE_SHIFT:0] jm_hi_inc;
	am_add #(.W(32 - LINE_SHIFT)) u_jm_add (
		.a(j_mem[31:LINE_SHIFT]), .b({(32 - LINE_SHIFT){1'b0}}), .ci(1'b1), .s(jm_hi_inc), .co(ar_co[4])
	);
	assign j_mem_n = {jm_hi_inc, j_mem[LINE_SHIFT-1:0]};

	wire [31:0] wpl_w = WPL;
	wire [31-WS:0] jr_hi_dec;
	am_sub #(.W(32 - WS)) u_jr_sub (
		.a(j_rem[31:WS]), .b({{(31 - WS){1'b0}}, 1'b1}), .bi(1'b0), .d(jr_hi_dec), .bo(ar_co[5])
	);
	wire [31:0] j_rem_m_wpl = {jr_hi_dec, j_rem[WS-1:0]};
`else
	/* Pure-Boolean 32-bit Kogge-Stone adder (alternating AOI/OAI, <= 8 cmos3, zero + operators). */
	function [32:0] fn_ks_add32;
		input [31:0] a_in;
		input [31:0] b_in;
		input ci_in;
		reg [31:0] g0, p0, g1_n, p1_n, g2, p2, g3_n, p3_n, g4, p4, g5_n, sum_w;
		begin
			p0 = a_in ^ b_in;
			g0 = a_in & b_in;
			g0[0] = g0[0] | (p0[0] & ci_in);
			g1_n = ~(g0 | (p0 & {g0[30:0], 1'b0}));
			p1_n = ~(p0 & {p0[30:0], 1'b0});
			g2   = ~(g1_n & (p1_n | {g1_n[29:0], 2'b11}));
			p2   = ~(p1_n | {p1_n[29:0], 2'b11});
			g3_n = ~(g2 | (p2 & {g2[27:0], 4'h0}));
			p3_n = ~(p2 & {p2[27:0], 4'h0});
			g4   = ~(g3_n & (p3_n | {g3_n[23:0], 8'hFF}));
			p4   = ~(p3_n | {p3_n[23:0], 8'hFF});
			g5_n = ~(g4 | (p4 & {g4[15:0], 16'h0000}));
			sum_w = p0 ^ {~g5_n[30:0], ci_in};
			fn_ks_add32 = {~g5_n[31], sum_w};
		end
	endfunction

	/* Pure-Boolean 48-bit alternating NAND/NOR +1 incrementer (supports LW <= 48, zero + operators). */
	function [47:0] fn_inc48;
		input [47:0] x;
		reg [47:0] s1_n, s2, s3_n, s4, s5_n, s6;
		begin
			s1_n = ~(x    & {x[46:0],     1'b1});
			s2   = ~(s1_n | {s1_n[45:0],  2'b00});
			s3_n = ~(s2   & {s2[43:0],    4'hF});
			s4   = ~(s3_n | {s3_n[39:0],  8'h00});
			s5_n = ~(s4   & {s4[31:0],   16'hFFFF});
			s6   = ~(s5_n | {s5_n[15:0], 32'h0000_0000});
			fn_inc48 = x ^ {s6[46:0], 1'b1};
		end
	endfunction

	/* Pure-Boolean 32-bit alternating NAND/NOR +1 incrementer (<= 6 cmos3, zero + operators). */
	function [31:0] fn_inc32;
		input [31:0] x;
		reg [31:0] s1_n, s2, s3_n, s4, s5_n;
		begin
			s1_n = ~(x    & {x[30:0],     1'b1});
			s2   = ~(s1_n | {s1_n[29:0],  2'b00});
			s3_n = ~(s2   & {s2[27:0],    4'hF});
			s4   = ~(s3_n | {s3_n[23:0],  8'h00});
			s5_n = ~(s4   & {s4[15:0],   16'hFFFF});
			fn_inc32 = x ^ {~s5_n[30:0], 1'b1};
		end
	endfunction

	/* x_addr_r + 4: low 2 bits unchanged, upper 30 bits + 1. */
	wire [31:0] xa_hi_pad = fn_inc32({2'd0, x_addr_r[31:2]});
	assign ar_co[0]   = 1'b0;
	assign x_addr_inc = {xa_hi_pad[29:0], x_addr_r[1:0]};

	am_add #(.W(WS + 1)) st_w_add (
		.a(st_w), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(st_w_n), .co(ar_co[1])
	);
	am_add #(.W(WS + 1)) g_w_add (
		.a(g_w), .b({(WS + 1){1'b0}}), .ci(1'b1), .s(g_w_n), .co(ar_co[2])
	);
	reg [WS:0] s_nw_m1 [0:3];
	wire [WS:0] s_nw_m1_full = ({(WS+1){full0}} & s_nw_m1[0]) | ({(WS+1){full1}} & s_nw_m1[1]) |
		({(WS+1){full2}} & s_nw_m1[2]) | ({(WS+1){full3}} & s_nw_m1[3]);
	wire [WS:0] words_now_m1;
	wire unused_wnm1_bo;
	am_sub #(.W(WS + 1)) u_wnm1 (.a(words_now), .b({{WS{1'b0}}, 1'b1}), .bi(1'b0), .d(words_now_m1), .bo(unused_wnm1_bo));

	/* j_line + 1 (<= 6 cmos3, supports LW > 32). */
	reg [47:0] jl_ext;
	always @(*) begin
		jl_ext = 48'd0;
		jl_ext[LW-1:0] = j_line;
	end
	wire [47:0] jl_res = fn_inc48(jl_ext);
	assign ar_co[3] = 1'b0;
	assign j_line_n = jl_res[LW-1:0];

	/* j_mem + LINE_BYTES (LINE_SHIFT bits unchanged, upper bits + 1, <= 6 cmos3). */
	wire [31:0] jm_pad = fn_inc32({{LINE_SHIFT{1'b0}}, j_mem[31:LINE_SHIFT]});
	assign ar_co[4] = 1'b0;
	assign j_mem_n  = {jm_pad[31-LINE_SHIFT:0], j_mem[LINE_SHIFT-1:0]};

	/* j_rem - WPL: alternating NAND/NOR decrementer (<= 6 cmos3). */
	function [31-WS:0] fn_dec_hi;
		input [31-WS:0] x;
		reg [31-WS:0] z, s1_n, s2, s3_n, s4, s5_n;
		begin
			z    = ~x;
			s1_n = ~(z    & {z[30-WS:0],     1'b1});
			s2   = ~(s1_n | {s1_n[29-WS:0],  2'b00});
			s3_n = ~(s2   & {s2[27-WS:0],    4'hF});
			s4   = ~(s3_n | {s3_n[23-WS:0],  8'h00});
			s5_n = ~(s4   & {s4[15-WS:0],   16'hFFFF});
			fn_dec_hi = x ^ {~s5_n[30-WS:0], 1'b1};
		end
	endfunction
	wire [31:0] wpl_w = WPL;
	assign ar_co[5] = 1'b0;
	wire [31:0] j_rem_m_wpl = {fn_dec_hi(j_rem[31:WS]), j_rem[WS-1:0]};
`endif
	wire j_rem_m_wpl_nz = (j_rem != wpl_w);
	wire j_rem_m_wpl_ge_wpl = |j_rem[31:WS + 1];
	wire j_rem_n_nz     = j_rem_ge_wpl_r && j_rem_m_wpl_nz;
	wire j_rem_n_ge_wpl = j_rem_ge_wpl_r && j_rem_m_wpl_ge_wpl;
	assign j_rem_n = j_rem_ge_wpl_r ? j_rem_m_wpl : 32'd0;

	wire [7:0] wr_out_p1, wr_out_m1;
	am_add #(.W(8)) wr_out_add_p1 (.a(wr_out), .b(8'd0), .ci(1'b1), .s(wr_out_p1), .co(ar_co[6]));
	am_add #(.W(8)) wr_out_add_m1 (.a(wr_out), .b(8'hFF), .ci(1'b0), .s(wr_out_m1), .co(ar_co[7]));
	assign wr_out_n = wr_inc ? wr_out_p1 : wr_out_m1;

	assign x_addr = x_port_addr_r;
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire [31:0] lbuf_do;
	assign x_wdata = lbuf_do;
`else
	assign x_wdata = st_wr_wdata_r;
`endif

	assign req_be = {LINE_BYTES{1'b1}};
	assign req_wdata = wline;
	assign wait_amb = s_busy != 4'd0 || wr_out != 8'd0 || req_valid;

	wire dma_hit = sb_re && (sb_idx[5:2] == 4'b0100);
	reg [31:0] sb_rdata_raw;
	always @(*) begin
		case (sb_idx[1:0])
		2'd0: sb_rdata_raw = dma_amb;
		2'd1: sb_rdata_raw = dma_mem;
		2'd3: sb_rdata_raw = {16'd0, wr_out, 6'd0, err, busy};
		default: sb_rdata_raw = 32'd0;
		endcase
		sb_rdata = {32{dma_hit}} & sb_rdata_raw;
	end

`ifdef SYNTH_KINTEX_ULTRASCALE
	/* 8 nibble-sliced asymmetric SDP BRAMs (WPL*4b write, 4b read, DOA_REG=1). */
	wire lbuf_rd_en = st_act || have_full;
	wire [WS+1:0] lbuf_rd_addr = st_act ? {st_slot, st_w_n[WS-1:0]} : {full_s, {WS{1'b0}}};
	wire lbuf_wr_en = rd_rsp && s_busy[rsp_tag[1:0]];
	wire [1:0] lbuf_wr_slot = rsp_tag[1:0];
	genvar g_ln;
	generate
		for (g_ln = 0; g_ln < 8; g_ln = g_ln + 1) begin : g_lbuf_nib
			(* ram_style = "block" *) reg [3:0] mem [0:4*WPL-1];
			reg [3:0] rd_q;
			reg [3:0] rd_do;
			integer li;
			initial rd_do = 4'd0;
			always @(posedge clk) begin
				if (lbuf_wr_en) begin
					for (li = 0; li < WPL; li = li + 1)
						mem[{lbuf_wr_slot, li[WS-1:0]}] <= rsp_rdata[li*32 + g_ln*4 +: 4];
				end
			end
			always @(posedge clk) begin
				if (lbuf_rd_en)
					rd_q <= mem[lbuf_rd_addr];
				if (st_act)
					rd_do <= rd_q;
			end
			assign lbuf_do[g_ln*4 +: 4] = rd_do;
		end
	endgenerate

	always @(posedge clk) begin
		x_rdata_r <= x_rdata;
		/* The captured word is word g_w_cap - 1 (mod WPL): a constant place per word. */
		for (k = 0; k < WPL; k = k + 1)
			if (g_cap_d1 && {{(32 - WS){1'b0}}, g_w_cap[WS-1:0]} == (k + 1) % WPL)
				wline[k*32 +: 32] <= x_rdata_r;
	end
`else
	/* Discrete 4-slot line buffers + word-first select for shallow st_word. */
	reg [LINE_BYTES*8-1:0] lbuf0, lbuf1, lbuf2, lbuf3;
	wire [31:0] lw0 = lbuf0[{st_w[WS-1:0], 5'd0} +: 32];
	wire [31:0] lw1 = lbuf1[{st_w[WS-1:0], 5'd0} +: 32];
	wire [31:0] lw2 = lbuf2[{st_w[WS-1:0], 5'd0} +: 32];
	wire [31:0] lw3 = lbuf3[{st_w[WS-1:0], 5'd0} +: 32];
	assign st_word = (st_slot == 2'd0) ? lw0 :
	                 (st_slot == 2'd1) ? lw1 :
	                 (st_slot == 2'd2) ? lw2 : lw3;

	always @(posedge clk) begin
		if (rd_rsp && s_busy[rsp_tag[1:0]]) begin
			case (rsp_tag[1:0])
			2'd0: lbuf0 <= rsp_rdata;
			2'd1: lbuf1 <= rsp_rdata;
			2'd2: lbuf2 <= rsp_rdata;
			2'd3: lbuf3 <= rsp_rdata;
			endcase
		end
		x_rdata_r <= x_rdata;
		/* The captured word is word g_w_cap - 1 (mod WPL): a constant place per word. */
		for (k = 0; k < WPL; k = k + 1)
			if (g_cap_d1 && {{(32 - WS){1'b0}}, g_w_cap[WS-1:0]} == (k + 1) % WPL)
				wline[k*32 +: 32] <= x_rdata_r;
	end
`endif

	wire [63:0] dma_amb_ext = {dma_amb_hi, dma_amb};
	wire [63:0] ld_paddr_ext = {32'd0, ld_paddr};

	wire xa_inc_en   = st_act || g_en;
	wire wr_step_en  = is_write_r && req_ready;
	wire j_step_en   = rd_issue || wr_step_en;
	wire go_idle_ld  = is_idle_r && ld_pend;
	wire go_idle_req = go;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
			is_idle_r <= 1'b1;
			is_read_r <= 1'b0;
			is_gather_r <= 1'b0;
			is_write_r <= 1'b0;
			dma_amb <= 32'd0;
			dma_amb_hi <= 32'd0;
			dma_mem <= 32'd0;
			err <= 1'b0;
			wr_out <= 8'd0;
			ld_pend <= 1'b0;
			ld_job <= 1'b0;
			ld_done <= 1'b0;
			ld_error <= 1'b0;
			ld_pimem <= 1'b0;
			ld_paddr <= 32'd0;
			ld_pwords <= 32'd0;
			req_valid <= 1'b0;
			req_write <= 1'b0;
			req_line <= {(ADDR_W-LINE_SHIFT){1'b0}};
			req_tag <= 8'd0;
			j_imem <= 1'b0;
			j_line <= {LW{1'b0}};
			j_mem <= 32'd0;
			j_rem <= 32'd0;
			j_rem_nz_r <= 1'b0;
			j_rem_ge_wpl_r <= 1'b0;
			j_chk <= 1'b0;
			j_tbl <= 1'b0;
			j_slot <= 6'd0;
			j_nocache <= 1'b0;
			j_prot <= 1'b0;
			j_virt <= 1'b0;
			j_session <= 4'd0;
			s_busy <= 4'd0;
			s_full <= 4'd0;
			for (k = 0; k < 4; k = k + 1) begin
				s_dst[k]  <= 32'd0;
				s_nw[k]   <= {(WS + 1){1'b0}};
				s_nw_m1[k] <= {(WS + 1){1'b0}};
			end
			st_act <= 1'b0;
			st_slot <= 2'd0;
			st_w <= {(WS + 1){1'b0}};
			st_nw_m1_r <= {(WS + 1){1'b0}};
			st_wr_v_r <= 1'b0;
`ifndef SYNTH_KINTEX_ULTRASCALE
			st_wr_wdata_r <= 32'd0;
`endif
			x_port_addr_r <= 32'd0;
			x_addr_r <= 32'd0;
			g_w <= {(WS + 1){1'b0}};
			g_cap    <= 1'b0;
			g_cap_d1 <= 1'b0;
			g_w_cap  <= {(WS + 1){1'b0}};
		end else begin
			ld_done <= 1'b0;
			st_wr_v_r <= st_we;
`ifndef SYNTH_KINTEX_ULTRASCALE
			if (st_we)
				st_wr_wdata_r <= st_word;
`endif
			if (sb_we && sb_idx == W_AMB)
				dma_amb <= sb_wdata;
			if (sb_we && sb_idx == W_AMB_HI)
				dma_amb_hi <= sb_wdata;
			if (sb_we && sb_idx == W_MEM)
				dma_mem <= sb_wdata;
			if (ld_start) begin
				ld_pend <= 1'b1;
				ld_pimem <= ld_imem;
				ld_paddr <= ld_addr;
				ld_pwords <= ld_words;
			end else if (go_idle_ld) begin
				ld_pend <= 1'b0;
			end
			/* Write responses count down whenever they come. */
			if (wr_rsp && rsp_error)
				err <= 1'b1;
			else if (go_idle_req || go_idle_ld)
				err <= 1'b0;
			if (wr_inc || wr_dec)
				wr_out <= wr_out_n;
			if (req_valid && req_ready)
				req_valid <= 1'b0;
			else if (rd_issue || (is_gather_r && !err && !g_cap && !g_cap_d1 && g_w[WS] && wr_out != 8'hFF))
				req_valid <= 1'b1;
			/* Read side: responses and storing. */
			if (rd_rsp && s_busy[rsp_tag[1:0]]) begin
				if (rsp_error || err) begin
					err <= 1'b1;
					s_busy[rsp_tag[1:0]] <= 1'b0;
				end else begin
					s_full[rsp_tag[1:0]] <= 1'b1;
				end
			end
			if (st_act) begin
				if (st_w == st_nw_m1_r) begin	/* st_w is the last word */
					st_act <= 1'b0;
					s_busy[st_slot] <= 1'b0;
					s_full[st_slot] <= 1'b0;
				end
				st_w <= st_w_n;
			end else if (have_full) begin
				st_act <= 1'b1;
				st_slot <= full_s;
				st_nw_m1_r <= s_nw_m1_full;
				st_w <= {(WS + 1){1'b0}};
			end
			if (rd_issue) begin
				req_write <= 1'b0;
				req_line <= j_line;
				req_tag <= {6'd0, free_s};
				s_busy[free_s] <= 1'b1;
				s_dst[free_s] <= j_mem;
				s_nw[free_s] <= words_now;
				s_nw_m1[free_s] <= words_now_m1;
			end else if (is_gather_r && !err && !g_cap && !g_cap_d1 && g_w[WS] && wr_out != 8'hFF) begin
				req_write <= 1'b1;
				req_line <= j_line;
				req_tag <= 8'h80;
			end

			/* Flat x_addr_r and x_port_addr_r: xa_inc_en first for shallowest increment path. */
			if (xa_inc_en) begin
				x_addr_r <= x_addr_inc;
				x_port_addr_r <= st_act ? x_addr_r : x_addr_inc;
			end else if (have_full) begin
				x_addr_r <= s_dst_full;
			end else if (wr_step_en && j_rem != WPL) begin
				x_addr_r <= j_mem_n;
				x_port_addr_r <= j_mem_n;
			end else if (is_idle_r && !ld_pend) begin
				x_addr_r <= {dma_mem[31:LINE_SHIFT], {LINE_SHIFT{1'b0}}};
				x_port_addr_r <= {dma_mem[31:LINE_SHIFT], {LINE_SHIFT{1'b0}}};
			end

			/* Flat j_line / j_mem / j_rem: j_step_en first, direct S_IDLE preload without sb_idx/sb_wdata. */
			if (j_step_en) begin
				j_line <= j_line_n;
				j_mem <= j_mem_n;
				j_rem <= j_rem_n;
				j_rem_nz_r <= j_rem_n_nz;
				j_rem_ge_wpl_r <= j_rem_n_ge_wpl;
			end else begin
				if (is_idle_r && !ld_pend) begin
					j_line <= dma_amb_ext[ADDR_W-1:LINE_SHIFT];
					j_mem <= {dma_mem[31:LINE_SHIFT], {LINE_SHIFT{1'b0}}};
					j_rem <= {{(16 - WS){1'b0}}, sb_wdata[15:0], {WS{1'b0}}};
				end else if (go_idle_ld) begin
					j_line <= ld_paddr_ext[ADDR_W-1:LINE_SHIFT];
					j_mem <= 32'd0;
					j_rem <= ld_pwords;
				end
				if (go_idle_req) begin
					j_rem_nz_r <= 1'b1;
					j_rem_ge_wpl_r <= 1'b1;
				end else if (go_idle_ld) begin
					j_rem_nz_r <= (ld_pwords != 32'd0);
					j_rem_ge_wpl_r <= (|ld_pwords[31:WS]);
				end
			end

			/* Write side: gather WPL words, then the request. */
			g_cap    <= g_en;
			g_cap_d1 <= g_cap;
			g_w_cap  <= g_w;
			if (g_en)
				g_w <= g_w_n;
			else if (go_idle_req || wr_step_en)
				g_w <= {(WS + 1){1'b0}};

			case (state)
			S_IDLE:
				if (go) begin
					j_imem <= 1'b0;
`ifdef MUT_CPPROT_DMACHK
					j_chk <= 1'b0;
`else
					j_chk <= sb_wdata[17] && dma_slot != 6'd0;
`endif
					j_tbl <= sb_wdata[18];
					j_slot <= dma_slot;
					j_nocache <= sb_wdata[19];
					j_prot <= sb_wdata[20];
					j_virt <= sb_wdata[21];
					j_session <= sb_wdata[25:22];
					state <= sb_wdata[16] ? S_GATHER : S_READ;
					is_idle_r <= 1'b0;
					is_read_r <= !sb_wdata[16];
					is_gather_r <= sb_wdata[16];
				end else if (ld_pend) begin
					ld_job <= 1'b1;
					j_chk <= 1'b0;
					j_tbl <= 1'b0;
					j_slot <= 6'd0;
					j_nocache <= 1'b0;
					j_prot <= 1'b0;
					j_virt <= 1'b0;
					j_session <= 4'd0;
					j_imem <= ld_pimem;
					state <= S_READ;
					is_idle_r <= 1'b0;
					is_read_r <= 1'b1;
					is_gather_r <= 1'b0;
				end
			S_READ:
				/* Done when nothing is left to request, in flight or to store. */
				if ((!j_rem_nz_r || err) && !req_valid && s_busy == 4'd0 && !rd_issue && !st_wr_v_r) begin
					state <= S_IDLE;
					is_idle_r <= 1'b1;
					is_read_r <= 1'b0;
					if (ld_job) begin
						ld_job <= 1'b0;
						ld_done <= 1'b1;
						ld_error <= err;
					end
				end
			S_GATHER:
				if (err) begin
					state <= S_IDLE;
					is_idle_r <= 1'b1;
					is_gather_r <= 1'b0;
				end else if (!g_cap && !g_cap_d1 && g_w[WS] && wr_out != 8'hFF) begin
					state <= S_WRITE;
					is_gather_r <= 1'b0;
					is_write_r <= 1'b1;
				end
			default:	/* S_WRITE */
				if (req_ready) begin
					state <= (j_rem == WPL) ? S_IDLE : S_GATHER;
					is_idle_r <= (j_rem == WPL);
					is_gather_r <= (j_rem != WPL);
					is_write_r <= 1'b0;
				end
			endcase
		end
	end

	wire unused_ok = &{1'b0,
`ifndef SYNTH_KINTEX_ULTRASCALE
		jl_res[47:LW],
`endif
		rsp_tag[7:2], dma_mem[LINE_SHIFT-1:0], dma_amb[LINE_SHIFT-1:0],
		ld_paddr[LINE_SHIFT-1:0], ar_co, unused_wnm1_bo};
endmodule

`default_nettype wire
`endif
