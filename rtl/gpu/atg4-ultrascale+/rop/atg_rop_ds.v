/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_ds: ROP depth and stencil: reads the depth/stencil line of the
 * quad (DS_BASE/STRIDE, D32F or D24S8), tests (DEPTH func, STENCIL_*
 * front/back), updates and writes it back, and passes the surviving lanes.
 *
 * Each (lane, sample) entry is tested by atg_rop_dtest (CAPS[30]: depth
 * bounds, the stencil test and ops with the quad's facing, the depth test
 * of D16, D24S8 and D32F; the written bytes from its byte enables).  One
 * quad at a time: per row with covered lanes, read the line, test its
 * entries, write the changed bytes and wait for the write's response, so
 * the next quad reads what this one wrote.  D16 pixels are 2 bytes (sample
 * s of pixel x at byte 2 (S x + s) of the row), the others 4.  Quads with no lane are dropped.  The direct
 * path's quads (q_dbg) get DEBUG_COLOR as fp32 c/255.
 *
 * Multisampling (MS_CTRL[3:0] = 2, docs/ghci.md section 12.11): the
 * samples of a pixel are consecutive words (sample s of pixel x at word
 * 4 x + s of the row), so a quad's row is one line still; the test runs
 * per sample of the row's lanes (8 entries; 2 with one sample), each with
 * its own depth (q_sdepth), and the surviving samples go on (d_smask).
 * Beats (CAPS[30]): a quad comes as one beat per colour attachment
 * (q_beat = {rt, nocol, first}); the first beat is tested and written,
 * the later ones go on with its surviving samples without a memory access
 * (dropped with it).  A beat without colour goes on too (atg_rop counts
 * the first beats' samples for occlusion queries; atg_rop_wb drops it).
 * See spec/gpu/rop/atg_rop_ds.md.
 */

`timescale 1ns / 1ps
`default_nettype none


module atg_rop_ds #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter STENCIL = 0,	/* Stencil present (ROP_STENCIL) */
	parameter MAX_FB_LAYERS = 1,
	parameter ENABLE_DEPTH_BOUNDS = 0,
	parameter ENABLE_EARLY_DS = 1,
	parameter ENABLE_DEPTH32F = 1,
	parameter ENABLE_DEPTH24_S8 = 1,
	parameter ENABLE_DEPTH16 = 1,
	parameter ENABLE_MSAA = 1,
	parameter HAS_DS_CACHE = 1,
	parameter ENABLE_DS_PREFETCH = 0
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	input wire up_busy,
	input wire flush_hint,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	/* From atg_rop_ms */
	input wire q_valid,
	output wire q_ready,
	input wire [31:0] q_xy,
	input wire [15:0] q_smask,	/* bit 4 l + s: sample s of lane l */
	input wire [511:0] q_color,
	input wire [511:0] q_color1,
	input wire [511:0] q_sdepth,	/* sample s of lane l at 32 (4 l + s) */
	input wire q_dbg,
	input wire q_front,	/* front facing (CAPS[30]; the direct path: 1) */
	input wire [4:0] q_beat,	/* {rt[2:0], nocol, first} */
	input wire [11:0] q_layer,
	/* Early-DS request/response (from/to atg_rx_frag) */
	input wire eds_req_valid,
	output wire eds_req_ready,
	input wire [31:0] eds_req_xy,
	input wire [15:0] eds_req_smask,
	input wire [511:0] eds_req_sdepth,
	input wire eds_req_front,
	input wire [11:0] eds_req_layer,
	output wire eds_rsp_valid,
	output wire [15:0] eds_rsp_smask,
	/* To atg_rop_wb */
	output wire d_valid,
	input wire d_ready,
	output wire [31:0] d_xy,
	output wire [15:0] d_smask,
	output wire [511:0] d_color,
	output wire [511:0] d_color1,
	output wire [4:0] d_beat,
	output wire [11:0] d_layer,
	output wire d_occ_skip,
	output wire busy,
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
	localparam integer LA_W = ADDR_W - LINE_SHIFT;

	wire c_req_valid, c_req_ready, c_req_write;
	wire [LA_W-1:0] c_req_line;
	wire [LINE_BYTES-1:0] c_req_be;
	wire [LINE_BYTES*8-1:0] c_req_wdata;
	wire [7:0] c_req_tag;
	wire c_rsp_valid, c_rsp_write, c_rsp_error;
	wire [7:0] c_rsp_tag;
	wire [LINE_BYTES*8-1:0] c_rsp_rdata;
	wire [LA_W-1:0] pair_l0_w, pair_l1_w;
	wire [1:0] pair_row_nz_w;
	wire pair_row_sel_w, ds_st_we_w, ds_core_busy_w, core_busy_w;

	atg_rop_ds_core #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.STENCIL(STENCIL), .MAX_FB_LAYERS(MAX_FB_LAYERS),
		.ENABLE_DEPTH_BOUNDS(ENABLE_DEPTH_BOUNDS), .ENABLE_EARLY_DS(ENABLE_EARLY_DS),
		.ENABLE_DEPTH32F(ENABLE_DEPTH32F), .ENABLE_DEPTH24_S8(ENABLE_DEPTH24_S8),
		.ENABLE_DEPTH16(ENABLE_DEPTH16), .ENABLE_MSAA(ENABLE_MSAA)
	) u_core (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.q_valid(q_valid), .q_ready(q_ready), .q_xy(q_xy), .q_smask(q_smask),
		.q_color(q_color), .q_color1(q_color1), .q_sdepth(q_sdepth),
		.q_dbg(q_dbg), .q_front(q_front), .q_beat(q_beat), .q_layer(q_layer),
		.eds_req_valid(eds_req_valid), .eds_req_ready(eds_req_ready),
		.eds_req_xy(eds_req_xy), .eds_req_smask(eds_req_smask),
		.eds_req_sdepth(eds_req_sdepth), .eds_req_front(eds_req_front), .eds_req_layer(eds_req_layer),
		.eds_rsp_valid(eds_rsp_valid), .eds_rsp_smask(eds_rsp_smask),
		.d_valid(d_valid), .d_ready(d_ready), .d_xy(d_xy), .d_smask(d_smask),
		.d_color(d_color), .d_color1(d_color1), .d_beat(d_beat), .d_layer(d_layer),
		.d_occ_skip(d_occ_skip), .busy(core_busy_w),
		.req_valid(c_req_valid), .req_ready(c_req_ready), .req_write(c_req_write),
		.req_line(c_req_line), .req_be(c_req_be), .req_wdata(c_req_wdata), .req_tag(c_req_tag),
		.rsp_valid(c_rsp_valid), .rsp_write(c_rsp_write), .rsp_tag(c_rsp_tag),
		.rsp_rdata(c_rsp_rdata), .rsp_error(c_rsp_error),
		.pair_l0_o(pair_l0_w), .pair_l1_o(pair_l1_w),
		.pair_row_nz_o(pair_row_nz_w), .pair_row_sel_o(pair_row_sel_w),
		.ds_st_we_o(ds_st_we_w), .ds_core_busy_o(ds_core_busy_w)
	);

	generate
	if (HAS_DS_CACHE != 0) begin : g_dcache
		wire cache_busy_w;
		atg_rop_dcache #(
			.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.ENABLE_PREFETCH(ENABLE_DS_PREFETCH)
		) u_dcache (
			.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
			.up_busy(up_busy), .flush_hint(flush_hint),
			.ds_core_busy(ds_core_busy_w), .ds_st_we(ds_st_we_w),
			.pair_l0(pair_l0_w), .pair_l1(pair_l1_w),
			.pair_row_nz(pair_row_nz_w), .pair_row_sel(pair_row_sel_w),
			.c_req_valid(c_req_valid), .c_req_ready(c_req_ready), .c_req_write(c_req_write),
			.c_req_line(c_req_line), .c_req_be(c_req_be), .c_req_wdata(c_req_wdata),
			.c_rsp_valid(c_rsp_valid), .c_rsp_write(c_rsp_write),
			.c_rsp_rdata(c_rsp_rdata), .c_rsp_error(c_rsp_error),
			.m_req_valid(req_valid), .m_req_ready(req_ready), .m_req_write(req_write),
			.m_req_line(req_line), .m_req_be(req_be), .m_req_wdata(req_wdata), .m_req_tag(req_tag),
			.m_rsp_valid(rsp_valid), .m_rsp_write(rsp_write), .m_rsp_tag(rsp_tag),
			.m_rsp_rdata(rsp_rdata), .m_rsp_error(rsp_error),
			.cache_busy(cache_busy_w)
		);
		assign c_rsp_tag = 8'd0;
		assign busy = core_busy_w || cache_busy_w;
		wire unused_dc_w = &{1'b0, c_req_tag};
	end else begin : g_no_dcache
		assign req_valid   = c_req_valid;
		assign c_req_ready = req_ready;
		assign req_write   = c_req_write;
		assign req_line    = c_req_line;
		assign req_be      = c_req_be;
		assign req_wdata   = c_req_wdata;
		assign req_tag     = c_req_tag;
		assign c_rsp_valid = rsp_valid;
		assign c_rsp_write = rsp_write;
		assign c_rsp_tag   = rsp_tag;
		assign c_rsp_rdata = rsp_rdata;
		assign c_rsp_error = rsp_error;
		assign busy        = core_busy_w;
		wire unused_nodc_w = &{1'b0, up_busy, flush_hint, pair_l0_w, pair_l1_w,
			pair_row_nz_w, pair_row_sel_w, ds_st_we_w, ds_core_busy_w, ENABLE_DS_PREFETCH[0]};
	end
	endgenerate
endmodule

module atg_rop_ds_core #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter STENCIL = 0,	/* Stencil present (ROP_STENCIL) */
	parameter MAX_FB_LAYERS = 1,
	parameter ENABLE_DEPTH_BOUNDS = 0,
	parameter ENABLE_EARLY_DS = 1,
	parameter ENABLE_DEPTH32F = 1,
	parameter ENABLE_DEPTH24_S8 = 1,
	parameter ENABLE_DEPTH16 = 1,
	parameter ENABLE_MSAA = 1
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	/* From atg_rop_ms */
	input wire q_valid,
	output wire q_ready,
	input wire [31:0] q_xy,
	input wire [15:0] q_smask,	/* bit 4 l + s: sample s of lane l */
	input wire [511:0] q_color,
	input wire [511:0] q_color1,
	input wire [511:0] q_sdepth,	/* sample s of lane l at 32 (4 l + s) */
	input wire q_dbg,
	input wire q_front,	/* front facing (CAPS[30]; the direct path: 1) */
	input wire [4:0] q_beat,	/* {rt[2:0], nocol, first} */
	input wire [11:0] q_layer,
	/* Early-DS request/response (from/to atg_rx_frag) */
	input wire eds_req_valid,
	output wire eds_req_ready,
	input wire [31:0] eds_req_xy,
	input wire [15:0] eds_req_smask,
	input wire [511:0] eds_req_sdepth,
	input wire eds_req_front,
	input wire [11:0] eds_req_layer,
	output reg eds_rsp_valid,
	output reg [15:0] eds_rsp_smask,
	/* To atg_rop_wb */
	output reg d_valid,
	input wire d_ready,
	 output reg [31:0] d_xy,
	output reg [15:0] d_smask,
	output wire [511:0] d_color,
	output wire [511:0] d_color1,
	output reg [4:0] d_beat,
	output reg [11:0] d_layer,
	output wire d_occ_skip,
	output wire busy,
	/* AMB client port (design §4.1) */
	output reg req_valid,
	input wire req_ready,
	output reg req_write,
	output reg [ADDR_W-LINE_SHIFT-1:0] req_line,
	output reg [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error,
	/* Pair cache metadata outputs */
	output reg [ADDR_W-LINE_SHIFT-1:0] pair_l0_o,
	output reg [ADDR_W-LINE_SHIFT-1:0] pair_l1_o,
	output wire [1:0] pair_row_nz_o,
	output wire pair_row_sel_o,
	output wire ds_st_we_o,
	output wire ds_core_busy_o
);
	`include "atg_rop_unorm8.vh"
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	localparam [8:0] S_EARLY_Z_CTRL    = 9'h02C;
	localparam [8:0] S_DS_LAYER_STRIDE = 9'h06F;

`ifdef SYNTH_KINTEX7
	wire rst_sync = !rst_n;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire rst_sync = !rst_n;
`endif

	/* Distributed ROM for unorm8 conversion to avoid BRAM inference */
	(* rom_style = "distributed" *) reg [31:0] rom_unorm8 [0:255];
	integer r_u8_i;
	initial begin
		for (r_u8_i = 0; r_u8_i < 256; r_u8_i = r_u8_i + 1)
			rom_unorm8[r_u8_i] = atg_rop_unorm8(r_u8_i[7:0]);
	end

	localparam WPL = LINE_BYTES / 4;	/* words per line */
	localparam WB = LINE_SHIFT - 2;	/* word index bits */

	/* STATE: DEBUG_COLOR 0x05C, DS_BASE 0x074, DS_STRIDE 0x075, DEPTH 0x076,
	 * STENCIL_FRONT, _OPS, _BACK 0x077-0x079, DEPTH_BOUNDS_MIN, _MAX 0x08B,
	 * 0x08C. */
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [31:0] dbg_color_lo, dbg_color_hi;
	reg [31:0] ds_base, bmin, bmax;
	reg [31:0] ds_base_hi;
	reg [31:0] ds_layer_stride;
	reg fs_force_early_tests;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ds_base_hi <= 32'd0;
			ds_layer_stride <= 32'd0;
			fs_force_early_tests <= 1'b0;
		end else begin
			if (st_we && (st_idx == GHCI_S_DS_BASE_HI)) ds_base_hi <= st_wdata;
			if (st_we && (st_idx == S_DS_LAYER_STRIDE)) ds_layer_stride <= st_wdata;
			if (st_we && (st_idx == S_EARLY_Z_CTRL)) fs_force_early_tests <= st_wdata[0];
		end
	end
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [31:0] ds_stride_mul, ds_stride_mul_b, ds_stride_add;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [15:0] ds_stride_mul_pp8;
	reg [9:0] depth;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [17:0] depth_d24_rep;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [23:0] d16_buf;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [11:0] d16_slo;
`ifdef SYNTH_KINTEX7
	/* Kintex-7 and UltraScale decode the depth format from depth[7:5] in atg_rop_ds_eval_s2b. */
	wire [5:0] d24_rep_bus = 6'd0, d32_rep_bus = 6'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [5:0] d24_rep_bus = 6'd0, d32_rep_bus = 6'd0;
`else
	
	reg [5:0] d24_rep_bus, d32_rep_bus;
`endif
	reg [26:0] sfront, sback;
	reg [24:0] sops;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [6:0] ms4_rep;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [6:0] ms2_rep;

`ifdef SYNTH_KINTEX7
	wire we_sfront_raw = st_we && (st_idx == GHCI_S_STENCIL_FRONT);
	wire we_sback_raw  = st_we && (st_idx == GHCI_S_STENCIL_BACK);
	wire we_sops_raw   = st_we && (st_idx == GHCI_S_STENCIL_OPS);
	wire we_bmin_raw   = st_we && (st_idx == GHCI_S_DEPTH_BOUNDS_MIN);
	wire we_bmax_raw   = st_we && (st_idx == GHCI_S_DEPTH_BOUNDS_MAX);
	wire we_dbg_raw    = st_we && (st_idx == GHCI_S_DEBUG_COLOR);
	wire we_base_raw   = st_we && (st_idx == GHCI_S_DS_BASE);
	wire we_stride_raw = st_we && (st_idx == GHCI_S_DS_STRIDE);
	wire we_depth_raw  = st_we && (st_idx == GHCI_S_DEPTH);
	wire we_ms_raw     = st_we && (st_idx == GHCI_S_MS_CTRL);

	wire [1:0] we_sfront_b, we_sback_b, we_sops_b, we_bmin_b, we_bmax_b, we_base_b, we_depth_b;
	wire [3:0] we_dbg_b, we_stride_b;
	wire we_ms_b;
	genvar g_st_b;
	generate
	for (g_st_b = 0; g_st_b < 2; g_st_b = g_st_b + 1) begin : g_st_we2
		LUT1 #(.INIT(2'h2)) u_sf (.I0(we_sfront_raw), .O(we_sfront_b[g_st_b]));
		LUT1 #(.INIT(2'h2)) u_sb (.I0(we_sback_raw),  .O(we_sback_b[g_st_b]));
		LUT1 #(.INIT(2'h2)) u_so (.I0(we_sops_raw),   .O(we_sops_b[g_st_b]));
		LUT1 #(.INIT(2'h2)) u_bn (.I0(we_bmin_raw),   .O(we_bmin_b[g_st_b]));
		LUT1 #(.INIT(2'h2)) u_bx (.I0(we_bmax_raw),   .O(we_bmax_b[g_st_b]));
		LUT1 #(.INIT(2'h2)) u_bs (.I0(we_base_raw),   .O(we_base_b[g_st_b]));
	end
	for (g_st_b = 0; g_st_b < 4; g_st_b = g_st_b + 1) begin : g_st_we4
		LUT1 #(.INIT(2'h2)) u_db (.I0(we_dbg_raw),    .O(we_dbg_b[g_st_b]));
		LUT1 #(.INIT(2'h2)) u_st (.I0(we_stride_raw), .O(we_stride_b[g_st_b]));
	end
	endgenerate
	LUT1 #(.INIT(2'h2)) u_dp0 (.I0(we_depth_raw), .O(we_depth_b[0]));
	LUT1 #(.INIT(2'h2)) u_dp1 (.I0(we_depth_raw), .O(we_depth_b[1]));
	LUT1 #(.INIT(2'h2)) u_ms (.I0(we_ms_raw),    .O(we_ms_b));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ms4_rep <= 7'd0;
			ms2_rep <= 7'd0;
			dbg_color_lo <= 32'd0;
			dbg_color_hi <= 32'd0;
			ds_base <= 32'd0;
			ds_stride_mul <= 32'd0;
			ds_stride_add <= 32'd0;
			depth <= 10'd0;
			depth_d24_rep <= 18'd0;
			d16_buf <= 24'd0;
			sfront <= 27'd0;
			sback <= 27'd0;
			sops <= 25'd0;
			bmin <= 32'd0;
			bmax <= 32'd0;
		end else begin
			if (we_sfront_b[0]) sfront[13:0]  <= st_wdata[13:0];
			if (we_sfront_b[1]) sfront[26:14] <= st_wdata[26:14];
			if (we_sback_b[0])  sback[13:0]   <= st_wdata[13:0];
			if (we_sback_b[1])  sback[26:14]  <= st_wdata[26:14];
			if (we_sops_b[0])   sops[12:0]    <= st_wdata[12:0];
			if (we_sops_b[1])   sops[24:13]   <= st_wdata[24:13];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bmin_b[0]) bmin[15:0]  <= st_wdata[15:0];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bmin_b[1]) bmin[31:16] <= st_wdata[31:16];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bmax_b[0]) bmax[15:0]  <= st_wdata[15:0];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bmax_b[1]) bmax[31:16] <= st_wdata[31:16];
			if (we_dbg_b[0])    dbg_color_lo[15:0]  <= st_wdata[15:0];
			if (we_dbg_b[1])    dbg_color_lo[31:16] <= st_wdata[31:16];
			if (we_dbg_b[2])    dbg_color_hi[15:0]  <= st_wdata[15:0];
			if (we_dbg_b[3])    dbg_color_hi[31:16] <= st_wdata[31:16];
			if (we_base_b[0])   ds_base[15:0]  <= st_wdata[15:0];
			if (we_base_b[1])   ds_base[31:16] <= st_wdata[31:16];
			if (we_stride_b[0]) ds_stride_mul[15:0]  <= st_wdata[15:0];
			if (we_stride_b[1]) ds_stride_mul[31:16] <= st_wdata[31:16];
			if (we_stride_b[2]) ds_stride_add[15:0]  <= st_wdata[15:0];
			if (we_stride_b[3]) ds_stride_add[31:16] <= st_wdata[31:16];
			if (we_depth_b[0]) begin
				depth <= st_wdata[9:0];
				d16_buf[5:0] <= {6{(ENABLE_DEPTH16 != 0) && (st_wdata[7:5] == 3'b100)}};
			end
			if (we_depth_b[1]) begin
				depth_d24_rep <= {18{(ENABLE_DEPTH_BOUNDS != 0) && (st_wdata[7:5] == 3'b001)}};
				d16_buf[23:11] <= {13{(ENABLE_DEPTH16 != 0) && (st_wdata[7:5] == 3'b100)}};
				d16_buf[10:6] <= {5{(ENABLE_DEPTH16 != 0) && (st_wdata[7:5] == 3'b100)}};
			end
			if (we_ms_b) begin
				ms4_rep <= {7{(ENABLE_MSAA != 0) && ((st_wdata[3:0] == 4'd1) || (st_wdata[3:0] == 4'd2))}};
				ms2_rep <= {7{(ENABLE_MSAA != 0) && (st_wdata[3:0] == 4'd1)}};
			end
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	wire we_sfront_raw = st_we && (st_idx == GHCI_S_STENCIL_FRONT);
	wire we_sback_raw  = st_we && (st_idx == GHCI_S_STENCIL_BACK);
	wire we_sops_raw   = st_we && (st_idx == GHCI_S_STENCIL_OPS);
	wire we_bmin_raw   = st_we && (st_idx == GHCI_S_DEPTH_BOUNDS_MIN);
	wire we_bmax_raw   = st_we && (st_idx == GHCI_S_DEPTH_BOUNDS_MAX);
	wire we_dbg_raw    = st_we && (st_idx == GHCI_S_DEBUG_COLOR);
	wire we_base_raw   = st_we && (st_idx == GHCI_S_DS_BASE);
	wire we_stride_raw = st_we && (st_idx == GHCI_S_DS_STRIDE);
	wire we_depth_raw  = st_we && (st_idx == GHCI_S_DEPTH);
	wire we_ms_raw     = st_we && (st_idx == GHCI_S_MS_CTRL);

	wire [1:0] we_sfront_b, we_sback_b, we_sops_b, we_bmin_b, we_bmax_b, we_base_b, we_depth_b;
	wire [3:0] we_dbg_b, we_stride_b;
	wire we_ms_b;
	genvar g_st_b;
	generate
	for (g_st_b = 0; g_st_b < 2; g_st_b = g_st_b + 1) begin : g_st_we2
		assign we_sfront_b[g_st_b] = we_sfront_raw;
		assign we_sback_b[g_st_b] = we_sback_raw;
		assign we_sops_b[g_st_b] = we_sops_raw;
		assign we_bmin_b[g_st_b] = we_bmin_raw;
		assign we_bmax_b[g_st_b] = we_bmax_raw;
		assign we_base_b[g_st_b] = we_base_raw;
	end
	for (g_st_b = 0; g_st_b < 4; g_st_b = g_st_b + 1) begin : g_st_we4
		assign we_dbg_b[g_st_b] = we_dbg_raw;
		assign we_stride_b[g_st_b] = we_stride_raw;
	end
	endgenerate
	assign we_depth_b[0] = we_depth_raw;
	assign we_depth_b[1] = we_depth_raw;
	assign we_ms_b = we_ms_raw;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ms4_rep <= 7'd0;
			ms2_rep <= 7'd0;
			dbg_color_lo <= 32'd0;
			dbg_color_hi <= 32'd0;
			ds_base <= 32'd0;
			ds_stride_mul <= 32'd0;
			ds_stride_add <= 32'd0;
			depth <= 10'd0;
			depth_d24_rep <= 18'd0;
			d16_buf <= 24'd0;
			sfront <= 27'd0;
			sback <= 27'd0;
			sops <= 25'd0;
			bmin <= 32'd0;
			bmax <= 32'd0;
		end else begin
			if (we_sfront_b[0]) sfront[13:0]  <= st_wdata[13:0];
			if (we_sfront_b[1]) sfront[26:14] <= st_wdata[26:14];
			if (we_sback_b[0])  sback[13:0]   <= st_wdata[13:0];
			if (we_sback_b[1])  sback[26:14]  <= st_wdata[26:14];
			if (we_sops_b[0])   sops[12:0]    <= st_wdata[12:0];
			if (we_sops_b[1])   sops[24:13]   <= st_wdata[24:13];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bmin_b[0]) bmin[15:0]  <= st_wdata[15:0];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bmin_b[1]) bmin[31:16] <= st_wdata[31:16];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bmax_b[0]) bmax[15:0]  <= st_wdata[15:0];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bmax_b[1]) bmax[31:16] <= st_wdata[31:16];
			if (we_dbg_b[0])    dbg_color_lo[15:0]  <= st_wdata[15:0];
			if (we_dbg_b[1])    dbg_color_lo[31:16] <= st_wdata[31:16];
			if (we_dbg_b[2])    dbg_color_hi[15:0]  <= st_wdata[15:0];
			if (we_dbg_b[3])    dbg_color_hi[31:16] <= st_wdata[31:16];
			if (we_base_b[0])   ds_base[15:0]  <= st_wdata[15:0];
			if (we_base_b[1])   ds_base[31:16] <= st_wdata[31:16];
			if (we_stride_b[0]) ds_stride_mul[15:0]  <= st_wdata[15:0];
			if (we_stride_b[1]) ds_stride_mul[31:16] <= st_wdata[31:16];
			if (we_stride_b[2]) ds_stride_add[15:0]  <= st_wdata[15:0];
			if (we_stride_b[3]) ds_stride_add[31:16] <= st_wdata[31:16];
			if (we_depth_b[0]) begin
				depth <= st_wdata[9:0];
				d16_buf[5:0] <= {6{(ENABLE_DEPTH16 != 0) && (st_wdata[7:5] == 3'b100)}};
			end
			if (we_depth_b[1]) begin
				depth_d24_rep <= {18{(ENABLE_DEPTH_BOUNDS != 0) && (st_wdata[7:5] == 3'b001)}};
				d16_buf[10:6] <= {5{(ENABLE_DEPTH16 != 0) && (st_wdata[7:5] == 3'b100)}};
				d16_buf[23:11] <= {13{(ENABLE_DEPTH16 != 0) && (st_wdata[7:5] == 3'b100)}};
			end
			if (we_ms_b) begin
				ms4_rep <= {7{(ENABLE_MSAA != 0) && ((st_wdata[3:0] == 4'd1) || (st_wdata[3:0] == 4'd2))}};
				ms2_rep <= {7{(ENABLE_MSAA != 0) && (st_wdata[3:0] == 4'd1)}};
			end
		end
	end
`else
	reg [31:0] st_wdata_d1;
	reg [2:0] st_wdata_d1_dp;
	reg [3:0] we_sf_r, we_sb_r, we_so_r, we_bn_r, we_bx_r;
	reg [3:0] we_dlo_r, we_dhi_r, we_bs_r, we_sm_r, we_smb_r, we_smp_r, we_sa_r;
	reg [9:0] we_dp_r;
	reg we_ms_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			we_sf_r  <= 4'd0; we_sb_r  <= 4'd0; we_so_r  <= 4'd0;
			we_bn_r  <= 4'd0; we_bx_r  <= 4'd0; we_dlo_r <= 4'd0;
			we_dhi_r <= 4'd0; we_bs_r  <= 4'd0; we_sm_r  <= 4'd0;
			we_smb_r <= 4'd0; we_smp_r <= 4'd0;
			we_sa_r  <= 4'd0; we_dp_r  <= 10'd0; we_ms_r <= 1'b0;
		end else begin
			we_sf_r  <= {4{st_we && (st_idx == GHCI_S_STENCIL_FRONT)}};
			we_sb_r  <= {4{st_we && (st_idx == GHCI_S_STENCIL_BACK)}};
			we_so_r  <= {4{st_we && (st_idx == GHCI_S_STENCIL_OPS)}};
			we_bn_r  <= {4{st_we && (st_idx == GHCI_S_DEPTH_BOUNDS_MIN)}};
			we_bx_r  <= {4{st_we && (st_idx == GHCI_S_DEPTH_BOUNDS_MAX)}};
			we_dlo_r <= {4{st_we && (st_idx == GHCI_S_DEBUG_COLOR)}};
			we_dhi_r <= {4{st_we && (st_idx == GHCI_S_DEBUG_COLOR)}};
			we_bs_r  <= {4{st_we && (st_idx == GHCI_S_DS_BASE)}};
			we_sm_r  <= {4{st_we && (st_idx == GHCI_S_DS_STRIDE)}};
			we_smb_r <= {4{st_we && (st_idx == GHCI_S_DS_STRIDE)}};
			we_smp_r <= {4{st_we && (st_idx == GHCI_S_DS_STRIDE)}};
			we_sa_r  <= {4{st_we && (st_idx == GHCI_S_DS_STRIDE)}};
			we_dp_r  <= {10{st_we && (st_idx == GHCI_S_DEPTH)}};
			we_ms_r  <= st_we && (st_idx == GHCI_S_MS_CTRL);
		end
	end
	always @(posedge clk) begin
		st_wdata_d1 <= st_wdata;
		st_wdata_d1_dp <= st_wdata[7:5];
	end
	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			ms4_rep <= 7'd0;
			ms2_rep <= 7'd0;
			dbg_color_lo <= 32'd0;
			dbg_color_hi <= 32'd0;
			ds_base <= 32'd0;
			ds_stride_mul <= 32'd0;
			ds_stride_mul_b <= 32'd0;
			ds_stride_mul_pp8 <= 16'd0;
			ds_stride_add <= 32'd0;
			depth <= 10'd0;
			depth_d24_rep <= 18'd0;
			d16_buf <= 24'd0;
			d16_slo <= 12'd0;
			d24_rep_bus <= 6'd0;
			d32_rep_bus <= 6'd0;
			sfront <= 27'd0;
			sback <= 27'd0;
			sops <= 25'd0;
			bmin <= 32'd0;
			bmax <= 32'd0;
		end else begin
			if (we_sf_r[0]) sfront[7:0]   <= st_wdata_d1[7:0];
			if (we_sf_r[1]) sfront[15:8]  <= st_wdata_d1[15:8];
			if (we_sf_r[2]) sfront[23:16] <= st_wdata_d1[23:16];
			if (we_sf_r[3]) sfront[26:24] <= st_wdata_d1[26:24];
			if (we_sb_r[0]) sback[7:0]    <= st_wdata_d1[7:0];
			if (we_sb_r[1]) sback[15:8]   <= st_wdata_d1[15:8];
			if (we_sb_r[2]) sback[23:16]  <= st_wdata_d1[23:16];
			if (we_sb_r[3]) sback[26:24]  <= st_wdata_d1[26:24];
			if (we_so_r[0]) sops[7:0]     <= st_wdata_d1[7:0];
			if (we_so_r[1]) sops[15:8]    <= st_wdata_d1[15:8];
			if (we_so_r[2]) sops[23:16]   <= st_wdata_d1[23:16];
			if (we_so_r[3]) sops[24]      <= st_wdata_d1[24];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bn_r[0]) bmin[7:0]   <= st_wdata_d1[7:0];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bn_r[1]) bmin[15:8]  <= st_wdata_d1[15:8];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bn_r[2]) bmin[23:16] <= st_wdata_d1[23:16];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bn_r[3]) bmin[31:24] <= st_wdata_d1[31:24];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bx_r[0]) bmax[7:0]   <= st_wdata_d1[7:0];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bx_r[1]) bmax[15:8]  <= st_wdata_d1[15:8];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bx_r[2]) bmax[23:16] <= st_wdata_d1[23:16];
			if ((ENABLE_DEPTH_BOUNDS != 0) && we_bx_r[3]) bmax[31:24] <= st_wdata_d1[31:24];
			if (we_dlo_r[0]) dbg_color_lo[7:0]   <= st_wdata_d1[7:0];
			if (we_dlo_r[1]) dbg_color_lo[15:8]  <= st_wdata_d1[15:8];
			if (we_dlo_r[2]) dbg_color_lo[23:16] <= st_wdata_d1[23:16];
			if (we_dlo_r[3]) dbg_color_lo[31:24] <= st_wdata_d1[31:24];
			if (we_dhi_r[0]) dbg_color_hi[7:0]   <= st_wdata_d1[7:0];
			if (we_dhi_r[1]) dbg_color_hi[15:8]  <= st_wdata_d1[15:8];
			if (we_dhi_r[2]) dbg_color_hi[23:16] <= st_wdata_d1[23:16];
			if (we_dhi_r[3]) dbg_color_hi[31:24] <= st_wdata_d1[31:24];
			if (we_bs_r[0]) ds_base[7:0]         <= st_wdata_d1[7:0];
			if (we_bs_r[1]) ds_base[15:8]        <= st_wdata_d1[15:8];
			if (we_bs_r[2]) ds_base[23:16]       <= st_wdata_d1[23:16];
			if (we_bs_r[3]) ds_base[31:24]       <= st_wdata_d1[31:24];
			if (we_sm_r[0])  ds_stride_mul[7:0]       <= st_wdata_d1[7:0];
			if (we_sm_r[1])  ds_stride_mul[15:8]      <= st_wdata_d1[15:8];
			if (we_sm_r[2])  ds_stride_mul[23:16]     <= st_wdata_d1[23:16];
			if (we_sm_r[3])  ds_stride_mul[31:24]     <= st_wdata_d1[31:24];
			if (we_smb_r[0]) ds_stride_mul_b[7:0]     <= st_wdata_d1[7:0];
			if (we_smb_r[1]) ds_stride_mul_b[15:8]    <= st_wdata_d1[15:8];
			if (we_smb_r[2]) ds_stride_mul_b[23:16]   <= st_wdata_d1[23:16];
			if (we_smb_r[3]) ds_stride_mul_b[31:24]   <= st_wdata_d1[31:24];
			if (we_smp_r[0]) ds_stride_mul_pp8[7:0]   <= st_wdata_d1[7:0];
			if (we_smp_r[1]) ds_stride_mul_pp8[15:8]  <= st_wdata_d1[15:8];
			if (we_sa_r[0]) ds_stride_add[7:0]   <= st_wdata_d1[7:0];
			if (we_sa_r[1]) ds_stride_add[15:8]  <= st_wdata_d1[15:8];
			if (we_sa_r[2]) ds_stride_add[23:16] <= st_wdata_d1[23:16];
			if (we_sa_r[3]) ds_stride_add[31:24] <= st_wdata_d1[31:24];
			if (we_dp_r[0]) depth[7:0] <= st_wdata_d1[7:0];
			if (we_dp_r[1]) begin
				depth[9:8]  <= st_wdata_d1[9:8];
				d24_rep_bus <= {6{(ENABLE_DEPTH24_S8 != 0) && (st_wdata_d1_dp == 3'b001)}};
			end
			if (we_dp_r[2]) d32_rep_bus <= {6{(ENABLE_DEPTH32F != 0) && (st_wdata_d1_dp == 3'b010)}};
			if (we_dp_r[3]) depth_d24_rep[7:0]   <= {8{(ENABLE_DEPTH_BOUNDS != 0) && (st_wdata_d1_dp == 3'b001)}};
			if (we_dp_r[4]) depth_d24_rep[15:8]  <= {8{(ENABLE_DEPTH_BOUNDS != 0) && (st_wdata_d1_dp == 3'b001)}};
			if (we_dp_r[5]) begin
				depth_d24_rep[17:16] <= {2{(ENABLE_DEPTH_BOUNDS != 0) && (st_wdata_d1_dp == 3'b001)}};
				d16_buf[23:20]       <= {4{(ENABLE_DEPTH16 != 0) && (st_wdata_d1_dp == 3'b100)}};
				d16_buf[3:0]         <= {4{(ENABLE_DEPTH16 != 0) && (st_wdata_d1_dp == 3'b100)}};
			end
			if (we_dp_r[6]) d16_buf[11:4]  <= {8{(ENABLE_DEPTH16 != 0) && (st_wdata_d1_dp == 3'b100)}};
			if (we_dp_r[7]) d16_buf[19:12] <= {8{(ENABLE_DEPTH16 != 0) && (st_wdata_d1_dp == 3'b100)}};
			if (we_dp_r[8]) d16_slo[5:0]   <= {6{(ENABLE_DEPTH16 != 0) && (st_wdata_d1_dp == 3'b100)}};
			if (we_dp_r[9]) d16_slo[11:6]  <= {6{(ENABLE_DEPTH16 != 0) && (st_wdata_d1_dp == 3'b100)}};
			if (we_ms_r) begin
				ms4_rep <= {7{(ENABLE_MSAA != 0) && ((st_wdata_d1[3:0] == 4'd1) || (st_wdata_d1[3:0] == 4'd2))}};
				ms2_rep <= {7{(ENABLE_MSAA != 0) && (st_wdata_d1[3:0] == 4'd1)}};
			end
		end
`endif
	/* a test reads the line: exactly one enabled format, and an enabled test */
	wire one_fmt = ((ENABLE_DEPTH24_S8 != 0) && (depth[7:5] == 3'b001)) ||
		((ENABLE_DEPTH32F != 0) && (depth[7:5] == 3'b010)) ||
		((ENABLE_DEPTH16 != 0) && d16_buf[4]);
	wire test = one_fmt && (depth[0] || (depth[8] && (ENABLE_DEPTH24_S8 != 0) && (depth[7:5] == 3'b001)) ||
		((ENABLE_DEPTH_BOUNDS != 0) && depth[9]));

	localparam [4:0] S_IDLE = 5'd0, S_ROW_SETUP = 5'd1, S_ROW = 5'd2, S_RD = 5'd3,
		S_TEST0 = 5'd4, S_TEST0A = 5'd13, S_TEST0B = 5'd10, S_TEST1 = 5'd5,
		S_TEST2 = 5'd6, S_TEST2B = 5'd14, S_TEST3 = 5'd7,
		S_WR = 5'd8, S_OUT = 5'd9, S_ROW_SETUP1 = 5'd11, S_ROW_SETUP2 = 5'd12,
		S_TEST_PRE = 5'd15, S_ROW_SETUP3 = 5'd16, S_ROW_SETUP4 = 5'd18;
	reg [4:0] st;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [4:0] st_rep [0:10];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [4:0] r_rep;	/* row */
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [5:0] r_r4_rep;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [15:0] r_row_sel;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [31:0] ds_xy_int;
	reg [2:0] e;	/* entry of the row: {lane of the row, sample} */
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [2:0] e_bo_rep [0:7];
	reg wait_rsp;
	reg [15:0] mask, pm, pm_late;
	reg r_is_eds, r_skip_occ;
	reg [11:0] r_layer_cur;
	reg [31:0] addr;
	wire [LINE_BYTES*8-1:0] line;
	reg wr_any;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [5:0] wr_any_rep;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [7:0] front_rep;

	/* Pipelined per-entry test staging registers */
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [31:0] test_stored, test_stored_k;
	wire [31:0] test_stored_b;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [31:0] test_zl, test_zl_k, test_zl_p;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [2:0] test_zsign_rep, test_ssign_rep;
	wire [31:0] test_zun;
	reg [23:0] test_zu24;
	wire [15:0] test_zu16;
	wire [32:0] test_zkey;
	wire [32:0] test_skey;
	reg [7:0] test_s_inc;
	reg [7:0] test_s_dec;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [LINE_SHIFT-1:0] test_bo_rep [0:7];
	reg [3:0] test_sb;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0] test_sb_a, test_sb_b, test_sb_c, test_sb_d;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg test_sb_a2, test_sb_b2, test_sb_c2, test_sb_d2;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg test_sb3_a, test_sb3_b, test_sb3_c, test_sb3_d;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [7:0] test_mask_rep;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0] test_mask_pm;
	reg test_pass;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0] test_pass_rep;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [31:0] test_wword_rep [0:1];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0] test_wbe_rep [0:7];

`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [31:0] row_base0, row_base0_rb1;
	reg [31:0] row_base1;

	wire [1:0] lane = {r_rep[4], e_bo_rep[6][2]};
	wire [3:0] sb = {lane, e_bo_rep[6][1:0]};	/* the sample's bit */
	wire [7:0] mask_r_a = {r_rep[0] ? mask[15:12] : mask[7:4], r_rep[1] ? mask[11:8] : mask[3:0]};
	wire [7:0] mask_r_b = {r_rep[2] ? mask[15:12] : mask[7:4], r_rep[3] ? mask[11:8] : mask[3:0]};
	wire [3:0] mask_q_a = e_bo_rep[5][2] ? mask_r_a[7:4] : mask_r_a[3:0];
	wire [3:0] mask_q_b = e_bo_rep[7][2] ? mask_r_b[7:4] : mask_r_b[3:0];
	wire mask_ma_w = mask_q_a[e_bo_rep[5][1:0]];
	wire mask_mb_w = mask_q_b[e_bo_rep[7][1:0]];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0] sb_z_rep [0:31];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [3:0] sb_z_pre [0:3];
	reg [511:0] d_color_r, d_color1_r;
	reg [LINE_BYTES*8-1:0] line_r;
	wire [31:0] zl;
`ifdef SYNTH_KINTEX7
	assign d_color = d_color_r;
	assign d_color1 = d_color1_r;
	assign line = line_r;
`elsif SYNTH_KINTEX_ULTRASCALE
	assign d_color = d_color_r;
	assign d_color1 = d_color1_r;
	assign line = line_r;
`endif

	/* Stage 0A: Pre-shift subtractor for u24 */
	wire [47:0] u24_p;
	wire u24_p_bo, u24_r_co;
`ifdef SYNTH_KINTEX7
	am_sub #(.W(48)) u_u24_p (.a({1'b1, test_zl[22:0], 24'd0}), .b({24'd0, 1'b1, test_zl[22:0]}), .bi(1'b0), .d(u24_p),
		.bo(u24_p_bo));
`elsif SYNTH_KINTEX_ULTRASCALE
	am_sub #(.W(48)) u_u24_p (.a({1'b1, test_zl[22:0], 24'd0}), .b({24'd0, 1'b1, test_zl[22:0]}), .bi(1'b0), .d(u24_p),
		.bo(u24_p_bo));
`else
	/* Algebraic 24-bit split for (M<<24)-M (<= 11 cmos3) */
	wire [23:0] u24_p_lo, u24_p_hi;
	wire u24_plo_bo, u24_phi_bo;
	am_sub #(.W(24)) u_u24_plo (.a(24'd0), .b({1'b1, test_zl_p[22:0]}), .bi(1'b0), .d(u24_p_lo), .bo(u24_plo_bo));
	am_sub #(.W(24)) u_u24_phi (.a({1'b1, test_zl_p[22:0]}), .b(24'd1), .bi(1'b0), .d(u24_p_hi), .bo(u24_phi_bo));
	assign u24_p = {u24_p_hi, u24_p_lo};
	assign u24_p_bo = u24_plo_bo & u24_phi_bo;
`endif

	wire [4:0] sub30_w;
	wire sub30_bo_unused;
	am_sub #(.W(5)) u_sub30 (
		.a(5'd30),
		.b(test_zl_p[27:23]),
		.bi(1'b0),
		.d(sub30_w),
		.bo(sub30_bo_unused)
	);

	wire [3:0] zl_mnz;
	assign zl_mnz[0] = (test_zl_p[5:0]   != 6'd0);
	assign zl_mnz[1] = (test_zl_p[11:6]  != 6'd0);
	assign zl_mnz[2] = (test_zl_p[17:12] != 6'd0);
	assign zl_mnz[3] = (test_zl_p[22:18] != 5'd0);
	wire zl_mant_nz = |zl_mnz;
	wire zl_st_w = zl_mant_nz || (test_zl_p[30:23] != 8'd126);
	wire u24_zero_w = (test_zl[30:23] == 8'd0) || test_zl[31] ||
	                  (test_zl[30:23] == 8'hFF && zl_mant_nz) || (test_zl[30:23] < 8'd102);
	wire u_max_w = (test_zl[30:23] >= 8'd127);

	reg [47:0] u24_s0a_p;
	reg [4:0] u24_s0a_t;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [4:0] u24_amt_rep [0:6];
	reg zl_s0a_st;

	wire [47:0] u24_sh;
`ifdef SYNTH_KINTEX7
	am_shift #(.W(48), .SW(5)) u_u24_z (.a(u24_s0a_p), .amt(u24_s0a_t), .left(1'b0), .arith(1'b0), .y(u24_sh));
`elsif SYNTH_KINTEX_ULTRASCALE
	am_shift #(.W(48), .SW(5)) u_u24_z (.a(u24_s0a_p), .amt(u24_s0a_t), .left(1'b0), .arith(1'b0), .y(u24_sh));
`else
	assign u24_sh[22:0] = 23'd0;
	wire [79:0] u24_pad = {32'd0, u24_s0a_p};
	genvar gsh;
	generate
	for (gsh = 0; gsh < 7; gsh = gsh + 1) begin : g_u24_sh
		localparam integer B = 23 + 4 * gsh;
		localparam integer WC = (gsh == 6) ? 1 : 4;
		wire [4:0] amt = u24_amt_rep[gsh];
		wire m00 = !amt[4] && !amt[3];
		wire m01 = !amt[4] &&  amt[3];
		wire m10 =  amt[4] && !amt[3];
		wire m11 =  amt[4] &&  amt[3];
		wire [WC+6:0] c_vec =
			(m00 ? u24_pad[B      +: WC + 7] : {(WC + 7){1'b0}}) |
			(m01 ? u24_pad[B + 8  +: WC + 7] : {(WC + 7){1'b0}}) |
			(m10 ? u24_pad[B + 16 +: WC + 7] : {(WC + 7){1'b0}}) |
			(m11 ? u24_pad[B + 24 +: WC + 7] : {(WC + 7){1'b0}});
		wire [WC+6:0] f_vec;
		am_shift #(.W(WC + 7), .SW(3)) u_sh_f (.a(c_vec), .amt(amt[2:0]), .left(1'b0), .arith(1'b0), .y(f_vec));
		assign u24_sh[B +: WC] = f_vec[WC-1:0];
		wire unused_u24_f = &{1'b0, f_vec[WC+6:WC]};
	end
	endgenerate
	wire unused_u24_pad = &{1'b0, u24_pad[22:0], u24_s0a_t};
`endif

	reg [23:0] u24_stage0_hi;
	reg u24_stage0_round;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [2:0] u24_stage0_zero;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [2:0] u24_stage0_max;

	wire [23:0] u24_r;
	am_add #(.W(24)) u_u24_r (.a(u24_stage0_hi), .b(24'd0), .ci(u24_stage0_round), .s(u24_r),
		.co(u24_r_co));
	wire [23:0] u24_final = {
		u24_stage0_zero[2] ? 8'd0 : u24_stage0_max[2] ? 8'hFF : u24_r[23:16],
		u24_stage0_zero[1] ? 8'd0 : u24_stage0_max[1] ? 8'hFF : u24_r[15:8],
		u24_stage0_zero[0] ? 8'd0 : u24_stage0_max[0] ? 8'hFF : u24_r[7:0]
	};

	/* Pipelined D16 float-to-unorm16 conversion */
	wire [15:0] s2_zu16;
	generate
	if (ENABLE_DEPTH16 != 0) begin : g_u16
		wire [39:0] u16_p;
		wire u16_p_bo, u16_r_co;
`ifdef SYNTH_KINTEX7
		am_sub #(.W(40)) u_u16_p (.a({1'b1, test_zl[22:0], 16'd0}), .b({16'd0, 1'b1, test_zl[22:0]}), .bi(1'b0), .d(u16_p),
			.bo(u16_p_bo));
`elsif SYNTH_KINTEX_ULTRASCALE
		am_sub #(.W(40)) u_u16_p (.a({1'b1, test_zl[22:0], 16'd0}), .b({16'd0, 1'b1, test_zl[22:0]}), .bi(1'b0), .d(u16_p),
			.bo(u16_p_bo));
`else
		wire [19:0] u16_p_lo, u16_p_hi0, u16_p_hi1;
		wire u16_plo_bo, u16_phi0_bo, u16_phi1_bo;
		am_sub #(.W(20)) u_u16_plo  (.a({test_zl_p[3:0], 16'd0}), .b(test_zl_p[19:0]), .bi(1'b0), .d(u16_p_lo), .bo(u16_plo_bo));
		am_sub #(.W(20)) u_u16_phi0 (.a({1'b1, test_zl_p[22:4]}),  .b({16'd0, 1'b1, test_zl_p[22:20]}), .bi(1'b0), .d(u16_p_hi0), .bo(u16_phi0_bo));
		am_sub #(.W(20)) u_u16_phi1 (.a({1'b1, test_zl_p[22:4]}),  .b({16'd0, 1'b1, test_zl_p[22:20]}), .bi(1'b1), .d(u16_p_hi1), .bo(u16_phi1_bo));
		assign u16_p = {u16_plo_bo ? u16_p_hi1 : u16_p_hi0, u16_p_lo};
		assign u16_p_bo = u16_plo_bo ? u16_phi1_bo : u16_phi0_bo;
`endif
		reg [39:0] u16_s0a_p;
`ifndef SYNTH_KINTEX_ULTRASCALE
		reg [4:0] u16_amt_rep [0:4];
`endif
		wire [39:0] u16_sh;
`ifdef SYNTH_KINTEX7
		am_shift #(.W(40), .SW(5)) u_u16_z (.a(u16_s0a_p), .amt(u24_s0a_t), .left(1'b0), .arith(1'b0), .y(u16_sh));
`elsif SYNTH_KINTEX_ULTRASCALE
		am_shift #(.W(40), .SW(5)) u_u16_z (.a(u16_s0a_p), .amt(u24_s0a_t), .left(1'b0), .arith(1'b0), .y(u16_sh));
`else
		assign u16_sh[22:0] = 23'd0;
		wire [79:0] u16_pad = {40'd0, u16_s0a_p};
		genvar gsh16;
		for (gsh16 = 0; gsh16 < 5; gsh16 = gsh16 + 1) begin : g_u16_sh
			localparam integer B = 23 + 4 * gsh16;
			localparam integer WC = (gsh16 == 4) ? 1 : 4;
			wire [4:0] amt = u16_amt_rep[gsh16];
			wire m00 = !amt[4] && !amt[3];
			wire m01 = !amt[4] &&  amt[3];
			wire m10 =  amt[4] && !amt[3];
			wire m11 =  amt[4] &&  amt[3];
			wire [WC+6:0] c_vec =
				(m00 ? u16_pad[B      +: WC + 7] : {(WC + 7){1'b0}}) |
				(m01 ? u16_pad[B + 8  +: WC + 7] : {(WC + 7){1'b0}}) |
				(m10 ? u16_pad[B + 16 +: WC + 7] : {(WC + 7){1'b0}}) |
				(m11 ? u16_pad[B + 24 +: WC + 7] : {(WC + 7){1'b0}});
			wire [WC+6:0] f_vec;
			am_shift #(.W(WC + 7), .SW(3)) u_sh_f (.a(c_vec), .amt(amt[2:0]), .left(1'b0), .arith(1'b0), .y(f_vec));
			assign u16_sh[B +: WC] = f_vec[WC-1:0];
			wire unused_u16_f = &{1'b0, f_vec[WC+6:WC]};
		end
		wire unused_u16_pad = &{1'b0, u16_pad[22:0]};
`endif
		wire u16_zero_w = (test_zl[30:23] == 8'd0) || test_zl[31] ||
		                  (test_zl[30:23] == 8'hFF && zl_mant_nz) || (test_zl[30:23] < 8'd103);
		reg [15:0] u16_stage0_hi;
		reg u16_stage0_round;
		reg [1:0] u16_stage0_zero;
		reg [1:0] u16_stage0_max;
		wire [15:0] u16_r;
		am_add #(.W(16)) u_u16_r (.a(u16_stage0_hi), .b(16'd0), .ci(u16_stage0_round), .s(u16_r),
			.co(u16_r_co));
		wire [15:0] u16_final = {
			u16_stage0_zero[1] ? 8'd0 : u16_stage0_max[1] ? 8'hFF : u16_r[15:8],
			u16_stage0_zero[0] ? 8'd0 : u16_stage0_max[0] ? 8'hFF : u16_r[7:0]
		};
		reg [15:0] test_zu16_r, s2_zu16_r;
		integer i16;
		always @(posedge clk) begin
			u16_s0a_p <= u16_p;
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			for (i16 = 0; i16 < 5; i16 = i16 + 1)
				u16_amt_rep[i16] <= sub30_w;
`endif
`endif
			u16_stage0_hi <= u16_sh[39:24];
			u16_stage0_round <= u16_sh[23] && (zl_s0a_st || u16_sh[24]);
			u16_stage0_zero <= {2{u16_zero_w}};
			u16_stage0_max <= {2{u_max_w}};
			test_zu16_r <= u16_final;
			s2_zu16_r <= test_zu16_r;
		end
		assign test_zu16 = test_zu16_r;
		assign s2_zu16 = s2_zu16_r;
		wire unused_u16 = &{1'b0, u16_p_bo, u16_r_co, u16_sh[22:0]};
	end else begin : g_no_u16
		assign test_zu16 = 16'd0;
		assign s2_zu16 = 16'd0;
	end
	endgenerate

	/* the entry's byte in the line: (S x + s) ps from the row's address */
	wire [2:0] ent = ms2_rep[3] ? {1'b0, e_bo_rep[0][2], e_bo_rep[0][0]} :
		ms4_rep[3] ? e_bo_rep[0] : {2'b00, e_bo_rep[0][2]};
	wire [LINE_SHIFT-1:0] bo;
	wire [LINE_SHIFT-1:0] bo_rep [0:3];
	wire bo_co_unused;
	wire [3:0] bo_rep_co_u;
`ifdef SYNTH_KINTEX7
	am_add #(.W(LINE_SHIFT)) u_bo (.a(addr[LINE_SHIFT-1:0]),
		.b(d16_buf[4] ? {{(LINE_SHIFT-4){1'b0}}, ent, 1'b0} : {{(LINE_SHIFT-5){1'b0}}, ent, 2'b00}),
		.ci(1'b0), .s(bo), .co(bo_co_unused));
`elsif SYNTH_KINTEX_ULTRASCALE
	am_add #(.W(LINE_SHIFT)) u_bo (.a(addr[LINE_SHIFT-1:0]),
		.b(d16_buf[4] ? {{(LINE_SHIFT-4){1'b0}}, ent, 1'b0} : {{(LINE_SHIFT-5){1'b0}}, ent, 2'b00}),
		.ci(1'b0), .s(bo), .co(bo_co_unused));
`else
	wire [LINE_SHIFT-2:0] bo_hi_w;
	wire [LINE_SHIFT-2:0] bo_b0 =
		d16_buf[4] ? {{(LINE_SHIFT-4){1'b0}}, ent} :
		             {{(LINE_SHIFT-5){1'b0}}, ent, 1'b0};
	am_add #(.W(LINE_SHIFT-1)) u_bo (.a(addr[LINE_SHIFT-1:1]),
		.b(bo_b0), .ci(1'b0), .s(bo_hi_w), .co(bo_co_unused));
	assign bo = {bo_hi_w, addr[0]};
`endif
	genvar gbor;
	generate
	for (gbor = 0; gbor < 4; gbor = gbor + 1) begin : g_bo_rep
		wire ms4_b = ms4_rep[4 + (gbor / 2)];
		wire ms2_b = ms2_rep[4 + (gbor / 2)];
		wire d16_b = d16_buf[6 + 2 * (gbor / 2)];
`ifdef SYNTH_KINTEX7
		wire [2:0] ent_r = ms2_b ? {1'b0, e_bo_rep[1 + gbor][2], e_bo_rep[1 + gbor][0]} :
			ms4_b ? e_bo_rep[1 + gbor] : {2'b00, e_bo_rep[1 + gbor][2]};
		am_add #(.W(LINE_SHIFT)) u_bo_r (.a(addr[LINE_SHIFT-1:0]),
			.b(d16_b ? {{(LINE_SHIFT-4){1'b0}}, ent_r, 1'b0} : {{(LINE_SHIFT-5){1'b0}}, ent_r, 2'b00}),
			.ci(1'b0), .s(bo_rep[gbor]), .co(bo_rep_co_u[gbor]));
`elsif SYNTH_KINTEX_ULTRASCALE
		wire [2:0] ent_r = ms2_b ? {1'b0, e_bo_rep[1 + gbor][2], e_bo_rep[1 + gbor][0]} :
			ms4_b ? e_bo_rep[1 + gbor] : {2'b00, e_bo_rep[1 + gbor][2]};
		am_add #(.W(LINE_SHIFT)) u_bo_r (.a(addr[LINE_SHIFT-1:0]),
			.b(d16_b ? {{(LINE_SHIFT-4){1'b0}}, ent_r, 1'b0} : {{(LINE_SHIFT-5){1'b0}}, ent_r, 2'b00}),
			.ci(1'b0), .s(bo_rep[gbor]), .co(bo_rep_co_u[gbor]));
`else
		wire [2:0] ent_r = ms2_b ? {1'b0, e_bo_rep[1 + gbor][2], e_bo_rep[1 + gbor][0]} :
			ms4_b ? e_bo_rep[1 + gbor] : {2'b00, e_bo_rep[1 + gbor][2]};
		wire [LINE_SHIFT-2:0] bor_b =
			d16_b ? {{(LINE_SHIFT-4){1'b0}}, ent_r} :
			        {{(LINE_SHIFT-5){1'b0}}, ent_r, 1'b0};
		wire [LINE_SHIFT-2:0] bor_hi;
		am_add #(.W(LINE_SHIFT-1)) u_bo_r (.a(addr[LINE_SHIFT-1:1]),
			.b(bor_b), .ci(1'b0), .s(bor_hi), .co(bo_rep_co_u[gbor]));
		assign bo_rep[gbor] = {bor_hi, addr[0]};
`endif
	end
	endgenerate
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *)
`endif
	reg [LINE_SHIFT-1:0] r_bo;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [LINE_SHIFT-1:1] r_bo_w [0:31];
	reg [3:0] r_sb;
	reg r_mask_sb;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg r_mask_sb_a, r_mask_sb_b;

	/* The row's address: base + y stride + x S ps; the next entry. */
	wire [31:0] yrs_p3;
	reg [31:0] yrs_r;
`ifdef SYNTH_KINTEX7
	wire [48:0] yrs_k7;
	am_mul_us #(.AW(17), .BW(32), .LAT(3)) u_yrs (.clk(clk), .en(1'b1), .a({1'b0, ds_xy_int[31:16]}), .b(ds_stride_mul), .p(yrs_k7));
	assign yrs_p3 = yrs_k7[31:0];
	wire unused_yrs_hi = &{1'b0, yrs_k7[48:32]};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [48:0] yrs_k7;
	am_mul_us #(.AW(17), .BW(32), .LAT(3)) u_yrs (.clk(clk), .en(1'b1), .a({1'b0, ds_xy_int[31:16]}), .b(ds_stride_mul), .p(yrs_k7));
	assign yrs_p3 = yrs_k7[31:0];
	wire unused_yrs_hi = &{1'b0, yrs_k7[48:32]};
`else
	/* 4-stage Radix-4 Booth 16u x 32u -> 32u (<= 11 cmos3/stage, LAT=4 matching S_ROW_SETUP..S_ROW_SETUP4) */
	reg [15:0] ds_xy_y_rep [0:8];
	wire [7:0] yrs_neg;
	wire [31:0] yrs_pp [0:8];
	genvar gyk;
	generate
	for (gyk = 0; gyk < 8; gyk = gyk + 1) begin : g_yrs_booth
		wire [18:0] pad_neg = {2'b00, ds_xy_y_rep[gyk], 1'b0};
		assign yrs_neg[gyk] = pad_neg[2 * gyk + 2] && !(pad_neg[2 * gyk + 1] && pad_neg[2 * gyk]);
		wire [31 - 2*gyk : 0] u_w;
		genvar guk;
		for (guk = 0; guk <= 31 - 2*gyk; guk = guk + 1) begin : g_yu
			wire [18:0] yrs_a_pad = {2'b00, ds_xy_y_rep[guk / 4], 1'b0};
			wire b_m1 = yrs_a_pad[2 * gyk];
			wire b_0  = yrs_a_pad[2 * gyk + 1];
			wire b_p1 = yrs_a_pad[2 * gyk + 2];
			wire bo_s1 = b_m1 ^ b_0;
			wire bo_nz = bo_s1 | (b_p1 ^ b_0);
			wire ak = (gyk >= 4) ? (ds_stride_mul_b[guk] ^ b_p1) : (ds_stride_mul[guk] ^ b_p1);
			wire akm1;
			if (guk > 0) begin : g_akm
				assign akm1 = (gyk >= 4) ? (ds_stride_mul_b[guk - 1] ^ b_p1) : (ds_stride_mul[guk - 1] ^ b_p1);
			end else begin : g_akz
				assign akm1 = b_p1;
			end
			assign u_w[guk] = bo_nz & (bo_s1 ? ak : akm1);
		end
		if (gyk == 0) begin : g_yb0
			assign yrs_pp[0] = u_w;
		end else if (gyk == 1) begin : g_yb1
			assign yrs_pp[1] = {u_w, 1'b0, yrs_neg[0]};
		end else begin : g_ybm
			assign yrs_pp[gyk] = {u_w, 1'b0, yrs_neg[gyk - 1], {(2*gyk - 2){1'b0}}};
		end
	end
	assign yrs_pp[8] = {ds_xy_y_rep[8][15] ? ds_stride_mul_pp8[15:0] : 16'd0, 1'b0, yrs_neg[7], 14'd0};

	/* Stage 1 CSA: 9 -> 6 rows via 3x 3:2 compressors (<= 9 cmos3 total incl. Booth) */
	wire [31:0] yrs_s1_w [0:5];
	for (gyk = 0; gyk < 3; gyk = gyk + 1) begin : g_yc32_1
		wire [31:0] a0 = yrs_pp[3 * gyk];
		wire [31:0] a1 = yrs_pp[3 * gyk + 1];
		wire [31:0] a2 = yrs_pp[3 * gyk + 2];
		assign yrs_s1_w[2 * gyk]     = a0 ^ a1 ^ a2;
		assign yrs_s1_w[2 * gyk + 1] = {((a0[30:0] & a1[30:0]) | (a0[30:0] & a2[30:0]) | (a1[30:0] & a2[30:0])), 1'b0};
	end
	reg [31:0] yrs_r1 [0:5];
	integer iy1;
	always @(posedge clk) begin
		for (iy1 = 0; iy1 < 6; iy1 = iy1 + 1)
			yrs_r1[iy1] <= yrs_s1_w[iy1];
	end

	/* Stage 2 CSA: 6 -> 4 rows via 2x 3:2 compressors (<= 6 cmos3) */
	wire [31:0] yrs_s2_w [0:3];
	for (gyk = 0; gyk < 2; gyk = gyk + 1) begin : g_yc32_2
		wire [31:0] b0 = yrs_r1[3 * gyk];
		wire [31:0] b1 = yrs_r1[3 * gyk + 1];
		wire [31:0] b2 = yrs_r1[3 * gyk + 2];
		assign yrs_s2_w[2 * gyk]     = b0 ^ b1 ^ b2;
		assign yrs_s2_w[2 * gyk + 1] = {((b0[30:0] & b1[30:0]) | (b0[30:0] & b2[30:0]) | (b1[30:0] & b2[30:0])), 1'b0};
	end
	reg [31:0] yrs_r2 [0:3];
	always @(posedge clk) begin
		for (iy1 = 0; iy1 < 4; iy1 = iy1 + 1)
			yrs_r2[iy1] <= yrs_s2_w[iy1];
	end

	/* Stage 3 CSA: 4 -> 2 rows via 4:2 compressor (<= 9 cmos3) */
	wire [31:0] yrs_p0 = yrs_r2[0] ^ yrs_r2[1];
	wire [31:0] yrs_p1 = yrs_r2[2] ^ yrs_r2[3];
	wire [31:0] yrs_co = {((yrs_p0[30:0] & yrs_r2[2][30:0]) | (~yrs_p0[30:0] & yrs_r2[0][30:0])), 1'b0};
	wire [30:0] yrs_x2 = yrs_p0[30:0] ^ yrs_p1[30:0];
	wire [31:0] yrs_l3_s = yrs_p0 ^ yrs_p1 ^ yrs_co;
	wire [31:0] yrs_l3_c = {(yrs_x2 & yrs_co[30:0]) | (~yrs_x2 & yrs_r2[3][30:0]), 1'b0};
	reg [31:0] yrs_r3_s, yrs_r3_c;
	always @(posedge clk) begin
		yrs_r3_s <= yrs_l3_s;
		yrs_r3_c <= yrs_l3_c;
	end

	/* Stage 4: 32-bit Kogge-Stone am_add (<= 11 cmos3) */
	wire yrs_co_unused;
	am_add #(.W(32)) u_yrs_fin (.a(yrs_r3_s), .b(yrs_r3_c), .ci(1'b0), .s(yrs_p3), .co(yrs_co_unused));
	wire unused_yrs_hi = yrs_co_unused;
	endgenerate
`endif
	wire [15:0] xo_lo = {
		ms2_rep[0] ? (d16_buf[20] ? ds_xy_int[13:6] : ds_xy_int[12:5]) :
		ms4_rep[0] ? (d16_buf[20] ? ds_xy_int[12:5] : ds_xy_int[11:4]) :
			(d16_buf[20] ? ds_xy_int[14:7] : ds_xy_int[13:6]),
		ms2_rep[0] ? (d16_buf[5] ? {ds_xy_int[5:0], 2'b00} : {ds_xy_int[4:0], 3'b000}) :
		ms4_rep[0] ? (d16_buf[5] ? {ds_xy_int[4:0], 3'b000} : {ds_xy_int[3:0], 4'b0000}) :
			(d16_buf[5] ? {ds_xy_int[6:0], 1'b0} : {ds_xy_int[5:0], 2'b00})
	};
	wire [15:0] xo_hi = ms2_rep[1] ? (d16_buf[21] ? {14'd0, ds_xy_int[15:14]} : {13'd0, ds_xy_int[15:13]}) :
		ms4_rep[1] ? (d16_buf[21] ? {13'd0, ds_xy_int[15:13]} : {12'd0, ds_xy_int[15:12]}) :
		(d16_buf[21] ? {15'd0, ds_xy_int[15]} : {14'd0, ds_xy_int[15:14]});
	wire [31:0] xo = {xo_hi, xo_lo};
	reg [31:0] r_xo;
	/* Layered DS base offset: ds_base + r_layer_cur * ds_layer_stride (LAT=3 aligned with u_yrs) */
	wire [31:0] ds_base_eff_w, ds_base_hi_eff_w;
	generate
	if (MAX_FB_LAYERS > 1) begin : g_ds_layer_off
		wire [43:0] ds_loff_p3;
		am_mul_us #(.AW(12), .BW(32), .LAT(3)) u_ds_loff (
			.clk(clk), .en(1'b1), .a(r_layer_cur), .b(ds_layer_stride), .p(ds_loff_p3)
		);
		wire [31:0] ds_beff_lo, ds_beff_hi;
		wire ds_beff_co, ds_beff_hi_co_u;
		am_add #(.W(32)) u_ds_beff_lo (.a(ds_base), .b(ds_loff_p3[31:0]), .ci(1'b0), .s(ds_beff_lo), .co(ds_beff_co));
		am_add #(.W(32)) u_ds_beff_hi (.a(ds_base_hi), .b({20'd0, ds_loff_p3[43:32]}), .ci(ds_beff_co), .s(ds_beff_hi), .co(ds_beff_hi_co_u));
		reg [31:0] ds_base_eff_r, ds_base_hi_eff_r;
		always @(posedge clk) begin
			ds_base_eff_r    <= ds_beff_lo;
			ds_base_hi_eff_r <= ds_beff_hi;
		end
		assign ds_base_eff_w    = ds_base_eff_r;
		assign ds_base_hi_eff_w = ds_base_hi_eff_r;
		wire unused_ds_loff = ds_beff_hi_co_u;
	end else begin : g_no_ds_layer_off
		assign ds_base_eff_w    = ds_base;
		assign ds_base_hi_eff_w = ds_base_hi;
		wire unused_ds_loff = &{1'b0, r_layer_cur, ds_layer_stride};
	end
	endgenerate

	wire [31:0] row_a, row_base1_comb, cur_row_base, row_addr;
	wire [2:0] e_next = ms2_rep[2] ? {e[2] ^ e[0], 1'b0, ~e[0]} :
		ms4_rep[2] ? {e[2] ^ (e[1] & e[0]), e[1] ^ e[0], ~e[0]} : {~e[2], e[1:0]};
	wire ra_co, rb1_co_unused, rd_co_unused;
	am_add #(.W(32)) u_ra (.a(ds_base_eff_w), .b(yrs_r), .ci(1'b0), .s(row_a), .co(ra_co));
`ifdef SYNTH_KINTEX7
	am_add #(.W(32)) u_rb1 (.a(row_base0_rb1), .b(ds_stride_add), .ci(1'b0), .s(row_base1_comb), .co(rb1_co_unused));
`elsif SYNTH_KINTEX_ULTRASCALE
	am_add #(.W(32)) u_rb1 (.a(row_base0_rb1), .b(ds_stride_add), .ci(1'b0), .s(row_base1_comb), .co(rb1_co_unused));
`else
	/* 4+4 split carry-select with flat 8-bit CLA for row_base0_rb1 + ds_stride_add (<= 9 cmos3) */
	wire [31:0] rb1_g1 = row_base0_rb1 & ds_stride_add;
	wire [31:0] rb1_p1 = row_base0_rb1 | ds_stride_add;
	wire [7:0] rb1_g4, rb1_p4;
	genvar grb;
	for (grb = 0; grb < 8; grb = grb + 1) begin : g_rb1_gp4
		wire [3:0] g4 = rb1_g1[4*grb +: 4];
		wire [3:0] p4 = rb1_p1[4*grb +: 4];
		assign rb1_p4[grb] = &p4;
		assign rb1_g4[grb] = g4[3] | (p4[3] & g4[2]) | (p4[3] & p4[2] & g4[1]) | (p4[3] & p4[2] & p4[1] & g4[0]);
	end
	wire [2:0] rb1_g8 = {
		rb1_g4[5] | (rb1_p4[5] & rb1_g4[4]),
		rb1_g4[3] | (rb1_p4[3] & rb1_g4[2]),
		rb1_g4[1] | (rb1_p4[1] & rb1_g4[0])
	};
	wire [2:0] rb1_p8 = {rb1_p4[5] & rb1_p4[4], rb1_p4[3] & rb1_p4[2], rb1_p4[1] & rb1_p4[0]};
	wire [3:0] rb1_cin8 = {
		rb1_g8[2] | (rb1_p8[2] & rb1_g8[1]) | (rb1_p8[2] & rb1_p8[1] & rb1_g8[0]),
		rb1_g8[1] | (rb1_p8[1] & rb1_g8[0]),
		rb1_g8[0],
		1'b0
	};
	wire [31:0] rb1_s0, rb1_s1;
	wire [7:0] rb1_c4_s0, rb1_c4_s1, rb1_u_s0, rb1_u_s1;
	for (grb = 0; grb < 4; grb = grb + 1) begin : g_rb1_add
		am_add #(.W(4)) u_bl0 (.a(row_base0_rb1[8*grb +: 4]),   .b(ds_stride_add[8*grb +: 4]),   .ci(1'b0), .s(rb1_s0[8*grb +: 4]),   .co(rb1_c4_s0[grb]));
		am_add #(.W(4)) u_bl1 (.a(row_base0_rb1[8*grb +: 4]),   .b(ds_stride_add[8*grb +: 4]),   .ci(1'b1), .s(rb1_s1[8*grb +: 4]),   .co(rb1_c4_s1[grb]));
		am_add #(.W(4)) u_bh0 (.a(row_base0_rb1[8*grb+4 +: 4]), .b(ds_stride_add[8*grb+4 +: 4]), .ci(1'b0), .s(rb1_s0[8*grb+4 +: 4]), .co(rb1_u_s0[grb]));
		am_add #(.W(4)) u_bh1 (.a(row_base0_rb1[8*grb+4 +: 4]), .b(ds_stride_add[8*grb+4 +: 4]), .ci(1'b1), .s(rb1_s1[8*grb+4 +: 4]), .co(rb1_u_s1[grb]));
		wire c_lo = rb1_cin8[grb];
		wire c_hi = c_lo ? rb1_c4_s1[grb] : rb1_c4_s0[grb];
		assign row_base1_comb[8*grb +: 4]   = c_lo ? rb1_s1[8*grb +: 4]   : rb1_s0[8*grb +: 4];
		assign row_base1_comb[8*grb+4 +: 4] = c_hi ? rb1_s1[8*grb+4 +: 4] : rb1_s0[8*grb+4 +: 4];
	end
	assign rb1_co_unused = (&rb1_u_s0) & (&rb1_u_s1) & rb1_g4[7] & rb1_p4[7] & rb1_g4[6] & rb1_p4[6];
`endif
	genvar gcb;
	generate
	for (gcb = 0; gcb < 16; gcb = gcb + 1) begin : g_cur_rb
		assign cur_row_base[2*gcb +: 2] = r_row_sel[gcb] ? row_base1[2*gcb +: 2] : row_base0[2*gcb +: 2];
	end
	endgenerate
`ifdef SYNTH_KINTEX7
	am_add #(.W(32)) u_rd (.a(cur_row_base), .b(r_xo), .ci(1'b0), .s(row_addr), .co(rd_co_unused));
`elsif SYNTH_KINTEX_ULTRASCALE
	am_add #(.W(32)) u_rd (.a(cur_row_base), .b(r_xo), .ci(1'b0), .s(row_addr), .co(rd_co_unused));
`else
	/* 4+4 split carry-select with flat 8-bit CLA for cur_row_base + r_xo (<= 9 cmos3) */
	wire [31:0] rd_g1 = cur_row_base & r_xo;
	wire [31:0] rd_p1 = cur_row_base | r_xo;
	wire [7:0] rd_g4, rd_p4;
	genvar grd;
	for (grd = 0; grd < 8; grd = grd + 1) begin : g_rd_gp4
		wire [3:0] g4 = rd_g1[4*grd +: 4];
		wire [3:0] p4 = rd_p1[4*grd +: 4];
		assign rd_p4[grd] = &p4;
		assign rd_g4[grd] = g4[3] | (p4[3] & g4[2]) | (p4[3] & p4[2] & g4[1]) | (p4[3] & p4[2] & p4[1] & g4[0]);
	end
	wire [2:0] rd_g8 = {
		rd_g4[5] | (rd_p4[5] & rd_g4[4]),
		rd_g4[3] | (rd_p4[3] & rd_g4[2]),
		rd_g4[1] | (rd_p4[1] & rd_g4[0])
	};
	wire [2:0] rd_p8 = {rd_p4[5] & rd_p4[4], rd_p4[3] & rd_p4[2], rd_p4[1] & rd_p4[0]};
	wire [3:0] rd_cin8 = {
		rd_g8[2] | (rd_p8[2] & rd_g8[1]) | (rd_p8[2] & rd_p8[1] & rd_g8[0]),
		rd_g8[1] | (rd_p8[1] & rd_g8[0]),
		rd_g8[0],
		1'b0
	};
	function [4:0] ds_cla4;
		input [3:0] a, b;
		input ci;
		reg [3:0] p, g, c;
		begin
			p = a ^ b;
			g = a & b;
			c[0] = ci;
			c[1] = g[0] | (p[0] & ci);
			c[2] = g[1] | (p[1] & g[0]) | (p[1] & p[0] & ci);
			c[3] = g[2] | (p[2] & g[1]) | (p[2] & p[1] & g[0]) | (p[2] & p[1] & p[0] & ci);
			ds_cla4 = {
				g[3] | (p[3] & g[2]) | (p[3] & p[2] & g[1]) | (p[3] & p[2] & p[1] & g[0]) | (&p & ci),
				p ^ c
			};
		end
	endfunction

	wire [31:0] rd_s0, rd_s1;
	wire [7:0] rd_c4_s0, rd_c4_s1, rd_u_s0, rd_u_s1;
	for (grd = 0; grd < 4; grd = grd + 1) begin : g_rd_add
		wire [4:0] rl0_5 = ds_cla4(cur_row_base[8*grd +: 4],   r_xo[8*grd +: 4],   1'b0);
		wire [4:0] rl1_5 = ds_cla4(cur_row_base[8*grd +: 4],   r_xo[8*grd +: 4],   1'b1);
		wire [4:0] rh0_5 = ds_cla4(cur_row_base[8*grd+4 +: 4], r_xo[8*grd+4 +: 4], 1'b0);
		wire [4:0] rh1_5 = ds_cla4(cur_row_base[8*grd+4 +: 4], r_xo[8*grd+4 +: 4], 1'b1);
		assign rd_s0[8*grd +: 4]   = rl0_5[3:0]; assign rd_c4_s0[grd] = rl0_5[4];
		assign rd_s1[8*grd +: 4]   = rl1_5[3:0]; assign rd_c4_s1[grd] = rl1_5[4];
		assign rd_s0[8*grd+4 +: 4] = rh0_5[3:0]; assign rd_u_s0[grd]  = rh0_5[4];
		assign rd_s1[8*grd+4 +: 4] = rh1_5[3:0]; assign rd_u_s1[grd]  = rh1_5[4];
		wire c_lo = rd_cin8[grd];
		wire [3:0] s_hi_c0 = rd_c4_s0[grd] ? rd_s1[8*grd+4 +: 4] : rd_s0[8*grd+4 +: 4];
		wire [3:0] s_hi_c1 = rd_c4_s1[grd] ? rd_s1[8*grd+4 +: 4] : rd_s0[8*grd+4 +: 4];
		assign row_addr[8*grd +: 4]   = c_lo ? rd_s1[8*grd +: 4] : rd_s0[8*grd +: 4];
		assign row_addr[8*grd+4 +: 4] = c_lo ? s_hi_c1 : s_hi_c0;
	end
	assign rd_co_unused = (&rd_u_s0) & (&rd_u_s1) & rd_g4[7] & rd_p4[7] & rd_g4[6] & rd_p4[6];
`endif
	/* The entry's 32-bit word of the line and its half (D16), from pre-registered r_bo */
	wire [31:0] lword;
`ifdef SYNTH_KINTEX7
	wire [LINE_SHIFT-1:2] bo_w_buf [0:7];
	wire [1:0] bo_h_buf;
	genvar g_bo, g_bob;
	generate
	for (g_bo = 0; g_bo < 8; g_bo = g_bo + 1) begin : g_bow
		for (g_bob = 2; g_bob < LINE_SHIFT; g_bob = g_bob + 1) begin : g_bob_bit
			LUT1 #(.INIT(2'h2)) u_bow (.I0(r_bo[g_bob]), .O(bo_w_buf[g_bo][g_bob]));
		end
		assign lword[4 * g_bo +: 4] = line[32 * bo_w_buf[g_bo] + 4 * g_bo +: 4];
	end
	LUT1 #(.INIT(2'h2)) u_boh0 (.I0(r_bo[1]), .O(bo_h_buf[0]));
	LUT1 #(.INIT(2'h2)) u_boh1 (.I0(r_bo[1]), .O(bo_h_buf[1]));
	endgenerate
	wire [15:0] stored_lo = {
		d16_buf[8] ? lword[16 * bo_h_buf[1] + 8 +: 8] : lword[15:8],
		d16_buf[6] ? lword[16 * bo_h_buf[0] +: 8]     : lword[7:0]
	};
`elsif SYNTH_KINTEX_ULTRASCALE
	wire [LINE_SHIFT-1:2] bo_w_buf [0:7];
	wire [1:0] bo_h_buf;
	genvar g_bo, g_bob;
	generate
	for (g_bo = 0; g_bo < 8; g_bo = g_bo + 1) begin : g_bow
		for (g_bob = 2; g_bob < LINE_SHIFT; g_bob = g_bob + 1) begin : g_bob_bit
			assign bo_w_buf[g_bo][g_bob] = r_bo[g_bob];
		end
		assign lword[4 * g_bo +: 4] = line[32 * bo_w_buf[g_bo] + 4 * g_bo +: 4];
	end
	assign bo_h_buf[0] = r_bo[1];
	assign bo_h_buf[1] = r_bo[1];
	endgenerate
	wire [15:0] stored_lo = {
		d16_buf[8] ? lword[16 * bo_h_buf[1] + 8 +: 8] : lword[15:8],
		d16_buf[6] ? lword[16 * bo_h_buf[0] +: 8]     : lword[7:0]
	};
`else
	genvar g_bo;
	generate
	for (g_bo = 0; g_bo < 32; g_bo = g_bo + 1) begin : g_bow_asic
		assign lword[g_bo] = line[32 * r_bo_w[g_bo][LINE_SHIFT-1:2] + g_bo];
	end
	endgenerate
	wire [15:0] stored_lo_a = {
		d16_slo[3] ? lword[16 * r_bo_w[24][1] + 12 +: 4] : lword[15:12],
		d16_slo[2] ? lword[16 * r_bo_w[16][1] + 8  +: 4] : lword[11:8],
		d16_slo[1] ? lword[16 * r_bo_w[8][1]  + 4  +: 4] : lword[7:4],
		d16_slo[0] ? lword[16 * r_bo_w[0][1]       +: 4] : lword[3:0]
	};
	wire [15:0] stored_lo_k = {
		d16_slo[7] ? lword[16 * r_bo_w[25][1] + 12 +: 4] : lword[15:12],
		d16_slo[6] ? lword[16 * r_bo_w[17][1] + 8  +: 4] : lword[11:8],
		d16_slo[5] ? lword[16 * r_bo_w[9][1]  + 4  +: 4] : lword[7:4],
		d16_slo[4] ? lword[16 * r_bo_w[1][1]       +: 4] : lword[3:0]
	};
	wire [15:0] stored_lo_z = {
		d16_slo[11] ? lword[16 * r_bo_w[26][1] + 12 +: 4] : lword[15:12],
		d16_slo[10] ? lword[16 * r_bo_w[18][1] + 8  +: 4] : lword[11:8],
		d16_slo[9]  ? lword[16 * r_bo_w[10][1] + 4  +: 4] : lword[7:4],
		d16_slo[8]  ? lword[16 * r_bo_w[2][1]       +: 4] : lword[3:0]
	};
`endif

	/* Pipelined zun conversion for depth bounds (unorm24/16 -> fp32) */
	function [4:0] lzc6_fn;
		input [5:0] v;
		input [4:0] base;
		begin
			casez (v)
			6'b1?????: lzc6_fn = base + 5'd0;
			6'b01????: lzc6_fn = base + 5'd1;
			6'b001???: lzc6_fn = base + 5'd2;
			6'b0001??: lzc6_fn = base + 5'd3;
			6'b00001?: lzc6_fn = base + 5'd4;
			default:   lzc6_fn = base + 5'd5;
			endcase
		end
	endfunction
	generate
	if (ENABLE_DEPTH_BOUNDS != 0) begin : g_zun
		reg [23:0] test_stored_z;
		wire [79:0] zun_d24_pat = {test_stored_z[23:0], test_stored_z[23:0], test_stored_z[23:0], test_stored_z[23:16]};
		wire [79:0] zun_d16_pat = {5{test_stored_z[15:0]}};
		wire [79:0] zun_r;
		genvar gzr;
		for (gzr = 0; gzr < 16; gzr = gzr + 1) begin : g_zun_r_mux
			assign zun_r[5 * gzr +: 5] = depth_d24_rep[gzr] ? zun_d24_pat[5 * gzr +: 5] : zun_d16_pat[5 * gzr +: 5];
		end
		wire [3:0] d24_gnz = {|test_stored[23:18], |test_stored[17:12], |test_stored[11:6], |test_stored[5:0]};
		wire [4:0] d24_lz_hi = d24_gnz[3] ? lzc6_fn(test_stored[23:18], 5'd0) : lzc6_fn(test_stored[17:12], 5'd6);
		wire [4:0] d24_lz_lo = d24_gnz[1] ? lzc6_fn(test_stored[11:6], 5'd12) : (d24_gnz[0] ? lzc6_fn(test_stored[5:0], 5'd18) : 5'd0);
		wire [4:0] d24_lz    = (d24_gnz[3] || d24_gnz[2]) ? d24_lz_hi : d24_lz_lo;
		wire [2:0] d16_gnz   = {|test_stored[15:10], |test_stored[9:4], |test_stored[3:0]};
		wire [4:0] d16_lz    = d16_gnz[2] ? lzc6_fn(test_stored[15:10], 5'd0) :
		                       (d16_gnz[1] ? lzc6_fn(test_stored[9:4], 5'd6) :
		                       (d16_gnz[0] ? lzc6_fn({test_stored[3:0], 2'b00}, 5'd12) : 5'd0));
		wire zun_found = depth_d24_rep[16] ? (|d24_gnz) : (|d16_gnz);
		wire [4:0] zun_lz = depth_d24_rep[17] ? d24_lz : d16_lz;

		reg [71:0] zun_s0a_r;
		reg [4:0] zun_s0a_lz;
`ifndef SYNTH_KINTEX_ULTRASCALE
		reg [4:0] zun_amt_rep [0:6];
`endif
		reg [3:0] zun_s0a_found;

		wire [71:0] zun_mn;
`ifdef SYNTH_KINTEX7
		am_shift #(.W(72), .SW(5)) u_zun_mn (.a(zun_s0a_r), .amt(zun_s0a_lz), .left(1'b1), .arith(1'b0), .y(zun_mn));
`elsif SYNTH_KINTEX_ULTRASCALE
		am_shift #(.W(72), .SW(5)) u_zun_mn (.a(zun_s0a_r), .amt(zun_s0a_lz), .left(1'b1), .arith(1'b0), .y(zun_mn));
`else
		assign zun_mn[46:0] = 47'd0;
		wire [103:0] zun_pad = {zun_s0a_r, 32'd0};
		genvar gzn;
		for (gzn = 0; gzn < 7; gzn = gzn + 1) begin : g_zun_sh
			localparam integer B = 47 + 4 * gzn;
			localparam integer WC = (gzn == 6) ? 1 : 4;
			wire [4:0] amt = zun_amt_rep[gzn];
			wire m00 = !amt[4] && !amt[3];
			wire m01 = !amt[4] &&  amt[3];
			wire m10 =  amt[4] && !amt[3];
			wire m11 =  amt[4] &&  amt[3];
			wire [WC+6:0] c_vec =
				(m00 ? zun_pad[B + 25 +: WC + 7] : {(WC + 7){1'b0}}) |
				(m01 ? zun_pad[B + 17 +: WC + 7] : {(WC + 7){1'b0}}) |
				(m10 ? zun_pad[B + 9  +: WC + 7] : {(WC + 7){1'b0}}) |
				(m11 ? zun_pad[B + 1  +: WC + 7] : {(WC + 7){1'b0}});
			wire [WC+6:0] f_vec;
			am_shift #(.W(WC + 7), .SW(3)) u_zn_f (.a(c_vec), .amt(amt[2:0]), .left(1'b1), .arith(1'b0), .y(f_vec));
			assign zun_mn[B +: WC] = f_vec[7 +: WC];
			wire unused_zn_f = &{1'b0, f_vec[6:0]};
		end
		wire unused_zn_pad = &{1'b0, zun_pad[47:0]};
`endif
		wire [7:0] sub126_w;
		wire sub126_bo_unused;
		am_sub #(.W(8)) u_sub126 (
			.a(8'd126),
			.b({3'd0, zun_s0a_lz}),
			.bi(1'b0),
			.d(sub126_w),
			.bo(sub126_bo_unused)
		);
		reg [22:0] zun_s0_mn_hi;
		reg zun_s0_round;
		reg [7:0] zun_s0_e0, zun_s0_e1;
		reg [3:0] zun_s0_found;
		wire [23:0] zun_q;
		wire zun_carry_unused;
		am_add #(.W(24)) u_zun_q (.a({1'b0, zun_s0_mn_hi}), .b(24'd0), .ci(zun_s0_round), .s(zun_q), .co(zun_carry_unused));
`ifdef SYNTH_KINTEX7
		wire [3:0] zun_q23_b;
		LUT1 #(.INIT(2'h2)) u_zq23_0 (.I0(zun_q[23]), .O(zun_q23_b[0]));
		LUT1 #(.INIT(2'h2)) u_zq23_1 (.I0(zun_q[23]), .O(zun_q23_b[1]));
		LUT1 #(.INIT(2'h2)) u_zq23_2 (.I0(zun_q[23]), .O(zun_q23_b[2]));
		LUT1 #(.INIT(2'h2)) u_zq23_3 (.I0(zun_q[23]), .O(zun_q23_b[3]));
`elsif SYNTH_KINTEX_ULTRASCALE
		wire [3:0] zun_q23_b;
		assign zun_q23_b[0] = zun_q[23];
		assign zun_q23_b[1] = zun_q[23];
		assign zun_q23_b[2] = zun_q[23];
		assign zun_q23_b[3] = zun_q[23];
`else
		wire [3:0] zun_q23_b = {4{zun_q[23]}};
`endif
		wire [7:0] zun_e = zun_q23_b[3] ? zun_s0_e1 : zun_s0_e0;
		wire [22:0] zun_m = {
			zun_q23_b[2] ? 7'd0 : zun_q[22:16],
			zun_q23_b[1] ? 8'd0 : zun_q[15:8],
			zun_q23_b[0] ? 8'd0 : zun_q[7:0]
		};
		wire [31:0] zun_final = {
			!zun_s0_found[3] ? 8'd0 : {1'b0, zun_e[7:1]},
			!zun_s0_found[2] ? 8'd0 : {zun_e[0], zun_m[22:16]},
			!zun_s0_found[1] ? 8'd0 : zun_m[15:8],
			!zun_s0_found[0] ? 8'd0 : zun_m[7:0]
		};
		reg [31:0] test_zun_r;
		integer izn;
		always @(posedge clk) begin
`ifdef SYNTH_KINTEX7
			test_stored_z[15:0] <= stored_lo;
`elsif SYNTH_KINTEX_ULTRASCALE
			test_stored_z[15:0] <= stored_lo;
`else
			test_stored_z[15:0] <= stored_lo_z;
`endif
			if (d16_buf[0])
				test_stored_z[23:16] <= 8'd0;
			else
				test_stored_z[23:16] <= lword[23:16];
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
			for (izn = 0; izn < 7; izn = izn + 1)
				zun_amt_rep[izn] <= zun_lz;
`endif
`endif
			zun_s0a_r <= zun_r[79:8];
			zun_s0a_lz <= zun_lz;
			zun_s0a_found <= {4{zun_found}};
			zun_s0_round <= zun_mn[47];
			zun_s0_found <= zun_s0a_found;
			zun_s0_mn_hi <= zun_mn[70:48];
			zun_s0_e0 <= sub126_w;
			zun_s0_e1 <= {3'b011, ~zun_s0a_lz};
			test_zun_r <= zun_final;
		end
		assign test_zun = test_zun_r;
		wire unused_zun = &{1'b0, sub126_bo_unused, zun_mn[71], zun_mn[46:0], zun_carry_unused};
	end else begin : g_no_zun
		assign test_zun = 32'd0;
	end

	if (ENABLE_DEPTH_BOUNDS != 0 && ENABLE_DEPTH32F != 0) begin : g_stored_b
		reg [31:0] test_stored_b_r;
		always @(posedge clk) begin
`ifdef SYNTH_KINTEX7
			test_stored_b_r[15:0] <= stored_lo;
`elsif SYNTH_KINTEX_ULTRASCALE
			test_stored_b_r[15:0] <= stored_lo;
`else
			test_stored_b_r[15:0] <= stored_lo_a;
`endif
			if (d16_buf[1])
				test_stored_b_r[23:16] <= 8'd0;
			else
				test_stored_b_r[23:16] <= lword[23:16];
			if (d16_buf[2])
				test_stored_b_r[31:24] <= 8'd0;
			else
				test_stored_b_r[31:24] <= lword[31:24];
		end
		assign test_stored_b = test_stored_b_r;
	end else begin : g_no_stored_b
		assign test_stored_b = 32'd0;
	end
	endgenerate

	/* D32F signed-magnitude order keys and stored fp32 pass-through */
	wire [31:0] s2_zf;
	generate
	if (ENABLE_DEPTH32F != 0) begin : g_d32_key
		wire [32:0] zkey_sm, skey_sm;
		wire zkey_co_unused, skey_co_unused;
		wire [2:0] zl_enz_buf, st_enz_buf;
		wire zl_exp_nz = (test_zl[30:23] != 8'd0);
		wire st_exp_nz = (test_stored[30:23] != 8'd0);
`ifdef SYNTH_KINTEX7
		genvar g_kz;
		for (g_kz = 0; g_kz < 3; g_kz = g_kz + 1) begin : g_key_enz
			LUT1 #(.INIT(2'h2)) u_zenz (.I0(zl_exp_nz), .O(zl_enz_buf[g_kz]));
			LUT1 #(.INIT(2'h2)) u_senz (.I0(st_exp_nz), .O(st_enz_buf[g_kz]));
		end
		am_addsub #(.W(33)) u_zkey_sm (.a(33'd0), .b({2'b00, test_zl[30:0]}), .sub(test_zl[31]), .s(zkey_sm), .co(zkey_co_unused));
		am_addsub #(.W(33)) u_skey_sm (.a(33'd0), .b({2'b00, test_stored[30:0]}), .sub(test_stored[31]), .s(skey_sm), .co(skey_co_unused));
		wire [32:0] conv_zkey = {
			zl_enz_buf[2] ? zkey_sm[32:22] : 11'd0,
			zl_enz_buf[1] ? zkey_sm[21:11] : 11'd0,
			zl_enz_buf[0] ? zkey_sm[10:0]  : 11'd0
		};
		wire [32:0] conv_skey = {
			st_enz_buf[2] ? skey_sm[32:22] : 11'd0,
			st_enz_buf[1] ? skey_sm[21:11] : 11'd0,
			st_enz_buf[0] ? skey_sm[10:0]  : 11'd0
		};
`elsif SYNTH_KINTEX_ULTRASCALE
		genvar g_kz;
		for (g_kz = 0; g_kz < 3; g_kz = g_kz + 1) begin : g_key_enz
			assign zl_enz_buf[g_kz] = zl_exp_nz;
			assign st_enz_buf[g_kz] = st_exp_nz;
		end
		am_addsub #(.W(33)) u_zkey_sm (.a(33'd0), .b({2'b00, test_zl[30:0]}), .sub(test_zl[31]), .s(zkey_sm), .co(zkey_co_unused));
		am_addsub #(.W(33)) u_skey_sm (.a(33'd0), .b({2'b00, test_stored[30:0]}), .sub(test_stored[31]), .s(skey_sm), .co(skey_co_unused));
		wire [32:0] conv_zkey = {
			zl_enz_buf[2] ? zkey_sm[32:22] : 11'd0,
			zl_enz_buf[1] ? zkey_sm[21:11] : 11'd0,
			zl_enz_buf[0] ? zkey_sm[10:0]  : 11'd0
		};
		wire [32:0] conv_skey = {
			st_enz_buf[2] ? skey_sm[32:22] : 11'd0,
			st_enz_buf[1] ? skey_sm[21:11] : 11'd0,
			st_enz_buf[0] ? skey_sm[10:0]  : 11'd0
		};
`else
		assign zl_enz_buf = {3{zl_exp_nz}};
		assign st_enz_buf = {3{st_exp_nz}};
		reg [2:0] zl_enz_r, st_enz_r;
		wire [32:0] z_mag_b = {2'b00, test_zl_k[30:0]};
		wire [32:0] s_mag_b = {2'b00, test_stored_k[30:0]};
		wire [32:0] z_or_below, s_or_below;
		wire [10:0] z_or3, s_or3;
		wire [2:0] z_or9, s_or9;
		genvar go3;
		for (go3 = 0; go3 < 10; go3 = go3 + 1) begin : g_key_or3
			assign z_or3[go3] = |z_mag_b[3 * go3 +: 3];
			assign s_or3[go3] = |s_mag_b[3 * go3 +: 3];
		end
		assign z_or3[10] = z_mag_b[30];
		assign s_or3[10] = s_mag_b[30];
		assign z_or9[0] = |z_or3[2:0];
		assign z_or9[1] = |z_or3[5:3];
		assign z_or9[2] = |z_or3[8:6];
		assign s_or9[0] = |s_or3[2:0];
		assign s_or9[1] = |s_or3[5:3];
		assign s_or9[2] = |s_or3[8:6];
		wire z_or18 = z_or9[0] | z_or9[1];
		wire s_or18 = s_or9[0] | s_or9[1];
		wire z_or27 = z_or18 | z_or9[2];
		wire s_or27 = s_or18 | s_or9[2];
		genvar gk_bit;
		for (gk_bit = 0; gk_bit < 33; gk_bit = gk_bit + 1) begin : g_key_sm_bit
			if (gk_bit == 0) begin : gb0
				assign z_or_below[0] = 1'b0;
				assign s_or_below[0] = 1'b0;
			end else begin : gbn
				localparam integer G3 = (gk_bit - 1) / 3;
				localparam integer R3 = (gk_bit - 1) % 3;
				wire z_lo3 = (R3 == 0) ? z_mag_b[3 * G3] : (R3 == 1) ? |z_mag_b[3 * G3 +: 2] : z_or3[G3];
				wire s_lo3 = (R3 == 0) ? s_mag_b[3 * G3] : (R3 == 1) ? |s_mag_b[3 * G3 +: 2] : s_or3[G3];
				wire z_mid =
					(G3 == 0) ? 1'b0 :
					(G3 == 1) ? z_or3[0] :
					(G3 == 2) ? |z_or3[1:0] :
					(G3 == 3) ? z_or9[0] :
					(G3 == 4) ? (z_or9[0] | z_or3[3]) :
					(G3 == 5) ? (z_or9[0] | |z_or3[4:3]) :
					(G3 == 6) ? z_or18 :
					(G3 == 7) ? (z_or18 | z_or3[6]) :
					(G3 == 8) ? (z_or18 | |z_or3[7:6]) :
					(G3 == 9) ? z_or27 :
					(G3 == 10) ? (z_or27 | z_or3[9]) : 1'b0;
				wire s_mid =
					(G3 == 0) ? 1'b0 :
					(G3 == 1) ? s_or3[0] :
					(G3 == 2) ? |s_or3[1:0] :
					(G3 == 3) ? s_or9[0] :
					(G3 == 4) ? (s_or9[0] | s_or3[3]) :
					(G3 == 5) ? (s_or9[0] | |s_or3[4:3]) :
					(G3 == 6) ? s_or18 :
					(G3 == 7) ? (s_or18 | s_or3[6]) :
					(G3 == 8) ? (s_or18 | |s_or3[7:6]) :
					(G3 == 9) ? s_or27 :
					(G3 == 10) ? (s_or27 | s_or3[9]) : 1'b0;
				assign z_or_below[gk_bit] = z_lo3 | z_mid;
				assign s_or_below[gk_bit] = s_lo3 | s_mid;
			end
			assign zkey_sm[gk_bit] = z_mag_b[gk_bit] ^ (test_zsign_rep[gk_bit / 11] & z_or_below[gk_bit]);
			assign skey_sm[gk_bit] = s_mag_b[gk_bit] ^ (test_ssign_rep[gk_bit / 11] & s_or_below[gk_bit]);
		end
		assign zkey_co_unused = 1'b0;
		assign skey_co_unused = 1'b0;
		reg [32:0] skey_sm_s0_r;
		always @(posedge clk) begin
			zl_enz_r <= {3{test_zl_k[30:23] != 8'd0}};
			st_enz_r <= {3{test_stored_k[30:23] != 8'd0}};
			skey_sm_s0_r <= skey_sm;
		end
		wire [32:0] conv_zkey = {
			zl_enz_r[2] ? zkey_sm[32:22] : 11'd0,
			zl_enz_r[1] ? zkey_sm[21:11] : 11'd0,
			zl_enz_r[0] ? zkey_sm[10:0]  : 11'd0
		};
		wire [32:0] conv_skey = {
			st_enz_r[2] ? skey_sm_s0_r[32:22] : 11'd0,
			st_enz_r[1] ? skey_sm_s0_r[21:11] : 11'd0,
			st_enz_r[0] ? skey_sm_s0_r[10:0]  : 11'd0
		};
		wire unused_enz_asic = &{1'b0, zl_enz_buf, st_enz_buf};
`endif
		reg [32:0] test_zkey_r, test_skey_r;
		reg [31:0] s2_zf_r;
		always @(posedge clk) begin
			test_zkey_r <= conv_zkey;
			test_skey_r <= conv_skey;
			s2_zf_r     <= test_zl;
		end
		assign test_zkey = test_zkey_r;
		assign test_skey = test_skey_r;
		assign s2_zf = s2_zf_r;
		wire unused_d32_key = &{1'b0, zkey_co_unused, skey_co_unused};
	end else begin : g_no_d32_key
		assign test_zkey = 33'd0;
		assign test_skey = 33'd0;
		assign s2_zf = 32'd0;
	end
	endgenerate
	wire [7:0] conv_s_inc, conv_s_dec;
	wire sinc_co_unused, sdec_bo_unused;
`ifdef SYNTH_KINTEX7
	am_add #(.W(8)) u_s_inc (.a(test_stored[31:24]), .b(8'd1), .ci(1'b0), .s(conv_s_inc), .co(sinc_co_unused));
	am_sub #(.W(8)) u_s_dec (.a(test_stored[31:24]), .b(8'd1), .bi(1'b0), .d(conv_s_dec), .bo(sdec_bo_unused));
`elsif SYNTH_KINTEX_ULTRASCALE
	am_add #(.W(8)) u_s_inc (.a(test_stored[31:24]), .b(8'd1), .ci(1'b0), .s(conv_s_inc), .co(sinc_co_unused));
	am_sub #(.W(8)) u_s_dec (.a(test_stored[31:24]), .b(8'd1), .bi(1'b0), .d(conv_s_dec), .bo(sdec_bo_unused));
`else
	/* 2-stage pure-LUT 8-bit +1/-1 for stencil ops (S_TEST0B -> S_TEST1, <= 5 cmos3) */
	wire [7:0] sb_in = test_stored_k[31:24];
	wire [3:0] sinc_lo = {sb_in[3] ^ (&sb_in[2:0]), sb_in[2] ^ (sb_in[1] & sb_in[0]), sb_in[1] ^ sb_in[0], ~sb_in[0]};
	wire [3:0] sinc_h1 = {sb_in[7] ^ (&sb_in[6:4]), sb_in[6] ^ (sb_in[5] & sb_in[4]), sb_in[5] ^ sb_in[4], ~sb_in[4]};
	wire [3:0] sdec_lo = {sb_in[3] ^ !(|sb_in[2:0]), sb_in[2] ^ !(|sb_in[1:0]), sb_in[1] ^ ~sb_in[0], ~sb_in[0]};
	wire [3:0] sdec_h1 = {sb_in[7] ^ !(|sb_in[6:4]), sb_in[6] ^ !(|sb_in[5:4]), sb_in[5] ^ ~sb_in[4], ~sb_in[4]};
	reg [7:0] sb_s0_inc_r, sb_s0_dec_r, sb_s0_in_r;
	reg sb_s0_lo_all1, sb_s0_lo_all0;
	assign conv_s_inc = {sb_s0_lo_all1 ? sb_s0_inc_r[7:4] : sb_s0_in_r[7:4], sb_s0_inc_r[3:0]};
	assign sinc_co_unused = &sb_in;
	assign conv_s_dec = {sb_s0_lo_all0 ? sb_s0_dec_r[7:4] : sb_s0_in_r[7:4], sb_s0_dec_r[3:0]};
	assign sdec_bo_unused = !(|sb_in);
`endif

	/* 2-stage pure-LUT depth/stencil evaluation (S_TEST2 -> S_TEST2B, 0 CARRY4s, <= 4 LUTs/stage) */
`ifdef MUT_STENCIL_FACE
	wire [7:0] face_sel = ~front_rep;
`else
	wire [7:0] face_sel = front_rep;
`endif
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [7:0] face_ss_ref, face_cm, face_wm;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [2:0] face_ss_fn;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [8:0] face_so_lo, face_so_hi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			face_ss_ref <= 8'd0;
			face_cm     <= 8'd0;
			face_ss_fn  <= 3'd0;
			face_so_lo  <= 9'd0;
			face_so_hi  <= 9'd0;
			face_wm     <= 8'd0;
		end else begin
			face_ss_ref <= face_sel[0] ? sfront[7:0]   : sback[7:0];
			face_cm     <= face_sel[1] ? sfront[15:8]  : sback[15:8];
			face_ss_fn  <= face_sel[5] ? sfront[26:24] : sback[26:24];
			face_so_lo[3:0] <= face_sel[2] ? sops[3:0]   : sops[19:16];
			face_so_lo[8:4] <= face_sel[6] ? sops[8:4]   : sops[24:20];
			face_so_hi[3:0] <= face_sel[3] ? sops[3:0]   : sops[19:16];
			face_so_hi[8:4] <= face_sel[7] ? sops[8:4]   : sops[24:20];
			face_wm     <= face_sel[4] ? sfront[23:16] : sback[23:16];
		end
	end

	wire s2_bmin_st_w, s2_bmax_st_w, s2_bmin_zun_w, s2_bmax_zun_w;
	wire s2_lt_32_w, s2_eq_32_w, s2_nan_w, s2_lt_24_w, s2_eq_24_w, s2_lt_16_w, s2_eq_16_w;
	wire s2_s_cmp_w, s2_sch_f_w, s2_sch_dp_w, s2_sch_df_w;
	wire [7:0] s2_swr_f_w, s2_swr_dp_w, s2_swr_df_w;
	wire s2_sc_slt_w, s2_sc_seq_w;
	reg s1_sc_slt_r, s1_sc_seq_r;
	atg_rop_ds_eval_s2a #(
		.ENABLE_DEPTH_BOUNDS(ENABLE_DEPTH_BOUNDS),
		.ENABLE_DEPTH32F(ENABLE_DEPTH32F),
		.ENABLE_DEPTH24_S8(ENABLE_DEPTH24_S8),
		.ENABLE_DEPTH16(ENABLE_DEPTH16)
	) u_eval_s2a (
		.ss_ref(face_ss_ref),
		.cm(face_cm),
		.ss_fn(face_ss_fn),
		.so_lo(face_so_lo),
		.so_hi(face_so_hi),
		.wm(face_wm),
		.bmin(bmin),
		.bmax(bmax),
		.zf(test_zl),
		.stored(test_stored),
		.stored_b(test_stored_b),
		.zun(test_zun),
		.zu24(test_zu24),
		.zu16(test_zu16),
		.zkey(test_zkey),
		.skey(test_skey),
		.s_inc(test_s_inc),
		.s_dec(test_s_dec),
		.sc_slt_in(s1_sc_slt_r),
		.sc_seq_in(s1_sc_seq_r),
		.bmin_st(s2_bmin_st_w),
		.bmax_st(s2_bmax_st_w),
		.bmin_zun(s2_bmin_zun_w),
		.bmax_zun(s2_bmax_zun_w),
		.lt_32(s2_lt_32_w),
		.eq_32(s2_eq_32_w),
		.nan_32(s2_nan_w),
		.lt_24(s2_lt_24_w),
		.eq_24(s2_eq_24_w),
		.lt_16(s2_lt_16_w),
		.eq_16(s2_eq_16_w),
		.sc_slt_out(s2_sc_slt_w),
		.sc_seq_out(s2_sc_seq_w),
		.s_cmp(s2_s_cmp_w),
		.swr_fail(s2_swr_f_w),
		.swr_dpass(s2_swr_dp_w),
		.swr_dfail(s2_swr_df_w),
		.sch_fail(s2_sch_f_w),
		.sch_dpass(s2_sch_dp_w),
		.sch_dfail(s2_sch_df_w)
	);

	reg s2_bmin_st, s2_bmax_st, s2_bmin_zun, s2_bmax_zun;
	reg s2_lt_32, s2_eq_32, s2_nan, s2_lt_24, s2_eq_24, s2_lt_16, s2_eq_16;
	reg s2_s_cmp, s2_sch_f, s2_sch_dp, s2_sch_df;
	reg [7:0] s2_swr_f, s2_swr_dp, s2_swr_df;
	reg [23:0] s2_zu24;

	wire eval_pass;
	wire [31:0] eval_wword;
	wire [3:0] eval_wbe, eval_wbe_b;
	atg_rop_ds_eval_s2b #(
		.ENABLE_DEPTH_BOUNDS(ENABLE_DEPTH_BOUNDS),
		.ENABLE_DEPTH32F(ENABLE_DEPTH32F),
		.ENABLE_DEPTH24_S8(ENABLE_DEPTH24_S8),
		.ENABLE_DEPTH16(ENABLE_DEPTH16)
	) u_eval_s2b (
		.depth(depth),
		.d24_vec(d24_rep_bus),
		.d32_vec(d32_rep_bus),
		.zf(s2_zf),
		.zu24(s2_zu24),
		.zu16(s2_zu16),
		.bmin_st(s2_bmin_st),
		.bmax_st(s2_bmax_st),
		.bmin_zun(s2_bmin_zun),
		.bmax_zun(s2_bmax_zun),
		.lt_32(s2_lt_32),
		.eq_32(s2_eq_32),
		.nan_32(s2_nan),
		.lt_24(s2_lt_24),
		.eq_24(s2_eq_24),
		.lt_16(s2_lt_16),
		.eq_16(s2_eq_16),
		.s_cmp(s2_s_cmp),
		.swr_fail(s2_swr_f),
		.swr_dpass(s2_swr_dp),
		.swr_dfail(s2_swr_df),
		.sch_fail(s2_sch_f),
		.sch_dpass(s2_sch_dp),
		.sch_dfail(s2_sch_df),
		.pass(eval_pass),
		.wword(eval_wword),
		.wbe(eval_wbe),
		.wbe_b(eval_wbe_b)
	);

	/* Registered debug color expansion (fanout of dbg_color_lo/hi <= 16, fanout of dbgf_r <= 4) */
	wire [31:0] dbgf_ch3_lo = rom_unorm8[dbg_color_lo[31:24]];
	wire [31:0] dbgf_ch3_hi = rom_unorm8[dbg_color_hi[31:24]];
	wire [31:0] dbgf_ch2_lo = rom_unorm8[dbg_color_lo[23:16]];
	wire [31:0] dbgf_ch2_hi = rom_unorm8[dbg_color_hi[23:16]];
	wire [31:0] dbgf_ch1_lo = rom_unorm8[dbg_color_lo[15:8]];
	wire [31:0] dbgf_ch1_hi = rom_unorm8[dbg_color_hi[15:8]];
	wire [31:0] dbgf_ch0_lo = rom_unorm8[dbg_color_lo[7:0]];
	wire [31:0] dbgf_ch0_hi = rom_unorm8[dbg_color_hi[7:0]];
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [127:0] dbgf_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			dbgf_r <= 128'd0;
		end else begin
			dbgf_r <= {
				dbgf_ch3_hi[31:16], dbgf_ch3_lo[15:0],
				dbgf_ch2_hi[31:16], dbgf_ch2_lo[15:0],
				dbgf_ch1_hi[31:16], dbgf_ch1_lo[15:0],
				dbgf_ch0_hi[31:16], dbgf_ch0_lo[15:0]
			};
		end
	end

	wire take_q   = (st == S_IDLE) && !sess_abort && q_valid;
	wire take_eds = (ENABLE_EARLY_DS != 0) && (st == S_IDLE) && !sess_abort && !q_valid && eds_req_valid;
	wire take_any = take_q || take_eds;
	wire late_skip_ds = (ENABLE_EARLY_DS != 0) && fs_force_early_tests && !q_dbg;
	wire [31:0] in_xy      = take_eds ? eds_req_xy     : q_xy;
	wire [15:0] in_smask   = take_eds ? eds_req_smask  : q_smask;
	wire [511:0] in_sdepth = take_eds ? eds_req_sdepth : q_sdepth;
	wire in_front          = take_eds ? eds_req_front  : q_front;
	wire [11:0] in_layer   = take_eds ? eds_req_layer  : q_layer;
	wire [4:0] in_beat     = take_eds ? 5'b00001       : q_beat;
	wire in_dbg            = take_eds ? 1'b0           : q_dbg;

	assign q_ready = (st == S_IDLE) && !sess_abort;
	assign eds_req_ready = (ENABLE_EARLY_DS != 0) && (st == S_IDLE) && !q_valid && !sess_abort;
	assign d_occ_skip = r_skip_occ;
	assign busy = (st != S_IDLE) || d_valid || req_valid || wait_rsp || eds_rsp_valid;
	assign req_tag = 8'd0;

	localparam integer N_L16 = LINE_BYTES / 2;
	wire is_s_test3 = (st == S_TEST3);
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [17:0] is_s3_rep;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			is_s3_rep <= 18'd0;
		end else begin
			is_s3_rep[8:0]  <= {9{st_rep[4] == S_TEST2B}};
			is_s3_rep[17:9] <= {9{st_rep[7] == S_TEST2B}};
		end
	end

	/* Per-byte write enable in S_TEST3 using replicated test_bo_rep, test_wbe_rep, test_mask_rep, d16_buf */
	wire [LINE_BYTES-1:0] s3_byte_we;
	genvar gk;
	generate
	for (gk = 0; gk < LINE_BYTES; gk = gk + 1) begin : g_s3_bwe
		localparam integer G_Q = (gk * 8) / LINE_BYTES;
		wire [LINE_SHIFT-1:0] bo_q = test_bo_rep[G_Q];
		wire [3:0] wbe_q = test_wbe_rep[G_Q];
		wire m_q = test_mask_rep[G_Q];
		wire d16_q = d16_buf[12 + G_Q];
		wire [LINE_SHIFT-1:2] k_w = gk[LINE_SHIFT-1:2];
		wire k_h = gk[1];
		wire [1:0] b_idx = d16_q ? {1'b0, gk[0]} : gk[1:0];
		assign s3_byte_we[gk] = is_s3_rep[G_Q] && m_q && (k_w == bo_q[LINE_SHIFT-1:2]) &&
			(!d16_q || (k_h == bo_q[1])) && wbe_q[b_idx];
	end
	endgenerate

	wire [1:0] en_addr_buf, en_rline_buf;

`ifdef SYNTH_KINTEX7
	wire en_row_addr = (st == S_ROW) && (mask[8 * r_rep[4] +: 8] != 8'd0);
	wire en_req_line = (st == S_RD) && !wait_rsp && !req_valid && !sess_abort;
	wire en_idle_qv = take_q;
	wire en_idle_any = take_any;
	wire en_idle_qf = (take_q && q_beat[0]) || take_eds;
	wire en_rd_rsp = (st == S_RD) && wait_rsp && rsp_valid;
	wire [4:0] en_col_mid;
	wire [67:0] en_col_leaf;
	wire [2:0] en_qf_mid;
	wire [32:0] en_qf_leaf;
	wire [1:0] en_rd_mid;
	wire [N_L16-1:0] en_rd_leaf;
	wire [31:0] q_dbg_leaf;
	wire [1:0] q_dbg_mid;
	wire [LINE_BYTES-1:0] s3_bwe_leaf;
	genvar g_cm, g_cl, g_cq;
	generate
	for (g_cm = 0; g_cm < 2; g_cm = g_cm + 1) begin : g_buf_ar
		LUT1 #(.INIT(2'h2)) u_adr (.I0(en_row_addr), .O(en_addr_buf[g_cm]));
		LUT1 #(.INIT(2'h2)) u_rln (.I0(en_req_line), .O(en_rline_buf[g_cm]));
	end
	for (g_cm = 0; g_cm < 5; g_cm = g_cm + 1) begin : g_mid_col
		LUT1 #(.INIT(2'h2)) u_mcol (
			.I0(en_idle_qv), .O(en_col_mid[g_cm])
		);
	end
	for (g_cl = 0; g_cl < 68; g_cl = g_cl + 1) begin : g_leaf_col
		LUT1 #(.INIT(2'h2)) u_lcol (
			.I0(en_col_mid[g_cl / 14]), .O(en_col_leaf[g_cl])
		);
	end
	for (g_cm = 0; g_cm < 2; g_cm = g_cm + 1) begin : g_mid_dbg
		LUT1 #(.INIT(2'h2)) u_mdbg (
			.I0(q_dbg), .O(q_dbg_mid[g_cm])
		);
	end
	for (g_cl = 0; g_cl < 32; g_cl = g_cl + 1) begin : g_leaf_dbg
		LUT1 #(.INIT(2'h2)) u_ldbg (
			.I0(q_dbg_mid[g_cl / 16]), .O(q_dbg_leaf[g_cl])
		);
	end
	wire [511:0] dbg_quad_col = {4{dbgf_r}};
	for (g_cq = 0; g_cq < 32; g_cq = g_cq + 1) begin : g_reg_dcol
		always @(posedge clk) begin
			if (en_col_leaf[g_cq])
				d_color_r[16 * g_cq +: 16] <= q_dbg_leaf[g_cq] ?
					dbg_quad_col[16 * g_cq +: 16] : q_color[16 * g_cq +: 16];
		end
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync)
				d_color1_r[16 * g_cq +: 16] <= 16'd0;
			else if (en_col_leaf[32 + g_cq])
				d_color1_r[16 * g_cq +: 16] <= q_color1[16 * g_cq +: 16];
		end
	end
	for (g_cq = 0; g_cq < 2; g_cq = g_cq + 1) begin : g_reg_dxy
		always @(posedge clk) begin
			if (en_col_leaf[64 + g_cq])
				d_xy[16 * g_cq +: 16] <= q_xy[16 * g_cq +: 16];
			if (en_idle_any)
				ds_xy_int[16 * g_cq +: 16] <= in_xy[16 * g_cq +: 16];
		end
	end

	/* Buffer en_idle_qf for z depth buffer and mask[15:0] */
	for (g_cm = 0; g_cm < 3; g_cm = g_cm + 1) begin : g_mid_qf
		LUT1 #(.INIT(2'h2)) u_mqf (
			.I0(en_idle_qf), .O(en_qf_mid[g_cm])
		);
	end
	for (g_cl = 0; g_cl < 33; g_cl = g_cl + 1) begin : g_leaf_qf
		LUT1 #(.INIT(2'h2)) u_lqf (
			.I0(en_qf_mid[g_cl / 11]), .O(en_qf_leaf[g_cl])
		);
	end
	if (ENABLE_MSAA != 0) begin : g_z_msaa
		reg [511:0] z;
		wire [3:0] sb_buf [0:7];
		genvar g_sb;
		for (g_cq = 0; g_cq < 32; g_cq = g_cq + 1) begin : g_reg_z
			always @(posedge clk) begin
				if (en_qf_leaf[g_cq])
					z[16 * g_cq +: 16] <= in_sdepth[16 * g_cq +: 16];
			end
		end
		for (g_sb = 0; g_sb < 8; g_sb = g_sb + 1) begin : g_buf_sb
			LUT1 #(.INIT(2'h2)) u_sb0 (.I0(sb[0]), .O(sb_buf[g_sb][0]));
			LUT1 #(.INIT(2'h2)) u_sb1 (.I0(sb[1]), .O(sb_buf[g_sb][1]));
			LUT1 #(.INIT(2'h2)) u_sb2 (.I0(sb[2]), .O(sb_buf[g_sb][2]));
			LUT1 #(.INIT(2'h2)) u_sb3 (.I0(sb[3]), .O(sb_buf[g_sb][3]));
			assign zl[4 * g_sb +: 4] = z[32 * sb_buf[g_sb] + 4 * g_sb +: 4];
		end
	end else begin : g_z_1x
		reg [127:0] z_1x;
		wire [1:0] ln_buf [0:7];
		genvar g_sb;
		for (g_cq = 0; g_cq < 8; g_cq = g_cq + 1) begin : g_reg_z
			always @(posedge clk) begin
				if (en_qf_leaf[g_cq])
					z_1x[16 * g_cq +: 16] <= in_sdepth[128 * (g_cq / 2) + 16 * (g_cq % 2) +: 16];
			end
		end
		for (g_sb = 0; g_sb < 8; g_sb = g_sb + 1) begin : g_buf_sb
			LUT1 #(.INIT(2'h2)) u_ln0 (.I0(lane[0]), .O(ln_buf[g_sb][0]));
			LUT1 #(.INIT(2'h2)) u_ln1 (.I0(lane[1]), .O(ln_buf[g_sb][1]));
			assign zl[4 * g_sb +: 4] = z_1x[32 * ln_buf[g_sb] + 4 * g_sb +: 4];
		end
		wire unused_z1x = &{1'b0, en_qf_leaf[31:8], in_sdepth};
	end
	always @(posedge clk) begin
		if (en_qf_leaf[32])
			mask <= in_smask;
	end

	/* Buffer en_rd_rsp for line and req_be */
	for (g_cm = 0; g_cm < 2; g_cm = g_cm + 1) begin : g_mid_rd
		LUT1 #(.INIT(2'h2)) u_mrd (
			.I0(en_rd_rsp), .O(en_rd_mid[g_cm])
		);
	end
	for (g_cl = 0; g_cl < N_L16; g_cl = g_cl + 1) begin : g_leaf_rd
		LUT1 #(.INIT(2'h2)) u_lrd (
			.I0(en_rd_mid[g_cl / (N_L16 / 2)]), .O(en_rd_leaf[g_cl])
		);
	end
	for (g_cq = 0; g_cq < N_L16; g_cq = g_cq + 1) begin : g_reg_line
		always @(posedge clk) begin
			if (en_rd_leaf[g_cq]) begin
				line_r[16 * g_cq +: 16] <= rsp_rdata[16 * g_cq +: 16];
				req_be[2 * g_cq +: 2] <= 2'b00;
			end else begin
				if (s3_bwe_leaf[2 * g_cq])
					req_be[2 * g_cq] <= 1'b1;
				if (s3_bwe_leaf[2 * g_cq + 1])
					req_be[2 * g_cq + 1] <= 1'b1;
			end
		end
	end

	for (g_cl = 0; g_cl < LINE_BYTES; g_cl = g_cl + 1) begin : g_s3_buf
		LUT1 #(.INIT(2'h2)) u_s3b (.I0(s3_byte_we[g_cl]), .O(s3_bwe_leaf[g_cl]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire en_row_addr = (st == S_ROW) && (mask[8 * r_rep[4] +: 8] != 8'd0);
	wire en_req_line = (st == S_RD) && !wait_rsp && !req_valid && !sess_abort;
	wire en_idle_qv = take_q;
	wire en_idle_any = take_any;
	wire en_idle_qf = (take_q && q_beat[0]) || take_eds;
	wire en_rd_rsp = (st == S_RD) && wait_rsp && rsp_valid;
	wire [4:0] en_col_mid;
	wire [67:0] en_col_leaf;
	wire [2:0] en_qf_mid;
	wire [32:0] en_qf_leaf;
	wire [1:0] en_rd_mid;
	wire [N_L16-1:0] en_rd_leaf;
	wire [31:0] q_dbg_leaf;
	wire [1:0] q_dbg_mid;
	wire [LINE_BYTES-1:0] s3_bwe_leaf;
	genvar g_cm, g_cl, g_cq;
	generate
	for (g_cm = 0; g_cm < 2; g_cm = g_cm + 1) begin : g_buf_ar
		assign en_addr_buf[g_cm] = en_row_addr;
		assign en_rline_buf[g_cm] = en_req_line;
	end
	for (g_cm = 0; g_cm < 5; g_cm = g_cm + 1) begin : g_mid_col
		assign en_col_mid[g_cm] = en_idle_qv;
	end
	for (g_cl = 0; g_cl < 68; g_cl = g_cl + 1) begin : g_leaf_col
		assign en_col_leaf[g_cl] = en_col_mid[g_cl / 14];
	end
	for (g_cm = 0; g_cm < 2; g_cm = g_cm + 1) begin : g_mid_dbg
		assign q_dbg_mid[g_cm] = q_dbg;
	end
	for (g_cl = 0; g_cl < 32; g_cl = g_cl + 1) begin : g_leaf_dbg
		assign q_dbg_leaf[g_cl] = q_dbg_mid[g_cl / 16];
	end
	wire [511:0] dbg_quad_col = {4{dbgf_r}};
	for (g_cq = 0; g_cq < 32; g_cq = g_cq + 1) begin : g_reg_dcol
		always @(posedge clk) begin
			if (en_col_leaf[g_cq])
				d_color_r[16 * g_cq +: 16] <= q_dbg_leaf[g_cq] ?
					dbg_quad_col[16 * g_cq +: 16] : q_color[16 * g_cq +: 16];
		end
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync)
				d_color1_r[16 * g_cq +: 16] <= 16'd0;
			else if (en_col_leaf[32 + g_cq])
				d_color1_r[16 * g_cq +: 16] <= q_color1[16 * g_cq +: 16];
		end
	end
	for (g_cq = 0; g_cq < 2; g_cq = g_cq + 1) begin : g_reg_dxy
		always @(posedge clk) begin
			if (en_col_leaf[64 + g_cq])
				d_xy[16 * g_cq +: 16] <= q_xy[16 * g_cq +: 16];
			if (en_idle_any)
				ds_xy_int[16 * g_cq +: 16] <= in_xy[16 * g_cq +: 16];
		end
	end

	/* Buffer en_idle_qf for z depth buffer and mask[15:0] */
	for (g_cm = 0; g_cm < 3; g_cm = g_cm + 1) begin : g_mid_qf
		assign en_qf_mid[g_cm] = en_idle_qf;
	end
	for (g_cl = 0; g_cl < 33; g_cl = g_cl + 1) begin : g_leaf_qf
		assign en_qf_leaf[g_cl] = en_qf_mid[g_cl / 11];
	end
	if (ENABLE_MSAA != 0) begin : g_z_msaa
		reg [511:0] z;
		wire [3:0] sb_buf [0:7];
		genvar g_sb;
		for (g_cq = 0; g_cq < 32; g_cq = g_cq + 1) begin : g_reg_z
			always @(posedge clk) begin
				if (en_qf_leaf[g_cq])
					z[16 * g_cq +: 16] <= in_sdepth[16 * g_cq +: 16];
			end
		end
		for (g_sb = 0; g_sb < 8; g_sb = g_sb + 1) begin : g_buf_sb
			assign sb_buf[g_sb][0] = sb[0];
			assign sb_buf[g_sb][1] = sb[1];
			assign sb_buf[g_sb][2] = sb[2];
			assign sb_buf[g_sb][3] = sb[3];
			assign zl[4 * g_sb +: 4] = z[32 * sb_buf[g_sb] + 4 * g_sb +: 4];
		end
	end else begin : g_z_1x
		reg [127:0] z_1x;
		genvar g_sb;
		for (g_cq = 0; g_cq < 8; g_cq = g_cq + 1) begin : g_reg_z
			always @(posedge clk) begin
				if (en_qf_leaf[g_cq])
					z_1x[16 * g_cq +: 16] <= in_sdepth[128 * (g_cq / 2) + 16 * (g_cq % 2) +: 16];
			end
		end
		for (g_sb = 0; g_sb < 8; g_sb = g_sb + 1) begin : g_buf_sb
			assign zl[4 * g_sb +: 4] = z_1x[32 * lane + 4 * g_sb +: 4];
		end
		wire unused_z1x = &{1'b0, en_qf_leaf[31:8], in_sdepth};
	end
	always @(posedge clk) begin
		if (en_qf_leaf[32])
			mask <= in_smask;
	end

	/* Buffer en_rd_rsp for line and req_be */
	for (g_cm = 0; g_cm < 2; g_cm = g_cm + 1) begin : g_mid_rd
		assign en_rd_mid[g_cm] = en_rd_rsp;
	end
	for (g_cl = 0; g_cl < N_L16; g_cl = g_cl + 1) begin : g_leaf_rd
		assign en_rd_leaf[g_cl] = en_rd_mid[g_cl / (N_L16 / 2)];
	end
	for (g_cq = 0; g_cq < N_L16; g_cq = g_cq + 1) begin : g_reg_line
		always @(posedge clk) begin
			if (en_rd_leaf[g_cq]) begin
				line_r[16 * g_cq +: 16] <= rsp_rdata[16 * g_cq +: 16];
				req_be[2 * g_cq +: 2] <= 2'b00;
			end else begin
				if (s3_bwe_leaf[2 * g_cq])
					req_be[2 * g_cq] <= 1'b1;
				if (s3_bwe_leaf[2 * g_cq + 1])
					req_be[2 * g_cq + 1] <= 1'b1;
			end
		end
	end

	for (g_cl = 0; g_cl < LINE_BYTES; g_cl = g_cl + 1) begin : g_s3_buf
		assign s3_bwe_leaf[g_cl] = s3_byte_we[g_cl];
	end
	endgenerate
`else
	assign en_addr_buf[0] = (st_rep[1] == S_ROW) && ((r_r4_rep[0] ? mask[11:8] : mask[3:0]) != 4'd0 || (r_r4_rep[4] ? mask[15:12] : mask[7:4]) != 4'd0);
	assign en_addr_buf[1] = (st_rep[2] == S_ROW) && ((r_r4_rep[1] ? mask[11:8] : mask[3:0]) != 4'd0 || (r_r4_rep[5] ? mask[15:12] : mask[7:4]) != 4'd0);
	assign en_rline_buf[0] = (st_rep[3] == S_RD) && !wait_rsp_rep[1] && !req_valid && !sess_abort;
	assign en_rline_buf[1] = (st_rep[5] == S_RD) && !wait_rsp_rep[2] && !req_valid && !sess_abort;
	wire [LINE_BYTES-1:0] s3_bwe_leaf = s3_byte_we;
	reg [511:0] q_color_d1, q_color_d2, q_color1_d1, q_color1_d2;
	reg [511:0] q_sdepth_d1, q_sdepth_d2, q_sdepth_d3;
	reg [LINE_BYTES*8-1:0] rsp_rdata_d1, rsp_rdata_d2;
	reg [31:0] q_xy_d1, q_xy_d2;
	reg [15:0] q_smask_d1, q_smask_d2;
	reg [4:0]  q_beat_d1;
	reg        q_beat0_lo_d1, q_beat0_hi_d1;
	reg [3:0] q_beat0_pm_d1;
	reg        q_front_d1, q_front_d2, q_dbg_d2_f;
	reg [15:0] q_dbg_d1;
	reg [127:0] q_dbg_d2;
	reg [15:0] cap_d1_a, cap_d1_b;
	reg [14:0] cap_d1_c;
	reg [2:0]  cap_d1_xy;
	reg [127:0] cap_d2_c0, cap_d2_c1;
	reg [22:0] cap_b0_d2_pre;
	reg [127:0] cap_b0_d3;
	reg [15:0] cap_rd_1;
	reg [127:0] cap_rd_2;
	reg [7:0]  cap_rd_2_be;
	reg [10:0] wait_rsp_rep;
	reg [17:0] idle_flag_y_rep;

	wire s_out_b0_lo = cap_d1_c[8] && q_beat0_lo_d1;
	wire s_out_b0_hi = cap_d1_c[8] && q_beat0_hi_d1;
	wire [3:0] cap_b0_pm;
	assign cap_b0_pm[0] = cap_d1_c[11] && q_beat0_pm_d1[0];
	assign cap_b0_pm[1] = cap_d1_c[12] && q_beat0_pm_d1[1];
	assign cap_b0_pm[2] = cap_d1_c[13] && q_beat0_pm_d1[2];
	assign cap_b0_pm[3] = cap_d1_c[14] && q_beat0_pm_d1[3];

	wire [511:0] dbg_quad_col = {4{dbgf_r}};
	genvar gac;
	generate
	for (gac = 0; gac < 128; gac = gac + 1) begin : g_asic_col_mux
		wire [3:0] c0_new = q_dbg_d2[gac] ? dbg_quad_col[4 * gac +: 4] : q_color_d2[4 * gac +: 4];
		assign d_color[4 * gac +: 4]  = cap_d2_c0[gac] ? c0_new : d_color_r[4 * gac +: 4];
		assign d_color1[4 * gac +: 4] = cap_d2_c1[gac] ? q_color1_d2[4 * gac +: 4] : d_color1_r[4 * gac +: 4];
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				d_color_r[4 * gac +: 4]  <= 4'd0;
				d_color1_r[4 * gac +: 4] <= 4'd0;
			end else begin
				if (cap_d2_c0[gac])
					d_color_r[4 * gac +: 4] <= c0_new;
				if (cap_d2_c1[gac])
					d_color1_r[4 * gac +: 4] <= q_color1_d2[4 * gac +: 4];
			end
		end
	end
	if (LINE_BYTES == 32) begin : g_asic_line32
		for (gac = 0; gac < 64; gac = gac + 1) begin : g_ln
			assign line[4 * gac +: 4] = cap_rd_2[gac] ? rsp_rdata_d2[4 * gac +: 4] : line_r[4 * gac +: 4];
			always @(posedge clk) begin
				if (cap_rd_2[gac])
					line_r[4 * gac +: 4] <= rsp_rdata_d2[4 * gac +: 4];
			end
		end
		wire unused_cap_rd2 = &{1'b0, cap_rd_2[127:64]};
	end else begin : g_asic_line64
		for (gac = 0; gac < 128; gac = gac + 1) begin : g_ln
			assign line[4 * gac +: 4] = cap_rd_2[gac] ? rsp_rdata_d2[4 * gac +: 4] : line_r[4 * gac +: 4];
			always @(posedge clk) begin
				if (cap_rd_2[gac])
					line_r[4 * gac +: 4] <= rsp_rdata_d2[4 * gac +: 4];
			end
		end
	end
	if (ENABLE_MSAA != 0) begin : g_z_msaa
		reg [511:0] z;
		genvar g_sb;
		for (gac = 0; gac < 128; gac = gac + 1) begin : g_asic_z
			always @(posedge clk) begin
				if (cap_b0_d3[gac])
					z[4 * gac +: 4] <= q_sdepth_d3[4 * gac +: 4];
			end
		end
		for (g_sb = 0; g_sb < 32; g_sb = g_sb + 1) begin : g_buf_sb
			assign zl[g_sb] = z[32 * sb_z_rep[g_sb] + g_sb];
		end
	end else begin : g_z_1x
		reg [127:0] z_1x;
		genvar g_sb;
		for (gac = 0; gac < 32; gac = gac + 1) begin : g_asic_z
			always @(posedge clk) begin
				if (cap_b0_d3[gac])
					z_1x[4 * gac +: 4] <= q_sdepth_d3[128 * (gac / 8) + 4 * (gac % 8) +: 4];
			end
		end
		for (g_sb = 0; g_sb < 32; g_sb = g_sb + 1) begin : g_buf_sb
			assign zl[g_sb] = z_1x[32 * sb_z_rep[g_sb][3:2] + g_sb];
		end
		wire unused_z1x = &{1'b0, cap_b0_d3[127:32], q_sdepth_d3};
	end
	for (gac = 0; gac < LINE_BYTES; gac = gac + 1) begin : g_asic_be
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				req_be[gac] <= 1'b0;
			else if (cap_rd_2_be[(gac * 8) / LINE_BYTES])
				req_be[gac] <= 1'b0;
			else if (s3_bwe_leaf[gac])
				req_be[gac] <= 1'b1;
		end
	end
	endgenerate

	integer ia;
	always @(posedge clk) begin
		q_color_d1   <= q_color;
		q_color_d2   <= q_color_d1;
		q_color1_d1  <= q_color1;
		q_color1_d2  <= q_color1_d1;
		q_sdepth_d1  <= in_sdepth;
		q_sdepth_d2  <= q_sdepth_d1;
		q_sdepth_d3  <= q_sdepth_d2;
		rsp_rdata_d1 <= rsp_rdata;
		rsp_rdata_d2 <= rsp_rdata_d1;
		q_xy_d1       <= in_xy;
		q_xy_d2       <= q_xy_d1;
		q_smask_d1    <= in_smask;
		q_smask_d2    <= q_smask_d1;
		q_beat_d1     <= in_beat;
		q_beat0_lo_d1 <= in_beat[0];
		q_beat0_hi_d1 <= in_beat[0];
		q_beat0_pm_d1 <= {4{in_beat[0]}};
		q_front_d1    <= in_front;
		q_front_d2    <= q_front_d1;
		q_dbg_d1      <= {16{in_dbg}};
		q_dbg_d2_f    <= q_dbg_d1[0];
		for (ia = 0; ia < 128; ia = ia + 1)
			q_dbg_d2[ia] <= q_dbg_d1[ia / 8];
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			cap_d1_a      <= 16'd0;
			cap_d1_b      <= 16'd0;
			cap_d1_c      <= 15'd0;
			cap_d1_xy     <= 3'd0;
			cap_d2_c0     <= 128'd0;
			cap_d2_c1     <= 128'd0;
			cap_b0_d2_pre <= 23'd0;
			cap_b0_d3     <= 128'd0;
			cap_rd_1      <= 16'd0;
			cap_rd_2      <= 128'd0;
			cap_rd_2_be   <= 8'd0;
		end else if (sess_abort) begin
			cap_d1_a      <= 16'd0;
			cap_d1_b      <= 16'd0;
			cap_d1_c      <= 15'd0;
			cap_d1_xy     <= 3'd0;
			cap_d2_c0     <= 128'd0;
			cap_d2_c1     <= 128'd0;
			cap_b0_d2_pre <= 23'd0;
			cap_b0_d3     <= 128'd0;
			cap_rd_1      <= 16'd0;
			cap_rd_2      <= 128'd0;
			cap_rd_2_be   <= 8'd0;
		end else begin
			cap_d1_a  <= {16{(st_rep[0] == S_IDLE) && take_q}};
			cap_d1_b  <= {16{(st_rep[9] == S_IDLE) && take_q}};
			cap_d1_c  <= {15{(st_rep[10] == S_IDLE) && take_any}};
			cap_d1_xy <= {3{(st_rep[10] == S_IDLE) && take_q}};
			for (ia = 0; ia < 128; ia = ia + 1) begin
				cap_d2_c0[ia] <= cap_d1_a[ia / 8];
				cap_d2_c1[ia] <= cap_d1_b[ia / 8];
				cap_rd_2[ia]  <= cap_rd_1[ia / 8];
			end
			cap_b0_d2_pre[11:0]  <= {12{cap_d1_c[9] && q_beat0_lo_d1}};
			cap_b0_d2_pre[22:12] <= {11{cap_d1_c[10] && q_beat0_lo_d1}};
			for (ia = 0; ia < 128; ia = ia + 1)
				cap_b0_d3[ia] <= cap_b0_d2_pre[ia / 11];
			cap_rd_1[7:0]  <= {8{(st_rep[6] == S_RD) && wait_rsp_rep[0] && rsp_valid}};
			cap_rd_1[15:8] <= {8{(st_rep[6] == S_RD) && wait_rsp_rep[5] && rsp_valid}};
			cap_rd_2_be <= cap_rd_1[7:0];
		end
	end
	always @(posedge clk) begin : p_asic_xy
		if (cap_d1_xy[0]) d_xy[11:0]  <= q_xy_d1[11:0];
		if (cap_d1_xy[1]) d_xy[23:12] <= q_xy_d1[23:12];
		if (cap_d1_xy[2]) begin
			d_xy[31:24] <= q_xy_d1[31:24];
			d_beat      <= q_beat_d1;
		end
		if (cap_b0_d2_pre[12]) mask[7:0]        <= q_smask_d2[7:0];
		if (cap_b0_d2_pre[17]) mask[15:8]       <= q_smask_d2[15:8];
		if (cap_b0_d2_pre[13]) ds_xy_int[7:0]   <= q_xy_d2[7:0];
		if (cap_b0_d2_pre[18]) ds_xy_int[15:8]  <= q_xy_d2[15:8];
		if (cap_b0_d2_pre[14]) ds_xy_int[23:16] <= q_xy_d2[23:16];
		if (cap_b0_d2_pre[19]) ds_xy_int[31:24] <= q_xy_d2[31:24];
	end
`endif

	wire [31:0] eval_wword_pre = {
		d16_buf[7]  ? eval_wword[15:8] : eval_wword[31:24],
		d16_buf[11] ? eval_wword[7:0]  : eval_wword[23:16],
		eval_wword[15:0]
	};

	wire rb1_co_w = (row_base0_rb1[31] ^ ds_stride_add[31]) ? ~row_base1_comb[31] : row_base0_rb1[31];
	wire rd_co_w  = (cur_row_base[31] ^ r_xo[31]) ? ~row_addr[31] : cur_row_base[31];
	reg rb0_cy, rb1_cy, addr_cy;
	wire [31:0] ds_base_hi_p1;
	wire dsbhi_p1_co_unused;
	am_add #(.W(32)) u_dsbhi_p1 (.a(ds_base_hi_eff_w), .b(32'd0), .ci(1'b1), .s(ds_base_hi_p1), .co(dsbhi_p1_co_unused));
	wire [63:0] addr_ext = {addr_cy ? ds_base_hi_p1 : ds_base_hi_eff_w, addr};

	/* Registered pair line addresses computed at S_ROW_SETUP4 */
	wire [31:0] pair_addr0_w, pair_addr1_w;
	wire pair_co0_w, pair_co1_w;
	am_add #(.W(32)) u_pair_a0 (.a(row_base0), .b(r_xo), .ci(1'b0), .s(pair_addr0_w), .co(pair_co0_w));
	am_add #(.W(32)) u_pair_a1 (.a(row_base1), .b(r_xo), .ci(1'b0), .s(pair_addr1_w), .co(pair_co1_w));
	wire [63:0] pair_ext0_w = {(rb0_cy || pair_co0_w) ? ds_base_hi_p1 : ds_base_hi_eff_w, pair_addr0_w};
	wire [63:0] pair_ext1_w = {(rb1_cy || pair_co1_w) ? ds_base_hi_p1 : ds_base_hi_eff_w, pair_addr1_w};
	assign pair_row_nz_o  = r_row_nz;
	assign pair_row_sel_o = r_rep[4];
	assign ds_core_busy_o = (st != S_IDLE) || d_valid || eds_rsp_valid;
	assign ds_st_we_o     = st_we && (
		(st_idx == GHCI_S_DS_BASE) || (st_idx == GHCI_S_DS_BASE_HI) ||
		(st_idx == GHCI_S_DS_STRIDE) || (st_idx == S_DS_LAYER_STRIDE) ||
		(st_idx == GHCI_S_DEPTH) || (st_idx == GHCI_S_MS_CTRL)
	);
	/* Free-running datapath registers for row base setup and S_TEST0..S_TEST2B pipeline */
	always @(posedge clk) begin
		r_xo <= xo;
		yrs_r <= yrs_p3;
		row_base0 <= row_a;
		row_base0_rb1 <= row_a;
		rb0_cy <= ra_co;
		row_base1 <= row_base1_comb;
		rb1_cy <= rb0_cy || rb1_co_w;
		if ((st == S_RD) && !wait_rsp && !req_valid) begin
			pair_l0_o <= pair_ext0_w[ADDR_W - 1 : LINE_SHIFT];
			pair_l1_o <= pair_ext1_w[ADDR_W - 1 : LINE_SHIFT];
		end

		if (en_addr_buf[0]) addr[15:0]  <= row_addr[15:0];
		if (en_addr_buf[1]) begin
			addr[31:16] <= row_addr[31:16];
			addr_cy <= (r_row_sel[0] ? rb1_cy : rb0_cy) || rd_co_w;
		end
		if (en_rline_buf[0]) req_line[13:0] <= addr_ext[LINE_SHIFT + 13 : LINE_SHIFT];
		if (en_rline_buf[1]) req_line[ADDR_W - LINE_SHIFT - 1 : 14] <= addr_ext[ADDR_W - 1 : LINE_SHIFT + 14];

		/* S_TEST_PRE latches */
		r_bo <= bo;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
		begin : p_rbo_w
			integer ibo;
			for (ibo = 0; ibo < 32; ibo = ibo + 1)
				r_bo_w[ibo] <= bo_rep[ibo / 8][LINE_SHIFT-1:1];
		end
`endif
		r_sb <= sb;
`ifdef SYNTH_KINTEX7
		r_mask_sb <= mask[sb];
		r_mask_sb_a <= mask[sb];
		r_mask_sb_b <= mask[sb];
`elsif SYNTH_KINTEX_ULTRASCALE
		r_mask_sb <= mask[sb];
		r_mask_sb_a <= mask[sb];
		r_mask_sb_b <= mask[sb];
`else
		r_mask_sb <= 1'b0;
		r_mask_sb_a <= mask_ma_w;
		r_mask_sb_b <= mask_mb_w;
`endif
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
		begin : p_sbz_uncond
			integer izu;
			for (izu = 0; izu < 32; izu = izu + 1)
				sb_z_rep[izu] <= sb_z_pre[izu / 8];
		end
`endif

		/* S_TEST0 latches (inputs stationary throughout S_TEST0..S_TEST3) */
`ifdef SYNTH_KINTEX7
		test_stored[15:0] <= stored_lo;
		test_stored_k[15:0] <= stored_lo;
`elsif SYNTH_KINTEX_ULTRASCALE
		test_stored[15:0] <= stored_lo;
		test_stored_k[15:0] <= stored_lo;
`else
		test_stored[15:0] <= stored_lo_a;
		test_stored_k[15:0] <= stored_lo_k;
`endif
		if (d16_buf[9])
			test_stored[23:16] <= 8'd0;
		else
			test_stored[23:16] <= lword[23:16];
		if (d16_buf[22])
			test_stored_k[23:16] <= 8'd0;
		else
			test_stored_k[23:16] <= lword[23:16];
		if (d16_buf[10]) begin
			test_stored[31:24] <= 8'd0;
			test_ssign_rep <= 3'd0;
		end else begin
			test_stored[31:24] <= lword[31:24];
			test_ssign_rep <= {3{lword[31]}};
		end
		if (d16_buf[23])
			test_stored_k[31:24] <= 8'd0;
		else
			test_stored_k[31:24] <= lword[31:24];
		test_zl <= zl;
		test_zl_k <= zl;
		test_zl_p <= zl;
		test_zsign_rep <= {3{zl[31]}};
		begin : p_tbo
			integer itb;
			for (itb = 0; itb < 8; itb = itb + 1)
				test_bo_rep[itb] <= r_bo;
		end
		test_sb <= r_sb;
		test_sb_a <= r_sb[1:0]; test_sb_b <= r_sb[1:0];
		test_sb_c <= r_sb[1:0]; test_sb_d <= r_sb[1:0];
		test_sb_a2 <= r_sb[2]; test_sb_b2 <= r_sb[2];
		test_sb_c2 <= r_sb[2]; test_sb_d2 <= r_sb[2];
		test_sb3_a <= r_sb[3]; test_sb3_b <= r_sb[3];
		test_sb3_c <= r_sb[3]; test_sb3_d <= r_sb[3];
		test_mask_rep <= {{4{r_mask_sb_b}}, {4{r_mask_sb_a}}};
		test_mask_pm  <= {{2{r_mask_sb_b}}, {2{r_mask_sb_a}}};

		/* S_TEST0A latches */
		u24_s0a_p <= u24_p;
		u24_s0a_t <= sub30_w;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
		begin : p_amt_rep
			integer iam;
			for (iam = 0; iam < 7; iam = iam + 1)
				u24_amt_rep[iam] <= sub30_w;
		end
`endif
		zl_s0a_st <= zl_st_w;

		/* S_TEST0B latches */
		u24_stage0_hi <= u24_sh[47:24];
		u24_stage0_round <= u24_sh[23] && (zl_s0a_st || u24_sh[24]);
		u24_stage0_zero <= {3{u24_zero_w}};
		u24_stage0_max <= {3{u_max_w}};
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
		sb_s0_in_r <= sb_in;
		sb_s0_lo_all1 <= &sb_in[3:0];
		sb_s0_lo_all0 <= !(|sb_in[3:0]);
		sb_s0_inc_r <= {sinc_h1, sinc_lo};
		sb_s0_dec_r <= {sdec_h1, sdec_lo};
`endif

		/* S_TEST1 latches */
		test_zu24 <= u24_final;
		test_s_inc <= conv_s_inc;
		test_s_dec <= conv_s_dec;
		s1_sc_slt_r <= s2_sc_slt_w;
		s1_sc_seq_r <= s2_sc_seq_w;

		/* S_TEST2 latches */
		s2_bmin_st  <= s2_bmin_st_w;
		s2_bmax_st  <= s2_bmax_st_w;
		s2_bmin_zun <= s2_bmin_zun_w;
		s2_bmax_zun <= s2_bmax_zun_w;
		s2_lt_32    <= s2_lt_32_w;
		s2_eq_32    <= s2_eq_32_w;
		s2_nan      <= s2_nan_w;
		s2_lt_24    <= s2_lt_24_w;
		s2_eq_24    <= s2_eq_24_w;
		s2_lt_16    <= s2_lt_16_w;
		s2_eq_16    <= s2_eq_16_w;
		s2_s_cmp    <= s2_s_cmp_w;
		s2_swr_f    <= s2_swr_f_w;
		s2_swr_dp   <= s2_swr_dp_w;
		s2_swr_df   <= s2_swr_df_w;
		s2_sch_f    <= s2_sch_f_w;
		s2_sch_dp   <= s2_sch_dp_w;
		s2_sch_df   <= s2_sch_df_w;
		s2_zu24     <= test_zu24;

		/* S_TEST2B latches */
		test_wword_rep[0] <= eval_wword_pre;
		test_wword_rep[1] <= eval_wword_pre;
		test_pass <= eval_pass;
		test_pass_rep <= {4{eval_pass}};
		begin : p_twbe
			integer itw;
			for (itw = 0; itw < 4; itw = itw + 1) begin
				test_wbe_rep[itw]     <= eval_wbe;
				test_wbe_rep[4 + itw] <= eval_wbe_b;
			end
		end
	end

	/* S_TEST3 write data buffer: full per-byte line for MSAA/D16, or 2x32b odd/even pair for 1x 32-bit formats */
	generate
	if (ENABLE_MSAA != 0 || ENABLE_DEPTH16 != 0) begin : g_wdata_full
		reg [LINE_BYTES*8-1:0] req_wdata_r;
		integer kw;
		always @(posedge clk) begin
			for (kw = 0; kw < LINE_BYTES; kw = kw + 1) begin
				if (s3_bwe_leaf[kw])
					req_wdata_r[8 * kw +: 8] <= test_wword_rep[(kw * 2) / LINE_BYTES][8 * (kw % 4) +: 8];
			end
		end
		assign req_wdata = req_wdata_r;
	end else begin : g_wdata_1x32
		reg [31:0] wdata_even32, wdata_odd32;
		wire s3_en_32 = is_s3_rep[0] && test_mask_rep[0] && (test_wbe_rep[0] != 4'd0);
		always @(posedge clk) begin
			if (s3_en_32 && !test_bo_rep[0][2])
				wdata_even32 <= test_wword_rep[0];
			if (s3_en_32 && test_bo_rep[0][2])
				wdata_odd32 <= test_wword_rep[0];
		end
		assign req_wdata = {(LINE_BYTES / 8){wdata_odd32, wdata_even32}};
		wire unused_wdata_1x32 = &{1'b0, test_wword_rep[1]};
	end
	endgenerate

	/* Rule 1 fix: decouple st[2:1] from d_ready, and compute st[0], st[3], d_valid next-state
	 * via explicit single LUT4s on d_ready (so wb/cached_tag_x0/1 -> d_ready (3 LUTs) + 1 LUT = 4 LUTs) */
	reg [4:0] ds_st_next_nodr;
	reg [1:0] r_row_nz;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0] r_row_nz_rep [0:1];
	reg r_e_last;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	wire [15:0] eff_pm = {
		s_out_b0_hi ? q_smask_d1[15:8] : pm[15:8],
		s_out_b0_lo ? q_smask_d1[7:0]  : pm[7:0]
	};
`endif
	always @(*) begin
		ds_st_next_nodr = st;
		case (st)
		S_IDLE: begin
			if (sess_abort) begin
				ds_st_next_nodr = S_IDLE;
			end else if (take_eds) begin
				ds_st_next_nodr = (eds_req_smask == 16'd0 || !test) ? S_OUT : S_ROW_SETUP;
			end else if (take_q) begin
`ifdef MUT_DS_BEAT
				if (1'b0)
`else
				if (!q_beat[0])
`endif
					ds_st_next_nodr = S_OUT;
				else
					ds_st_next_nodr = (q_smask == 16'd0) ? S_IDLE : ((test && !late_skip_ds) ? S_ROW_SETUP : S_OUT);
			end else begin
				ds_st_next_nodr = S_IDLE;
			end
		end
		S_ROW_SETUP:  ds_st_next_nodr = S_ROW_SETUP1;
		S_ROW_SETUP1: ds_st_next_nodr = S_ROW_SETUP2;
		S_ROW_SETUP2: ds_st_next_nodr = S_ROW_SETUP3;
		S_ROW_SETUP3: ds_st_next_nodr = S_ROW_SETUP4;
		S_ROW_SETUP4: ds_st_next_nodr = S_ROW;
		S_ROW: begin
			if (r_row_nz[r_rep[4]])
				ds_st_next_nodr = S_RD;
			else if (r_rep[4])
				ds_st_next_nodr = S_OUT;
			else
				ds_st_next_nodr = S_ROW;
		end
`ifdef SYNTH_KINTEX7
		S_RD:       ds_st_next_nodr = (wait_rsp && rsp_valid) ? S_TEST_PRE : S_RD;
`elsif SYNTH_KINTEX_ULTRASCALE
		S_RD:       ds_st_next_nodr = (wait_rsp && rsp_valid) ? S_TEST_PRE : S_RD;
`else
		S_RD:       ds_st_next_nodr = (wait_rsp_rep[7] && rsp_valid) ? S_TEST_PRE : S_RD;
`endif
		S_TEST_PRE: ds_st_next_nodr = S_TEST0;
		S_TEST0:    ds_st_next_nodr = S_TEST0A;
		S_TEST0A:   ds_st_next_nodr = S_TEST0B;
		S_TEST0B:   ds_st_next_nodr = S_TEST1;
		S_TEST1:    ds_st_next_nodr = S_TEST2;
		S_TEST2:    ds_st_next_nodr = S_TEST2B;
		S_TEST2B:   ds_st_next_nodr = S_TEST3;
		S_TEST3:    ds_st_next_nodr = r_e_last ? S_WR : S_TEST_PRE;
		S_WR: begin
`ifdef SYNTH_KINTEX7
			if (!wr_any || (wait_rsp && rsp_valid))
`elsif SYNTH_KINTEX_ULTRASCALE
			if (!wr_any || (wait_rsp && rsp_valid))
`else
			if (!wr_any_rep[2] || (wait_rsp_rep[7] && rsp_valid))
`endif
				ds_st_next_nodr = r_rep[4] ? S_OUT : S_ROW;
			else
				ds_st_next_nodr = S_WR;
		end
		default: /* S_OUT when !d_valid */
`ifdef SYNTH_KINTEX7
			ds_st_next_nodr = (r_is_eds || pm == 16'd0) ? S_IDLE : S_OUT;
`elsif SYNTH_KINTEX_ULTRASCALE
			ds_st_next_nodr = (r_is_eds || pm == 16'd0) ? S_IDLE : S_OUT;
`else
			ds_st_next_nodr = (r_is_eds || eff_pm == 16'd0) ? S_IDLE : S_OUT;
`endif
		endcase
	end

	wire ds_st0_base = ds_st_next_nodr[0];
	wire ds_st3_base = ds_st_next_nodr[3];
`ifdef SYNTH_KINTEX7
	wire ds_dval_set = (st == S_OUT) && !r_is_eds && (pm != 16'd0);
`elsif SYNTH_KINTEX_ULTRASCALE
	wire ds_dval_set = (st == S_OUT) && !r_is_eds && (pm != 16'd0);
`else
	wire ds_dval_set = (st == S_OUT) && !r_is_eds && (eff_pm != 16'd0);
`endif
	wire ds_st0_next, ds_st3_next, ds_dval_next;
`ifdef SYNTH_KINTEX7
	LUT4 #(.INIT(16'h222E)) u_ds_st0 (
		.I0(ds_st0_base), .I1(d_valid), .I2(d_ready), .I3(rst_sync), .O(ds_st0_next)
	);
	LUT4 #(.INIT(16'h222E)) u_ds_st3 (
		.I0(ds_st3_base), .I1(d_valid), .I2(d_ready), .I3(rst_sync), .O(ds_st3_next)
	);
	LUT4 #(.INIT(16'h222E)) u_ds_dval (
		.I0(ds_dval_set), .I1(d_valid), .I2(d_ready), .I3(rst_sync), .O(ds_dval_next)
	);
`elsif SYNTH_KINTEX_ULTRASCALE
	assign ds_st0_next = |(((16'h222E) >> ({rst_sync, d_ready, d_valid, ds_st0_base})) & 1'b1);
	assign ds_st3_next = |(((16'h222E) >> ({rst_sync, d_ready, d_valid, ds_st3_base})) & 1'b1);
	assign ds_dval_next = |(((16'h222E) >> ({rst_sync, d_ready, d_valid, ds_dval_set})) & 1'b1);
`else
	assign ds_st0_next  = d_valid ? !d_ready : ds_st0_base;
	assign ds_st3_next  = d_valid ? !d_ready : ds_st3_base;
	assign ds_dval_next = d_valid ? !d_ready : ds_dval_set;
`endif

	wire [4:0] ds_st_next_full = {ds_st_next_nodr[4], ds_st3_next, ds_st_next_nodr[2:1], ds_st0_next};
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [1:0] d_valid_sm_rep;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			st      <= 5'd0;
			d_valid <= 1'b0;
			d_valid_sm_rep <= 2'd0;
			begin : p_st_rst
				integer isr;
				for (isr = 0; isr < 11; isr = isr + 1)
					st_rep[isr] <= 5'd0;
			end
		end else if (sess_abort) begin
			st      <= 5'd0;
			d_valid <= 1'b0;
			d_valid_sm_rep <= 2'd0;
			begin : p_st_abt
				integer isr;
				for (isr = 0; isr < 11; isr = isr + 1)
					st_rep[isr] <= 5'd0;
			end
		end else begin
			st[0]   <= ds_st0_next;
			st[3]   <= ds_st3_next;
			st[4]   <= ds_st_next_nodr[4];
			st[2:1] <= ds_st_next_nodr[2:1];
			d_valid <= ds_dval_next;
			d_valid_sm_rep <= {2{ds_dval_next}};
			begin : p_st_upd
				integer isu;
				for (isu = 0; isu < 11; isu = isu + 1)
					st_rep[isu] <= ds_st_next_full;
			end
		end
	end
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
	/* Direct low-depth check for next state == S_IDLE (<= 7 cmos3) */
	wire y_idle_stay = sess_abort || ((st_rep[7] == S_IDLE) && (!take_any || (take_q && q_beat[0] && (q_smask == 16'd0))));
	wire y_idle_exit = (st_rep[7] == S_OUT) && (r_is_eds || (d_valid ? d_ready : (eff_pm == 16'd0)));
	wire y_idle_nxt_a = y_idle_stay || y_idle_exit;
	wire y_idle_nxt_b = y_idle_stay || y_idle_exit;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			idle_flag_y_rep <= 18'h3FFFF;
		end else begin
			idle_flag_y_rep[8:0]  <= {9{y_idle_nxt_a}};
			idle_flag_y_rep[17:9] <= {9{y_idle_nxt_b}};
		end
	end
	always @(posedge clk) begin : p_y_rep
		integer iyr;
		for (iyr = 0; iyr < 9; iyr = iyr + 1) begin
			if (idle_flag_y_rep[2 * iyr])
				ds_xy_y_rep[iyr][7:0] <= in_xy[23:16];
			if (idle_flag_y_rep[2 * iyr + 1])
				ds_xy_y_rep[iyr][15:8] <= in_xy[31:24];
		end
	end

	/* Decoupled sb_z_pre, pm, d_smask, r_row_sel updates to keep st/wait_rsp/wr_any fanout <= 16 */
	wire r_rsel_set_a = ((st_rep[4] == S_ROW) && !r_row_nz_rep[1][r_r4_rep[3]] && !r_rep[4]) ||
		((st_rep[4] == S_WR) && (!wr_any_rep[0] || (wait_rsp_rep[3] && rsp_valid)));
	wire r_rsel_set_b = ((st_rep[5] == S_ROW) && !r_row_nz_rep[1][r_r4_rep[3]] && !r_rep[4]) ||
		((st_rep[5] == S_WR) && (!wr_any_rep[1] || (wait_rsp_rep[4] && rsp_valid)));
	wire [2:0] e_next_za = ms2_rep[3] ? {e_bo_rep[1][2] ^ e_bo_rep[1][0], 1'b0, ~e_bo_rep[1][0]} :
		ms4_rep[3] ?
		{e_bo_rep[1][2] ^ (e_bo_rep[1][1] & e_bo_rep[1][0]), e_bo_rep[1][1] ^ e_bo_rep[1][0], ~e_bo_rep[1][0]} :
		{~e_bo_rep[1][2], e_bo_rep[1][1:0]};
	wire [2:0] e_next_zb = ms2_rep[4] ? {e_bo_rep[2][2] ^ e_bo_rep[2][0], 1'b0, ~e_bo_rep[2][0]} :
		ms4_rep[4] ?
		{e_bo_rep[2][2] ^ (e_bo_rep[2][1] & e_bo_rep[2][0]), e_bo_rep[2][1] ^ e_bo_rep[2][0], ~e_bo_rep[2][0]} :
		{~e_bo_rep[2][2], e_bo_rep[2][1:0]};
	wire [3:0] pm_nib_clr = {
		is_s3_rep[11] && test_mask_pm[3] && !test_pass_rep[3] &&  test_sb3_d &&  test_sb_d2,
		is_s3_rep[10] && test_mask_pm[2] && !test_pass_rep[2] &&  test_sb3_c && !test_sb_c2,
		is_s3_rep[9]  && test_mask_pm[1] && !test_pass_rep[1] && !test_sb3_b &&  test_sb_b2,
		is_s3_rep[8]  && test_mask_pm[0] && !test_pass_rep[0] && !test_sb3_a && !test_sb_a2
	};
	wire take_q_nonfirst_w = take_q && !q_beat[0];
	wire [15:0] pm_nxt_w;
	genvar gpm;
	generate
	for (gpm = 0; gpm < 16; gpm = gpm + 1) begin : g_pm_nxt
		localparam integer PNG = gpm / 4;
		wire [1:0] sb_lo_g = (PNG == 0) ? test_sb_a : (PNG == 1) ? test_sb_b : (PNG == 2) ? test_sb_c : test_sb_d;
		wire clr_b = pm_nib_clr[PNG] && (sb_lo_g == gpm[1:0]);
		assign pm_nxt_w[gpm] = take_q_nonfirst_w ? pm_late[gpm] :
			(cap_b0_pm[PNG] ? q_smask_d1[gpm] : (clr_b ? 1'b0 : pm[gpm]));
	end
	endgenerate
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_row_sel <= 16'd0;
			sb_z_pre[0] <= 4'd0;
			sb_z_pre[1] <= 4'd0;
			sb_z_pre[2] <= 4'd0;
			sb_z_pre[3] <= 4'd0;
			pm <= 16'd0;
			pm_late <= 16'd0;
			d_smask <= 16'd0;
		end else if (sess_abort) begin
			r_row_sel <= 16'd0;
			pm <= 16'd0;
			pm_late <= 16'd0;
		end else begin
			if (cap_b0_d2_pre[16])      r_row_sel[7:0]  <= 8'h00;
			else if (r_rsel_set_a)      r_row_sel[7:0]  <= 8'hFF;
			if (cap_b0_d2_pre[20])      r_row_sel[15:8] <= 8'h00;
			else if (r_rsel_set_b)      r_row_sel[15:8] <= 8'hFF;

			if (st_rep[7] == S_RD) begin
				sb_z_pre[0] <= {r_r4_rep[2], 3'd0};
				sb_z_pre[1] <= {r_r4_rep[2], 3'd0};
			end else if (st_rep[7] == S_TEST2) begin
				sb_z_pre[0] <= {r_r4_rep[2], e_next_za};
				sb_z_pre[1] <= {r_r4_rep[2], e_next_za};
			end
			if (st_rep[8] == S_RD) begin
				sb_z_pre[2] <= {r_r4_rep[2], 3'd0};
				sb_z_pre[3] <= {r_r4_rep[2], 3'd0};
			end else if (st_rep[8] == S_TEST2) begin
				sb_z_pre[2] <= {r_r4_rep[2], e_next_zb};
				sb_z_pre[3] <= {r_r4_rep[2], e_next_zb};
			end

			pm <= pm_nxt_w;
			if (take_q && q_beat[0] && (q_smask == 16'd0))
				pm_late <= 16'd0;
			else if ((st_rep[10] == S_OUT) && !d_valid_sm_rep[0] && !r_is_eds &&
			         (cap_d1_xy[2] ? q_beat0_lo_d1 : d_beat[0]))
				pm_late <= eff_pm;

			if ((st_rep[10] == S_OUT) && !d_valid_sm_rep[0] && !r_is_eds)
				d_smask[7:0] <= s_out_b0_lo ? q_smask_d1[7:0] : pm[7:0];
			if ((st_rep[10] == S_OUT) && !d_valid_sm_rep[1] && !r_is_eds)
				d_smask[15:8] <= s_out_b0_hi ? q_smask_d1[15:8] : pm[15:8];
		end
	end
`endif

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			req_valid <= 1'b0;
			wait_rsp <= 1'b0;
			eds_rsp_valid <= 1'b0;
			eds_rsp_smask <= 16'd0;
			r_is_eds <= 1'b0;
			r_skip_occ <= 1'b0;
			r_layer_cur <= 12'd0;
			d_layer <= 12'd0;
`ifdef SYNTH_KINTEX7
			pm <= 16'd0;
			pm_late <= 16'd0;
			d_smask <= 16'd0;
			r_row_sel <= 16'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
			pm <= 16'd0;
			pm_late <= 16'd0;
			d_smask <= 16'd0;
			r_row_sel <= 16'd0;
`else
			wait_rsp_rep <= 11'd0;
`endif
			front_rep <= 8'd0;
			r_rep <= 5'd0;
			r_r4_rep <= 6'd0;
			wr_any <= 1'b0;
			wr_any_rep <= 6'd0;
			e <= 3'd0;
			begin : p_ebor_rst
				integer ieb;
				for (ieb = 0; ieb < 8; ieb = ieb + 1)
					e_bo_rep[ieb] <= 3'd0;
			end
			r_row_nz <= 2'd0;
			r_row_nz_rep[0] <= 2'd0;
			r_row_nz_rep[1] <= 2'd0;
			r_e_last <= 1'b0;
			req_write <= 1'b0;
		end else if (sess_abort) begin
			eds_rsp_valid <= 1'b0;
			r_is_eds <= 1'b0;
			r_skip_occ <= 1'b0;
			wr_any <= 1'b0;
			wr_any_rep <= 6'd0;
`ifdef SYNTH_KINTEX7
			pm <= 16'd0;
			pm_late <= 16'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
			pm <= 16'd0;
			pm_late <= 16'd0;
`endif
			if (req_valid && req_ready) begin
				req_valid <= 1'b0;
				wait_rsp <= 1'b1;
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
				wait_rsp_rep <= 11'h7FF;
`endif
`endif
			end else if (wait_rsp && rsp_valid) begin
				wait_rsp <= 1'b0;
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
				wait_rsp_rep <= 11'd0;
`endif
`endif
			end
		end else begin
			eds_rsp_valid <= 1'b0;
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			if (cap_b0_d2_pre[15]) begin
				r_row_nz <= {|q_smask_d2[15:8], |q_smask_d2[7:0]};
				r_row_nz_rep[0] <= {|q_smask_d2[15:8], |q_smask_d2[7:0]};
				r_row_nz_rep[1] <= {|q_smask_d2[15:8], |q_smask_d2[7:0]};
				front_rep <= {8{q_front_d2 || q_dbg_d2_f}};
			end
			if (cap_b0_d2_pre[21]) r_rep    <= 5'd0;
			if (cap_b0_d2_pre[22]) r_r4_rep <= 6'd0;
`endif
`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
`else
			if (st_rep[3] == S_RD) begin
				if (!wait_rsp_rep[5] && req_valid && req_ready)
					wait_rsp_rep[5:0] <= 6'h3F;
				else if (wait_rsp_rep[5] && rsp_valid)
					wait_rsp_rep[5:0] <= 6'd0;
			end else if ((st_rep[3] == S_WR) && wr_any_rep[0]) begin
				if (!wait_rsp_rep[5] && req_valid && req_ready)
					wait_rsp_rep[5:0] <= 6'h3F;
				else if (wait_rsp_rep[5] && rsp_valid)
					wait_rsp_rep[5:0] <= 6'd0;
			end
			if (st_rep[4] == S_RD) begin
				if (!wait_rsp_rep[6] && req_valid && req_ready)
					wait_rsp_rep[10:6] <= 5'h1F;
				else if (wait_rsp_rep[6] && rsp_valid)
					wait_rsp_rep[10:6] <= 5'd0;
			end else if ((st_rep[4] == S_WR) && wr_any_rep[1]) begin
				if (!wait_rsp_rep[6] && req_valid && req_ready)
					wait_rsp_rep[10:6] <= 5'h1F;
				else if (wait_rsp_rep[6] && rsp_valid)
					wait_rsp_rep[10:6] <= 5'd0;
			end
			if ((st_rep[6] == S_RD) && !wait_rsp_rep[6]) begin
				wr_any <= 1'b0;
				wr_any_rep <= 6'd0;
				e <= 3'd0;
				r_e_last <= 1'b0;
			end
			if ((st_rep[6] == S_RD) && !wait_rsp_rep[8]) begin
				e_bo_rep[0] <= 3'd0;
				e_bo_rep[1] <= 3'd0;
				e_bo_rep[6] <= 3'd0;
			end
			if ((st_rep[7] == S_RD) && !wait_rsp_rep[9]) begin
				e_bo_rep[2] <= 3'd0;
				e_bo_rep[3] <= 3'd0;
				e_bo_rep[4] <= 3'd0;
				e_bo_rep[5] <= 3'd0;
				e_bo_rep[7] <= 3'd0;
			end
			if (is_s3_rep[12]) begin
				e <= e_next;
				r_e_last <= (e_next == (ms2_rep[2] ? 3'd5 : ms4_rep[2] ? 3'd7 : 3'd4));
			end
			begin : p_ebor_n
				integer ien;
				for (ien = 0; ien < 4; ien = ien + 1) begin
					if (is_s3_rep[13 + (ien / 2)])
						e_bo_rep[ien] <= {
							ms2_rep[2] ? (e_bo_rep[ien][2] ^ e_bo_rep[ien][0]) : ms4_rep[2] ? (e_bo_rep[ien][2] ^ (e_bo_rep[ien][1] & e_bo_rep[ien][0])) : ~e_bo_rep[ien][2],
							ms2_rep[2] ? 1'b0 : ms4_rep[2] ? (e_bo_rep[ien][1] ^ e_bo_rep[ien][0]) : e_bo_rep[ien][1],
							(ms2_rep[2] || ms4_rep[2]) ? ~e_bo_rep[ien][0] : e_bo_rep[ien][0]};
				end
				for (ien = 4; ien < 8; ien = ien + 1) begin
					if (is_s3_rep[13 + (ien / 2)])
						e_bo_rep[ien] <= {
							ms2_rep[6] ? (e_bo_rep[ien][2] ^ e_bo_rep[ien][0]) : ms4_rep[6] ? (e_bo_rep[ien][2] ^ (e_bo_rep[ien][1] & e_bo_rep[ien][0])) : ~e_bo_rep[ien][2],
							ms2_rep[6] ? 1'b0 : ms4_rep[6] ? (e_bo_rep[ien][1] ^ e_bo_rep[ien][0]) : e_bo_rep[ien][1],
							(ms2_rep[6] || ms4_rep[6]) ? ~e_bo_rep[ien][0] : e_bo_rep[ien][0]};
				end
			end
`endif
			case (st)
			S_IDLE:
				if (take_eds) begin
					r_is_eds <= 1'b1;
					r_skip_occ <= 1'b0;
					r_layer_cur <= eds_req_layer;
`ifdef SYNTH_KINTEX7
					pm <= eds_req_smask;
					front_rep <= {8{eds_req_front}};
					r_row_nz <= {|eds_req_smask[15:8], |eds_req_smask[7:0]};
					r_row_nz_rep[0] <= {|eds_req_smask[15:8], |eds_req_smask[7:0]};
					r_row_nz_rep[1] <= {|eds_req_smask[15:8], |eds_req_smask[7:0]};
					r_rep <= 5'd0;
					r_r4_rep <= 6'd0;
					r_row_sel <= 16'd0;
`elsif SYNTH_KINTEX_ULTRASCALE
					pm <= eds_req_smask;
					front_rep <= {8{eds_req_front}};
					r_row_nz <= {|eds_req_smask[15:8], |eds_req_smask[7:0]};
					r_row_nz_rep[0] <= {|eds_req_smask[15:8], |eds_req_smask[7:0]};
					r_row_nz_rep[1] <= {|eds_req_smask[15:8], |eds_req_smask[7:0]};
					r_rep <= 5'd0;
					r_r4_rep <= 6'd0;
					r_row_sel <= 16'd0;
`endif
				end else if (take_q) begin
					r_is_eds <= 1'b0;
					r_skip_occ <= late_skip_ds;
					r_layer_cur <= q_layer;
					d_layer <= q_layer;
`ifdef SYNTH_KINTEX7
					d_beat <= q_beat;
`ifdef MUT_DS_BEAT
					if (1'b1) begin
`else
					if (q_beat[0]) begin
`endif
						pm <= q_smask;
						if (q_smask == 16'd0)
							pm_late <= 16'd0;
						front_rep <= {8{q_front || q_dbg}};
						r_row_nz <= {|q_smask[15:8], |q_smask[7:0]};
						r_row_nz_rep[0] <= {|q_smask[15:8], |q_smask[7:0]};
						r_row_nz_rep[1] <= {|q_smask[15:8], |q_smask[7:0]};
						r_rep <= 5'd0;
						r_r4_rep <= 6'd0;
						r_row_sel <= 16'd0;
					end else begin
						pm <= pm_late;
					end
`elsif SYNTH_KINTEX_ULTRASCALE
`ifdef MUT_DS_BEAT
					if (1'b1) begin
`else
					if (q_beat[0]) begin
`endif
						pm <= q_smask;
						if (q_smask == 16'd0)
							pm_late <= 16'd0;
						front_rep <= {8{q_front || q_dbg}};
						r_row_nz <= {|q_smask[15:8], |q_smask[7:0]};
						r_row_nz_rep[0] <= {|q_smask[15:8], |q_smask[7:0]};
						r_row_nz_rep[1] <= {|q_smask[15:8], |q_smask[7:0]};
						r_rep <= 5'd0;
						r_r4_rep <= 6'd0;
						r_row_sel <= 16'd0;
					end else begin
						pm <= pm_late;
					end
`endif
				end
			S_ROW_SETUP:  begin end
			S_ROW_SETUP1: begin end
			S_ROW_SETUP2: begin end
			S_ROW_SETUP3: begin end
			S_ROW_SETUP4: begin end
			S_ROW:
				/* the row's address; skip a row without lanes */
				if (!r_row_nz_rep[1][r_r4_rep[3]] && !r_rep[4]) begin
					r_rep <= 5'h1F;
					r_r4_rep <= 6'h3F;
`ifdef SYNTH_KINTEX7
					r_row_sel <= 16'hFFFF;
`elsif SYNTH_KINTEX_ULTRASCALE
					r_row_sel <= 16'hFFFF;
`endif
				end
			S_RD:
				if (!wait_rsp) begin
					if (!req_valid) begin
						req_valid <= 1'b1;
						req_write <= 1'b0;
					end else if (req_ready) begin
						req_valid <= 1'b0;
						wait_rsp <= 1'b1;
					end
				end else begin
					if (rsp_valid) begin
						wait_rsp <= 1'b0;
`ifdef SYNTH_KINTEX7
						wr_any <= 1'b0;
						wr_any_rep <= 3'd0;
						e <= 3'd0;
						r_e_last <= 1'b0;
`elsif SYNTH_KINTEX_ULTRASCALE
						wr_any <= 1'b0;
						wr_any_rep <= 3'd0;
						e <= 3'd0;
						r_e_last <= 1'b0;
`endif
					end
				end
			S_TEST_PRE: begin end
			S_TEST0:    begin end
			S_TEST0A: begin end
			S_TEST0B: begin end
			S_TEST1:  begin end
			S_TEST2:  begin end
			S_TEST2B: begin end
			S_TEST3: begin
`ifdef SYNTH_KINTEX7
				if (test_mask_rep[0]) begin
					if (!test_pass)
						pm[test_sb] <= 1'b0;
					if (test_wbe_rep[0] != 4'd0) begin
						wr_any <= 1'b1;
						wr_any_rep <= 3'd7;
					end
				end
				e <= e_next;
				r_e_last <= (e_next == (ms2_rep[2] ? 3'd5 : ms4_rep[2] ? 3'd7 : 3'd4));
				begin : p_ebor_k7
					integer ien;
					for (ien = 0; ien < 8; ien = ien + 1)
						e_bo_rep[ien] <= {
							ms2_rep[2] ? (e_bo_rep[ien][2] ^ e_bo_rep[ien][0]) : ms4_rep[2] ? (e_bo_rep[ien][2] ^ (e_bo_rep[ien][1] & e_bo_rep[ien][0])) : ~e_bo_rep[ien][2],
							ms2_rep[2] ? 1'b0 : ms4_rep[2] ? (e_bo_rep[ien][1] ^ e_bo_rep[ien][0]) : e_bo_rep[ien][1],
							(ms2_rep[2] || ms4_rep[2]) ? ~e_bo_rep[ien][0] : e_bo_rep[ien][0]};
				end
`elsif SYNTH_KINTEX_ULTRASCALE
				if (test_mask_rep[0]) begin
					if (!test_pass)
						pm[test_sb] <= 1'b0;
					if (test_wbe_rep[0] != 4'd0) begin
						wr_any <= 1'b1;
						wr_any_rep <= 3'd7;
					end
				end
				e <= e_next;
				r_e_last <= (e_next == (ms2_rep[2] ? 3'd5 : ms4_rep[2] ? 3'd7 : 3'd4));
				begin : p_ebor_ku
					integer ien;
					for (ien = 0; ien < 8; ien = ien + 1)
						e_bo_rep[ien] <= {
							ms2_rep[2] ? (e_bo_rep[ien][2] ^ e_bo_rep[ien][0]) : ms4_rep[2] ? (e_bo_rep[ien][2] ^ (e_bo_rep[ien][1] & e_bo_rep[ien][0])) : ~e_bo_rep[ien][2],
							ms2_rep[2] ? 1'b0 : ms4_rep[2] ? (e_bo_rep[ien][1] ^ e_bo_rep[ien][0]) : e_bo_rep[ien][1],
							(ms2_rep[2] || ms4_rep[2]) ? ~e_bo_rep[ien][0] : e_bo_rep[ien][0]};
				end
`else
				if (test_mask_rep[0] && (test_wbe_rep[0] != 4'd0)) begin
					wr_any <= 1'b1;
					wr_any_rep <= 6'h3F;
				end
`endif
			end
			S_WR:
`ifdef SYNTH_KINTEX7
				if (!wr_any) begin
					r_rep <= 5'h1F;
					r_r4_rep <= 6'h3F;
					r_row_sel <= 16'hFFFF;
				end else if (!wait_rsp) begin
					if (!req_valid) begin
						req_valid <= 1'b1;
						req_write <= 1'b1;
					end else if (req_ready) begin
						req_valid <= 1'b0;
						wait_rsp <= 1'b1;
					end
				end else if (rsp_valid) begin
					wait_rsp <= 1'b0;
					wr_any <= 1'b0;
					wr_any_rep <= 3'd0;
					r_rep <= 5'h1F;
					r_r4_rep <= 6'h3F;
					r_row_sel <= 16'hFFFF;
				end
`elsif SYNTH_KINTEX_ULTRASCALE
				if (!wr_any) begin
					r_rep <= 5'h1F;
					r_r4_rep <= 6'h3F;
					r_row_sel <= 16'hFFFF;
				end else if (!wait_rsp) begin
					if (!req_valid) begin
						req_valid <= 1'b1;
						req_write <= 1'b1;
					end else if (req_ready) begin
						req_valid <= 1'b0;
						wait_rsp <= 1'b1;
					end
				end else if (rsp_valid) begin
					wait_rsp <= 1'b0;
					wr_any <= 1'b0;
					wr_any_rep <= 3'd0;
					r_rep <= 5'h1F;
					r_r4_rep <= 6'h3F;
					r_row_sel <= 16'hFFFF;
				end
`else
				begin
					if (!wr_any_rep[3])
						r_rep <= 5'h1F;
					else if (wait_rsp_rep[10] && rsp_valid)
						r_rep <= 5'h1F;
					if (!wr_any_rep[4])
						r_r4_rep <= 6'h3F;
					else if (wait_rsp_rep[10] && rsp_valid)
						r_r4_rep <= 6'h3F;
					if (wr_any_rep[5] && wait_rsp_rep[10] && rsp_valid) begin
						wr_any <= 1'b0;
						wr_any_rep <= 6'd0;
					end
					if (!wr_any) begin
					end else if (!wait_rsp) begin
						if (!req_valid) begin
							req_valid <= 1'b1;
							req_write <= 1'b1;
						end else if (req_ready) begin
							req_valid <= 1'b0;
							wait_rsp <= 1'b1;
						end
					end else if (rsp_valid) begin
						wait_rsp <= 1'b0;
					end
				end
`endif
			default: begin	/* S_OUT */
				if (r_is_eds) begin
					eds_rsp_valid <= 1'b1;
`ifdef SYNTH_KINTEX7
					eds_rsp_smask <= pm;
`elsif SYNTH_KINTEX_ULTRASCALE
					eds_rsp_smask <= pm;
`else
					eds_rsp_smask <= eff_pm;
`endif
					r_is_eds <= 1'b0;
				end else if (!d_valid) begin
`ifdef SYNTH_KINTEX7
					d_smask <= pm;
					if (d_beat[0])
						pm_late <= pm;
`elsif SYNTH_KINTEX_ULTRASCALE
					d_smask <= pm;
					if (d_beat[0])
						pm_late <= pm;
`endif
				end
			end
			endcase
		end
	end

`ifdef SYNTH_KINTEX7
`elsif SYNTH_KINTEX_ULTRASCALE
	/* the quad's beat: data, qualified by d_valid (no reset) */
	always @(posedge clk) begin : p_ku_d_beat
		if (take_q)
			d_beat <= q_beat;
	end
`endif

	wire unused_ok = &{1'b0, rsp_write, rsp_tag, rsp_error, STENCIL != 0, ENABLE_DEPTH_BOUNDS != 0, ENABLE_MSAA != 0, WPL != 0, WB != 0, bo[0], r_bo[0], unused_yrs_hi,
		bo_co_unused, bo_rep_co_u,
		bo_rep[0][0], bo_rep[1][0], bo_rep[2][0], bo_rep[3][0], is_s_test3, d16_buf[3:0], depth_d24_rep,
		sub30_bo_unused, test_zl_p[31:28], test_zl_k, test_stored_k[23:0], test_zsign_rep, test_ssign_rep,
		u24_p_bo, u24_r_co, u24_sh[22:0], sinc_co_unused, sdec_bo_unused,
		addr[LINE_SHIFT-1:0], r_row_nz_rep[0], r_mask_sb, test_pass, r_rep[3:0],
		dbgf_ch3_lo[31:16], dbgf_ch3_hi[15:0], dbgf_ch2_lo[31:16], dbgf_ch2_hi[15:0],
		dbgf_ch1_lo[31:16], dbgf_ch1_hi[15:0], dbgf_ch0_lo[31:16], dbgf_ch0_hi[15:0],
		test_bo_rep[0][0], test_bo_rep[1][0], test_bo_rep[2][0], test_bo_rep[3][0],
		test_bo_rep[4][0], test_bo_rep[5][0], test_bo_rep[6][0], test_bo_rep[7][0], sops[15:9],
		pair_ext0_w[LINE_SHIFT-1:0], pair_ext1_w[LINE_SHIFT-1:0]};
`ifndef SYNTH_KINTEX7
`ifndef SYNTH_KINTEX_ULTRASCALE
	wire unused_ok_asic = &{1'b0, wait_rsp_rep[7:5]};
`endif
`endif
endmodule

/* Pure-LUT 33-bit signed lt/eq comparator (0 CARRY4s, lt <= 4 LUTs, eq <= 3 LUTs) */
module atg_rop_ds_cmp33 (
	input wire [32:0] a,
	input wire [32:0] b,
	output wire lt,
	output wire eq
);
	/* Flip sign bit [32] so signed comparison becomes unsigned comparison */
	wire [32:0] ua = {~a[32], a[31:0]};
	wire [32:0] ub = {~b[32], b[31:0]};

	wire [10:0] lt0, eq0;
	genvar i;
	generate
	for (i = 0; i < 11; i = i + 1) begin : g_s0
		wire [2:0] sa = ua[3 * i +: 3];
		wire [2:0] sb = ub[3 * i +: 3];
		assign eq0[i] = (sa == sb);
		assign lt0[i] = (~sa[2] & sb[2]) |
			((sa[2] ~^ sb[2]) & ((~sa[1] & sb[1]) | ((sa[1] ~^ sb[1]) & (~sa[0] & sb[0]))));
	end
	endgenerate

	wire [3:0] lt1, eq1;
	generate
	for (i = 0; i < 3; i = i + 1) begin : g_s1
		assign eq1[i] = eq0[3 * i + 2] & eq0[3 * i + 1] & eq0[3 * i];
		assign lt1[i] = lt0[3 * i + 2] | (eq0[3 * i + 2] & lt0[3 * i + 1]) |
			(eq0[3 * i + 2] & eq0[3 * i + 1] & lt0[3 * i]);
	end
	endgenerate
	assign eq1[3] = eq0[10] & eq0[9];
	assign lt1[3] = lt0[10] | (eq0[10] & lt0[9]);

	wire lt01 = lt1[1] | (eq1[1] & lt1[0]);
	assign lt = lt1[3] | (eq1[3] & lt1[2]) | (eq1[3] & eq1[2] & lt01);
	assign eq = &eq1;
endmodule

/* Stage 2A of depth/stencil test: pure-LUT comparators and stencil op pre-select (0 CARRY4s, <= 4 LUTs) */
module atg_rop_ds_eval_s2a #(
	parameter ENABLE_DEPTH_BOUNDS = 1,
	parameter ENABLE_DEPTH32F = 1,
	parameter ENABLE_DEPTH24_S8 = 1,
	parameter ENABLE_DEPTH16 = 1
) (
	input wire [7:0] ss_ref,
	input wire [7:0] cm,
	input wire [2:0] ss_fn,
	input wire [8:0] so_lo,
	input wire [8:0] so_hi,
	input wire [7:0] wm,
	input wire [31:0] bmin,
	input wire [31:0] bmax,
	input wire [31:0] zf,
	input wire [31:0] stored,
	input wire [31:0] stored_b,
	input wire [31:0] zun,
	input wire [23:0] zu24,
	input wire [15:0] zu16,
	input wire [32:0] zkey,
	input wire [32:0] skey,
	input wire [7:0] s_inc,
	input wire [7:0] s_dec,
	input wire sc_slt_in,
	input wire sc_seq_in,
	output wire bmin_st,
	output wire bmax_st,
	output wire bmin_zun,
	output wire bmax_zun,
	output wire lt_32,
	output wire eq_32,
	output wire nan_32,
	output wire lt_24,
	output wire eq_24,
	output wire lt_16,
	output wire eq_16,
	output wire sc_slt_out,
	output wire sc_seq_out,
	output wire s_cmp,
	output wire [7:0] swr_fail,
	output wire [7:0] swr_dpass,
	output wire [7:0] swr_dfail,
	output wire sch_fail,
	output wire sch_dpass,
	output wire sch_dfail
);
	/* 1. depth bounds (pure LUT, 0 LUTs before/after 4-LUT atg_rop_ms_fle) */
	generate
	if (ENABLE_DEPTH_BOUNDS != 0 && ENABLE_DEPTH32F != 0) begin : g_bounds_st
		atg_rop_ms_fle u_bmin_st  (.a(bmin),     .b(stored_b), .le(bmin_st));
		atg_rop_ms_fle u_bmax_st  (.a(stored_b), .b(bmax),     .le(bmax_st));
	end else begin : g_no_bounds_st
		assign bmin_st = 1'b1;
		assign bmax_st = 1'b1;
	end
	if (ENABLE_DEPTH_BOUNDS != 0) begin : g_bounds_zun
		atg_rop_ms_fle u_bmin_zun (.a(bmin),   .b(zun),    .le(bmin_zun));
		atg_rop_ms_fle u_bmax_zun (.a(zun),    .b(bmax),   .le(bmax_zun));
	end else begin : g_no_bounds_zun
		assign bmin_zun = 1'b1;
		assign bmax_zun = 1'b1;
	end
	endgenerate
	wire unused_sb_hi = &{1'b0, stored_b, bmin, bmax, zun};

	/* 3. depth compare (pure LUT, <= 4 LUTs directly to FFs) */
	generate
	if (ENABLE_DEPTH32F) begin : g_cmp32
		wire [3:0] zf_mnz, st_mnz;
		assign zf_mnz[0] = (zf[5:0]   != 6'd0);
		assign zf_mnz[1] = (zf[11:6]  != 6'd0);
		assign zf_mnz[2] = (zf[17:12] != 6'd0);
		assign zf_mnz[3] = (zf[22:18] != 5'd0);
		assign st_mnz[0] = (stored[5:0]   != 6'd0);
		assign st_mnz[1] = (stored[11:6]  != 6'd0);
		assign st_mnz[2] = (stored[17:12] != 6'd0);
		assign st_mnz[3] = (stored[22:18] != 5'd0);
		wire zf_e0 = (zf[30:26]     == 5'h1F);
		wire zf_e1 = (zf[25:23]     == 3'b111);
		wire st_e0 = (stored[30:26] == 5'h1F);
		wire st_e1 = (stored[25:23] == 3'b111);
		wire zf_nan = zf_e0 & zf_e1 & (|zf_mnz);
		wire st_nan = st_e0 & st_e1 & (|st_mnz);
		assign nan_32 = zf_nan | st_nan;

		atg_rop_ds_cmp33 u_dc32 (.a(zkey),          .b(skey),                  .lt(lt_32), .eq(eq_32));
	end else begin : g_no_cmp32
		assign nan_32 = 1'b0;
		assign lt_32 = 1'b0;
		assign eq_32 = 1'b0;
	end

	if (ENABLE_DEPTH24_S8) begin : g_cmp24
		atg_rop_ds_cmp33 u_dc24 (.a({9'd0, zu24}),  .b({9'd0, stored[23:0]}),  .lt(lt_24), .eq(eq_24));
	end else begin : g_no_cmp24
		assign lt_24 = 1'b0;
		assign eq_24 = 1'b0;
	end

	if (ENABLE_DEPTH16) begin : g_cmp16
		atg_rop_ds_cmp33 u_dc16 (.a({17'd0, zu16}), .b({17'd0, stored[15:0]}), .lt(lt_16), .eq(eq_16));
	end else begin : g_no_cmp16
		assign lt_16 = 1'b0;
		assign eq_16 = 1'b0;
	end
	endgenerate

	/* 2. stencil compare & pre-masked stencil write words (<= 9 cmos3 total) */
	wire [7:0] s_a = stored[31:24];
	wire [7:0] lhs = ss_ref & cm;
	wire [7:0] rhs = s_a & cm;
	/* Balanced 2->4->8 OAI3/AOI3 stencil comparator (depth 6 to slt/seq, 9 total to s_cmp) */
	wire [7:0] sc_eq_raw_k0 = ~(ss_ref & s_a);
	wire [7:0] sc_eq_raw    = ~(sc_eq_raw_k0 & (ss_ref | s_a));
	wire [7:0] sc_eq_n      = ~(sc_eq_raw | ~cm);
	wire [7:0] sc_lt_n      = ~((~ss_ref) & cm & s_a);
	wire [3:0] sc_lt2, sc_en2;
	genvar gsc;
	generate
	for (gsc = 0; gsc < 4; gsc = gsc + 1) begin : g_sc2
		assign sc_lt2[gsc] = !(sc_lt_n[2*gsc+1] & (sc_eq_n[2*gsc+1] | sc_lt_n[2*gsc]));
		assign sc_en2[gsc] = !(sc_eq_n[2*gsc+1] | sc_eq_n[2*gsc]);
	end
	endgenerate
	wire [1:0] sc_lt4_n = {
		!(sc_lt2[3] | (sc_en2[3] & sc_lt2[2])),
		!(sc_lt2[1] | (sc_en2[1] & sc_lt2[0]))
	};
	wire [1:0] sc_en4_n = {
		!(sc_en2[3] & sc_en2[2]),
		!(sc_en2[1] & sc_en2[0])
	};
	wire slt = !(sc_lt4_n[1] & (sc_en4_n[1] | sc_lt4_n[0]));
	wire seq = !(sc_en4_n[1] | sc_en4_n[0]);
	wire unused_lhs_rhs = &{1'b0, lhs, rhs};
	assign sc_slt_out = slt;
	assign sc_seq_out = seq;

	reg s_cmp_r;
	always @(*) begin
		case (ss_fn)
		3'd0: s_cmp_r = 1'b0;
		3'd1: s_cmp_r = sc_slt_in;
		3'd2: s_cmp_r = sc_seq_in;
		3'd3: s_cmp_r = sc_slt_in || sc_seq_in;
		3'd4: s_cmp_r = !sc_slt_in && !sc_seq_in;
		3'd5: s_cmp_r = !sc_seq_in;
		3'd6: s_cmp_r = !sc_slt_in;
		default: s_cmp_r = 1'b1;
		endcase
	end
	assign s_cmp = s_cmp_r;

	function [3:0] get_snew4;
		input [2:0] op;
		input [3:0] sa;
		input [3:0] sref;
		input [3:0] sinc;
		input [3:0] sdec;
		input is_ff;
		input is_z;
		begin
			case (op)
			3'd0: get_snew4 = sa;
			3'd1: get_snew4 = 4'd0;
			3'd2: get_snew4 = sref;
			3'd3: get_snew4 = is_ff ? 4'hF : sinc;
			3'd4: get_snew4 = is_z  ? 4'd0 : sdec;
			3'd5: get_snew4 = ~sa;
`ifdef MUT_STENCIL_WRAP
			3'd6: get_snew4 = is_ff ? 4'hF : sinc;
			default: get_snew4 = is_z ? 4'd0 : sdec;
`else
			3'd6: get_snew4 = sinc;
			default: get_snew4 = sdec;
`endif
			endcase
		end
	endfunction

	wire sa_ff_raw = (s_a == 8'hFF);
	wire sa_z_raw = (s_a == 8'd0);
`ifdef SYNTH_KINTEX7
	wire sa_ff_lo, sa_ff_hi;
	wire sa_z_lo, sa_z_hi;
	wire [7:0] s_inc_f, s_inc_dp, s_inc_df;
	LUT1 #(.INIT(2'h2)) u_saffl (.I0(sa_ff_raw), .O(sa_ff_lo));
	LUT1 #(.INIT(2'h2)) u_saffh (.I0(sa_ff_raw), .O(sa_ff_hi));
	LUT1 #(.INIT(2'h2)) u_sazl (.I0(sa_z_raw), .O(sa_z_lo));
	LUT1 #(.INIT(2'h2)) u_sazh (.I0(sa_z_raw), .O(sa_z_hi));
	genvar gsi;
	generate
	for (gsi = 0; gsi < 8; gsi = gsi + 1) begin : g_sinc_b
		LUT1 #(.INIT(2'h2)) u_sif (.I0(s_inc[gsi]), .O(s_inc_f[gsi]));
		LUT1 #(.INIT(2'h2)) u_sidp (.I0(s_inc[gsi]), .O(s_inc_dp[gsi]));
		LUT1 #(.INIT(2'h2)) u_sidf (.I0(s_inc[gsi]), .O(s_inc_df[gsi]));
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	wire sa_ff_lo, sa_ff_hi;
	wire sa_z_lo, sa_z_hi;
	wire [7:0] s_inc_f, s_inc_dp, s_inc_df;
	assign sa_ff_lo = sa_ff_raw;
	assign sa_ff_hi = sa_ff_raw;
	assign sa_z_lo = sa_z_raw;
	assign sa_z_hi = sa_z_raw;
	genvar gsi;
	generate
	for (gsi = 0; gsi < 8; gsi = gsi + 1) begin : g_sinc_b
		assign s_inc_f[gsi] = s_inc[gsi];
		assign s_inc_dp[gsi] = s_inc[gsi];
		assign s_inc_df[gsi] = s_inc[gsi];
	end
	endgenerate
`else
	wire sa_ff_lo = sa_ff_raw;
	wire sa_ff_hi = sa_ff_raw;
	wire sa_z_lo  = sa_z_raw;
	wire sa_z_hi  = sa_z_raw;
	wire [7:0] s_inc_f  = s_inc;
	wire [7:0] s_inc_dp = s_inc;
	wire [7:0] s_inc_df = s_inc;
`endif
	wire [7:0] snew_f = {
		get_snew4(so_hi[2:0], s_a[7:4], ss_ref[7:4], s_inc_f[7:4], s_dec[7:4], sa_ff_hi, sa_z_hi),
		get_snew4(so_lo[2:0], s_a[3:0], ss_ref[3:0], s_inc_f[3:0], s_dec[3:0], sa_ff_lo, sa_z_lo)
	};
	wire [7:0] snew_dp = {
		get_snew4(so_hi[5:3], s_a[7:4], ss_ref[7:4], s_inc_dp[7:4], s_dec[7:4], sa_ff_hi, sa_z_hi),
		get_snew4(so_lo[5:3], s_a[3:0], ss_ref[3:0], s_inc_dp[3:0], s_dec[3:0], sa_ff_lo, sa_z_lo)
	};
	wire [7:0] snew_df = {
		get_snew4(so_hi[8:6], s_a[7:4], ss_ref[7:4], s_inc_df[7:4], s_dec[7:4], sa_ff_hi, sa_z_hi),
		get_snew4(so_lo[8:6], s_a[3:0], ss_ref[3:0], s_inc_df[3:0], s_dec[3:0], sa_ff_lo, sa_z_lo)
	};
	assign swr_fail  = (s_a & ~wm) | (snew_f  & wm);
	assign swr_dpass = (s_a & ~wm) | (snew_dp & wm);
	assign swr_dfail = (s_a & ~wm) | (snew_df & wm);

	wire [1:0] sch_f_n, sch_dp_n, sch_df_n;
	wire [3:0] dx_rep_lo = (ss_ref[3:0] ^ s_a[3:0]) & wm[3:0];
	wire [3:0] dx_rep_hi = (ss_ref[7:4] ^ s_a[7:4]) & wm[7:4];
	wire [3:0] dx_zer_lo = s_a[3:0] & wm[3:0];
	wire [3:0] dx_zer_hi = s_a[7:4] & wm[7:4];
	wire [3:0] dx_inv_lo = wm[3:0];
	wire [3:0] dx_inv_hi = wm[7:4];
	wire nz_z_lo   = |dx_zer_lo, nz_z_hi   = |dx_zer_hi;
	wire nz_rep_lo = |dx_rep_lo, nz_rep_hi = |dx_rep_hi;
	wire nz_inv_lo = |dx_inv_lo, nz_inv_hi = |dx_inv_hi;
	wire nz_inc_lo = wm[0] | (wm[1] & s_a[0]) | (wm[2] & s_a[1] & s_a[0]) | (wm[3] & s_a[2] & s_a[1] & s_a[0]);
	wire nz_dec_lo = wm[0] | (wm[1] & !s_a[0]) | (wm[2] & !s_a[1] & !s_a[0]) | (wm[3] & !s_a[2] & !s_a[1] & !s_a[0]);
	wire nz_inc_hi = (&s_a[3:0]) && (wm[4] | (wm[5] & s_a[4]) | (wm[6] & s_a[5] & s_a[4]) | (wm[7] & s_a[6] & s_a[5] & s_a[4]));
	wire nz_dec_hi = (~(|s_a[3:0])) && (wm[4] | (wm[5] & !s_a[4]) | (wm[6] & !s_a[5] & !s_a[4]) | (wm[7] & !s_a[6] & !s_a[5] & !s_a[4]));
	function get_sch4;
		input [2:0] op;
		input nz_z, nz_rep, nz_inc, nz_dec, nz_inv, is_ff, is_z;
		begin
			case (op)
			3'd0: get_sch4 = 1'b0;
			3'd1: get_sch4 = nz_z;
			3'd2: get_sch4 = nz_rep;
			3'd3: get_sch4 = !is_ff && nz_inc;
			3'd4: get_sch4 = !is_z  && nz_dec;
			3'd5: get_sch4 = nz_inv;
`ifdef MUT_STENCIL_WRAP
			3'd6: get_sch4 = !is_ff && nz_inc;
			default: get_sch4 = !is_z && nz_dec;
`else
			3'd6: get_sch4 = nz_inc;
			default: get_sch4 = nz_dec;
`endif
			endcase
		end
	endfunction
	assign sch_f_n[0]  = get_sch4(so_lo[2:0], nz_z_lo, nz_rep_lo, nz_inc_lo, nz_dec_lo, nz_inv_lo, sa_ff_lo, sa_z_lo);
	assign sch_f_n[1]  = get_sch4(so_hi[2:0], nz_z_hi, nz_rep_hi, nz_inc_hi, nz_dec_hi, nz_inv_hi, sa_ff_hi, sa_z_hi);
	assign sch_dp_n[0] = get_sch4(so_lo[5:3], nz_z_lo, nz_rep_lo, nz_inc_lo, nz_dec_lo, nz_inv_lo, sa_ff_lo, sa_z_lo);
	assign sch_dp_n[1] = get_sch4(so_hi[5:3], nz_z_hi, nz_rep_hi, nz_inc_hi, nz_dec_hi, nz_inv_hi, sa_ff_hi, sa_z_hi);
	assign sch_df_n[0] = get_sch4(so_lo[8:6], nz_z_lo, nz_rep_lo, nz_inc_lo, nz_dec_lo, nz_inv_lo, sa_ff_lo, sa_z_lo);
	assign sch_df_n[1] = get_sch4(so_hi[8:6], nz_z_hi, nz_rep_hi, nz_inc_hi, nz_dec_hi, nz_inv_hi, sa_ff_hi, sa_z_hi);
	assign sch_fail  = |sch_f_n;
	assign sch_dpass = |sch_dp_n;
	assign sch_dfail = |sch_df_n;

	wire unused_sops = &{1'b0, zf[31]};
endmodule

/* Stage 2B of depth/stencil test: final boolean combine and write word assembly (<= 4 LUTs, 0 CARRY4s) */
module atg_rop_ds_eval_s2b #(
	parameter ENABLE_DEPTH_BOUNDS = 1,
	parameter ENABLE_DEPTH32F = 1,
	parameter ENABLE_DEPTH24_S8 = 1,
	parameter ENABLE_DEPTH16 = 1
) (
	input wire [9:0] depth,
	input wire [5:0] d24_vec,
	input wire [5:0] d32_vec,
	input wire [31:0] zf,
	input wire [23:0] zu24,
	input wire [15:0] zu16,
	input wire bmin_st,
	input wire bmax_st,
	input wire bmin_zun,
	input wire bmax_zun,
	input wire lt_32,
	input wire eq_32,
	input wire nan_32,
	input wire lt_24,
	input wire eq_24,
	input wire lt_16,
	input wire eq_16,
	input wire s_cmp,
	input wire [7:0] swr_fail,
	input wire [7:0] swr_dpass,
	input wire [7:0] swr_dfail,
	input wire sch_fail,
	input wire sch_dpass,
	input wire sch_dfail,
	output wire pass,
	output wire [31:0] wword,
	output wire [3:0] wbe,
	output wire [3:0] wbe_b
);
	wire d24_raw = (ENABLE_DEPTH24_S8 != 0) && (depth[7:5] == 3'b001);
	wire d32_raw = (ENABLE_DEPTH32F != 0) && (depth[7:5] == 3'b010);
	wire d16 = (ENABLE_DEPTH16 != 0) && (depth[7:5] == 3'b100);
	wire [5:0] d24_u, d32_u;
`ifdef SYNTH_KINTEX7
	wire d24_lo, d24_hi, d32_lo, d32_hi;
	LUT1 #(.INIT(2'h2)) u_d24l (.I0(d24_raw), .O(d24_lo));
	LUT1 #(.INIT(2'h2)) u_d24h (.I0(d24_raw), .O(d24_hi));
	LUT1 #(.INIT(2'h2)) u_d32l (.I0(d32_raw), .O(d32_lo));
	LUT1 #(.INIT(2'h2)) u_d32h (.I0(d32_raw), .O(d32_hi));
	assign d24_u = {6{d24_lo}};
	assign d32_u = {6{d32_lo}};
	wire unused_dvec = &{1'b0, d24_vec, d32_vec, d24_hi, d32_hi};
`elsif SYNTH_KINTEX_ULTRASCALE
	assign d24_u = {6{d24_raw}};
	assign d32_u = {6{d32_raw}};
	wire unused_dvec = &{1'b0, d24_vec, d32_vec};
`else
	assign d24_u = d24_vec;
	assign d32_u = d32_vec;
	wire unused_dvec = &{1'b0, d24_raw, d32_raw};
`endif
	wire has = d24_u[0] || d32_u[0] || d16;

	/* Level 1: format mux for depth lt/eq/nan, depth fn decode, and b_ok (each <= 6 inputs) */
	wire b_ok = (ENABLE_DEPTH_BOUNDS == 0) || !depth[9] || (d32_u[0] ? (bmin_st && bmax_st) : (bmin_zun && bmax_zun));
	wire d_lt = d32_u[0] ? (!nan_32 && lt_32) : (d24_u[0] ? lt_24 : lt_16);
	wire d_eq = d32_u[0] ? (!nan_32 && eq_32) : (d24_u[0] ? eq_24 : eq_16);

	wire [2:0] fn = depth[4:2];
	wire d_nan = d32_u[0] && nan_32;
	wire allow_lt = !depth[0] || (!d_nan && fn[0]);
	wire allow_eq = !depth[0] || (!d_nan && fn[1]);
	wire allow_gt = !depth[0] || (d_nan ? (fn[2] && fn[0]) : fn[2]);

	/* Level 2: d_ok */
	wire d_ok = d_lt ? allow_lt : (d_eq ? allow_eq : allow_gt);

	wire s_on = depth[8] && d24_u[0];
	wire s_diff     = !s_cmp ? sch_fail : (d_ok ? sch_dpass : sch_dfail);
	wire s_ok = !s_on || s_cmp;

	wire live = has && b_ok;
	assign pass = !has ? 1'b1 : (live && s_ok && d_ok);
	wire d_wr = live && s_ok && d_ok && depth[0] && depth[1];
	wire d_wr_b = live && s_ok && d_ok && depth[0] && depth[1];
	wire s_ch = live && s_on && s_diff;
	wire [7:0] wword_hi =
		({8{d32_u[2]}}                     & zf[31:24]) |
		({8{d24_u[2] && !s_cmp}}           & swr_fail)  |
		({8{d24_u[2] &&  s_cmp &&  d_ok}}  & swr_dpass) |
		({8{d24_u[2] &&  s_cmp && !d_ok}}  & swr_dfail);
	assign wword = {
		wword_hi,
		d32_u[3] ? zf[23:16] : (d24_u[3] ? zu24[23:16] : 8'd0),
		d32_u[4] ? zf[15:8]  : (d24_u[4] ? zu24[15:8]  : zu16[15:8]),
		d32_u[5] ? zf[7:0]   : (d24_u[5] ? zu24[7:0]   : zu16[7:0])
	};
	assign wbe   = d32_u[1] ? {4{d_wr}}   : (d24_u[1] ? {s_ch, {3{d_wr}}}   : {2'b00, {2{d_wr}}});
	assign wbe_b = d32_u[1] ? {4{d_wr_b}} : (d24_u[1] ? {s_ch, {3{d_wr_b}}} : {2'b00, {2{d_wr_b}}});
endmodule

`default_nettype wire
