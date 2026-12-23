/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu: Texture Unit top wrapper (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *   - Instantiates atg_tu_core + atg_amb_wrap + hw_mul (16x16 unsigned LAT=2)
 *     + hw_ram_block (32x512b L1 texture cache, LAT=1)
 *   - Exposes unpacked Class E valid/ready ctrl/abort/req/desc/rsp ports
 *   - Exposes Lumiere 64B AMB client port (amb_req_*, amb_rsp_* without rsp_ready)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer PA_BITS          = 40,
	parameter integer OUTSTANDING_LOG2 = 3
) (
	input  wire                          clk,
	input  wire                          rst_n,
	/* StatePipe control channel (Class E) */
	input  wire                          ctrl_valid,
	output wire                          ctrl_ready,
	input  wire                          ctrl_we,
	input  wire [9:0]                    ctrl_idx,
	input  wire [31:0]                   ctrl_wdata,
	input  wire [7:0]                    ctrl_ctrl,
	input  wire                          ctrl_core_rst_n,
	/* Abort channel (Class E) */
	input  wire                          abort_valid,
	output wire                          abort_ready,
	input  wire                          abort_flag,
	/* TexReq input channel (Class E) */
	input  wire                          req_valid,
	output wire                          req_ready,
	input  wire [1:0]                    req_warp,
	input  wire [31:0]                   req_mask,
	input  wire [2:0]                    req_set_id,
	input  wire [12:0]                   req_idx,
	input  wire                          req_vs,
	input  wire [31:0]                   req_u0,
	input  wire [31:0]                   req_u1,
	input  wire [31:0]                   req_u2,
	input  wire [31:0]                   req_u3,
	input  wire [31:0]                   req_v0,
	input  wire [31:0]                   req_v1,
	input  wire [31:0]                   req_v2,
	input  wire [31:0]                   req_v3,
	input  wire [31:0]                   req_lod0,
	input  wire [31:0]                   req_lod1,
	input  wire [31:0]                   req_lod2,
	input  wire [31:0]                   req_lod3,
	input  wire [3:0]                    req_op,
	/* TexDesc input channel (Class E) */
	input  wire                          desc_valid,
	output wire                          desc_ready,
	input  wire [39:0]                   desc_base_addr,
	input  wire [15:0]                   desc_width,
	input  wire [15:0]                   desc_height,
	input  wire [7:0]                    desc_fmt,
	input  wire                          desc_is_null,
	input  wire                          desc_is_int_fmt,
	/* TexRsp output channel (Class E) */
	output wire                          rsp_valid,
	input  wire                          rsp_ready,
	output wire [1:0]                    rsp_warp,
	output wire [127:0]                  rsp_rgba0,
	output wire [127:0]                  rsp_rgba1,
	output wire [127:0]                  rsp_rgba2,
	output wire [127:0]                  rsp_rgba3,
	output wire                          rsp_fault,
	/* Lumiere 64B AMB Client Port (amb_rsp has NO ready) */
	output wire                          amb_req_valid,
	input  wire                          amb_req_ready,
	output wire                          amb_req_write,
	output wire [PA_BITS-LINE_SHIFT-1:0] amb_req_line,
	output wire [LINE_BYTES-1:0]         amb_req_be,
	output wire [LINE_BYTES*8-1:0]       amb_req_wdata,
	output wire [7:0]                    amb_req_tag,
	output wire                          amb_req_nocache,
	input  wire                          amb_rsp_valid,
	input  wire                          amb_rsp_write,
	input  wire [7:0]                    amb_rsp_tag,
	input  wire [LINE_BYTES*8-1:0]       amb_rsp_rdata,
	input  wire                          amb_rsp_error,
	input  wire                          amb_rsp_nocache
);

	/* MSB-first boundary struct pack/unpack */
	wire [51:0] ctrl_packed = {
		ctrl_we,
		ctrl_idx,
		ctrl_wdata,
		ctrl_ctrl,
		ctrl_core_rst_n
	};

	wire [438:0] req_packed = {
		req_warp,
		req_mask,
		req_set_id,
		req_idx,
		req_vs,
		req_u3, req_u2, req_u1, req_u0,
		req_v3, req_v2, req_v1, req_v0,
		req_lod3, req_lod2, req_lod1, req_lod0,
		req_op
	};

	wire [81:0] desc_packed = {
		desc_base_addr,
		desc_width,
		desc_height,
		desc_fmt,
		desc_is_null,
		desc_is_int_fmt
	};

	wire [514:0] rsp_packed;
	assign rsp_warp  = rsp_packed[514:513];
	assign rsp_rgba3 = rsp_packed[512:385];
	assign rsp_rgba2 = rsp_packed[384:257];
	assign rsp_rgba1 = rsp_packed[256:129];
	assign rsp_rgba0 = rsp_packed[128:1];
	assign rsp_fault = rsp_packed[0];

	/* Internal Class E channels: hw_mul, L1$ SRAM, and AMB */
	wire  [31:0] mul_req_s;
	wire         mul_req_s_vld;
	wire         mul_req_s_rdy;
	wire  [31:0] mul_rsp_r;
	wire         mul_rsp_r_vld;
	wire         mul_rsp_r_rdy;

	wire [517:0] cache_req_s;
	wire         cache_req_s_vld;
	wire         cache_req_s_rdy;
	wire [511:0] cache_rsp_r;
	wire         cache_rsp_r_vld;
	wire         cache_rsp_r_rdy;

	wire [619:0] xls_amb_req_dat;
	wire         xls_amb_req_vld;
	wire         xls_amb_req_rdy;
	wire [522:0] xls_amb_rsp_dat;
	wire         xls_amb_rsp_vld;
	wire         xls_amb_rsp_rdy;

	atg_tu_core u_core (
		.clk              (clk),
		.rst_n            (rst_n),
		._ctrl_r          (ctrl_packed),
		._ctrl_r_vld      (ctrl_valid),
		._ctrl_r_rdy      (ctrl_ready),
		._abort_r         (abort_flag),
		._abort_r_vld     (abort_valid),
		._abort_r_rdy     (abort_ready),
		._req_r           (req_packed),
		._req_r_vld       (req_valid),
		._req_r_rdy       (req_ready),
		._desc_r          (desc_packed),
		._desc_r_vld      (desc_valid),
		._desc_r_rdy      (desc_ready),
		._mul_req_s       (mul_req_s),
		._mul_req_s_vld   (mul_req_s_vld),
		._mul_req_s_rdy   (mul_req_s_rdy),
		._mul_rsp_r       (mul_rsp_r),
		._mul_rsp_r_vld   (mul_rsp_r_vld),
		._mul_rsp_r_rdy   (mul_rsp_r_rdy),
		._cache_req_s     (cache_req_s),
		._cache_req_s_vld (cache_req_s_vld),
		._cache_req_s_rdy (cache_req_s_rdy),
		._cache_rsp_r     (cache_rsp_r),
		._cache_rsp_r_vld (cache_rsp_r_vld),
		._cache_rsp_r_rdy (cache_rsp_r_rdy),
		._amb_req_s       (xls_amb_req_dat),
		._amb_req_s_vld   (xls_amb_req_vld),
		._amb_req_s_rdy   (xls_amb_req_rdy),
		._amb_rsp_r       (xls_amb_rsp_dat),
		._amb_rsp_r_vld   (xls_amb_rsp_vld),
		._amb_rsp_r_rdy   (xls_amb_rsp_rdy),
		._rsp_s           (rsp_packed),
		._rsp_s_vld       (rsp_valid),
		._rsp_s_rdy       (rsp_ready)
	);

	atg_amb_wrap #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2)
	) u_amb_wrap (
		.clk             (clk),
		.rst_n           (rst_n),
		.xls_amb_req_dat (xls_amb_req_dat),
		.xls_amb_req_vld (xls_amb_req_vld),
		.xls_amb_req_rdy (xls_amb_req_rdy),
		.xls_amb_rsp_dat (xls_amb_rsp_dat),
		.xls_amb_rsp_vld (xls_amb_rsp_vld),
		.xls_amb_rsp_rdy (xls_amb_rsp_rdy),
		.amb_req_valid   (amb_req_valid),
		.amb_req_ready   (amb_req_ready),
		.amb_req_write   (amb_req_write),
		.amb_req_line    (amb_req_line),
		.amb_req_be      (amb_req_be),
		.amb_req_wdata   (amb_req_wdata),
		.amb_req_tag     (amb_req_tag),
		.amb_req_nocache (amb_req_nocache),
		.amb_rsp_valid   (amb_rsp_valid),
		.amb_rsp_write   (amb_rsp_write),
		.amb_rsp_tag     (amb_rsp_tag),
		.amb_rsp_rdata   (amb_rsp_rdata),
		.amb_rsp_error   (amb_rsp_error),
		.amb_rsp_nocache (amb_rsp_nocache)
	);

	/* --------------------------------------------------------------------
	 * Externalized 16x16->32b unsigned hw_mul (LAT=2) with valid shift-reg
	 *   mul_req_s [31:16] = a (u16), [15:0] = b (u16)
	 *   mul_rsp_r [31:0]  = p (u32)
	 * ------------------------------------------------------------------ */
	reg   [1:0] mul_vld_q;
	wire        mul_pipe_en = ~mul_vld_q[1] | mul_rsp_r_rdy;
	wire [15:0] mul_a       = mul_req_s[31:16];
	wire [15:0] mul_b       = mul_req_s[15:0];
	wire [31:0] mul_p;

	hw_mul #(
		.AW     (16),
		.BW     (16),
		.SIGNED (0),
		.LAT    (2)
	) u_mul (
		.clk (clk),
		.en  (mul_pipe_en),
		.a   (mul_a),
		.b   (mul_b),
		.p   (mul_p)
	);

	always @(posedge clk) begin
		if (!rst_n) begin
			mul_vld_q <= 2'b00;
		end else if (mul_pipe_en) begin
			mul_vld_q <= {mul_vld_q[0], mul_req_s_vld};
		end
	end

	assign mul_req_s_rdy = mul_pipe_en;
	assign mul_rsp_r_vld = mul_vld_q[1];
	assign mul_rsp_r     = mul_p;

	/* --------------------------------------------------------------------
	 * Externalized 32-line x 512-bit L1 Texture Cache (hw_ram_block, LAT=1)
	 *   cache_req_s [517] = write, [516:512] = idx, [511:0] = wdata
	 *   cache_rsp_r [511:0] = rdata (reads only)
	 * ------------------------------------------------------------------ */
	reg          cache_rsp_vld_q;
	wire         cache_pipe_en  = ~cache_rsp_vld_q | cache_rsp_r_rdy;
	wire         cache_req_fire = cache_req_s_vld & cache_pipe_en;
	wire         cache_write    = cache_req_s[517];
	wire   [4:0] cache_idx      = cache_req_s[516:512];
	wire [511:0] cache_wdata    = cache_req_s[511:0];
	wire [511:0] cache_rdata;

	hw_ram_block #(
		.W      (512),
		.ADDR_W (5)
	) u_l1_cache (
		.clk   (clk),
		.ena   (cache_req_fire & cache_write),
		.wea   (1'b1),
		.addra (cache_idx),
		.dina  (cache_wdata),
		.enb   (cache_pipe_en),
		.addrb (cache_idx),
		.doutb (cache_rdata)
	);

	always @(posedge clk) begin
		if (!rst_n) begin
			cache_rsp_vld_q <= 1'b0;
		end else if (cache_pipe_en) begin
			cache_rsp_vld_q <= cache_req_fire & ~cache_write;
		end
	end

	assign cache_req_s_rdy = cache_pipe_en;
	assign cache_rsp_r_vld = cache_rsp_vld_q;
	assign cache_rsp_r     = cache_rdata;

endmodule

`default_nettype wire
