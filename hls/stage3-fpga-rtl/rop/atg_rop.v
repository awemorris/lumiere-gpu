/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop: Render Output top wrapper (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *   - Instantiates atg_rop_core + atg_amb_wrap + hw_mul (16x16 unsigned, LAT=2)
 *   - Interface Contract: Class E (valid/ready on all streaming channels;
 *     no-backpressure amb_rsp_valid absorbed by atg_amb_wrap hw_fifo + credit guard)
 *
 * Boundary Struct Bit-Maps (MSB-first, matching rop.x / gpu_types.x):
 *   ctrl_r [51:0] (StatePipe):
 *     [51] we, [50:41] idx, [40:9] wdata, [8:1] ctrl, [0] core_rst_n
 *   cfg_r [101:0] (RopConfig):
 *     [101:62] color_base, [61:22] ds_base, [21:6] pitch_bytes,
 *     [5] depth_test_en, [4] depth_write_en, [3:1] depth_func, [0] stencil_en
 *   ord_r [23:0] (OrdAlloc):
 *     [23:8] seq, [7:0] draw_id
 *   frag_r [379:0] (FragExport):
 *     [379:364] x, [363:348] y, [347:344] mask, [343:216] color,
 *     [215:184] depth, [183:168] seq, [167] front, [166:0] aux
 *   occ_s [39:0] (u40):
 *     [39:0] occ_count
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer PA_BITS          = 40,
	parameter integer OUTSTANDING_LOG2 = 3
) (
	input  wire                          clk,
	input  wire                          rst_n,
	/* Control / Abort / Config / Order / Fragment inputs (Class E) */
	input  wire [51:0]                   ctrl_r,
	input  wire                          ctrl_r_vld,
	output wire                          ctrl_r_rdy,
	input  wire                          abort_r,
	input  wire                          abort_r_vld,
	output wire                          abort_r_rdy,
	input  wire [101:0]                  cfg_r,
	input  wire                          cfg_r_vld,
	output wire                          cfg_r_rdy,
	input  wire [23:0]                   ord_r,
	input  wire                          ord_r_vld,
	output wire                          ord_r_rdy,
	input  wire [379:0]                  frag_r,
	input  wire                          frag_r_vld,
	output wire                          frag_r_rdy,
	/* Occlusion counter output (Class E) */
	output wire [39:0]                   occ_s,
	output wire                          occ_s_vld,
	input  wire                          occ_s_rdy,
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
	/* Internal Class E channels between atg_rop_core and hw_mul (LAT=2) */
	wire [31:0]  mul_req_s;
	wire         mul_req_s_vld;
	wire         mul_req_s_rdy;
	wire [31:0]  mul_rsp_r;
	wire         mul_rsp_r_vld;
	wire         mul_rsp_r_rdy;

	/* Internal Class E channels between atg_rop_core and atg_amb_wrap */
	wire [619:0] xls_amb_req_dat;
	wire         xls_amb_req_vld;
	wire         xls_amb_req_rdy;
	wire [522:0] xls_amb_rsp_dat;
	wire         xls_amb_rsp_vld;
	wire         xls_amb_rsp_rdy;

	atg_rop_core u_core (
		.clk           (clk),
		.rst_n         (rst_n),
		.ctrl_r        (ctrl_r),
		.ctrl_r_vld    (ctrl_r_vld),
		.ctrl_r_rdy    (ctrl_r_rdy),
		.abort_r       (abort_r),
		.abort_r_vld   (abort_r_vld),
		.abort_r_rdy   (abort_r_rdy),
		.cfg_r         (cfg_r),
		.cfg_r_vld     (cfg_r_vld),
		.cfg_r_rdy     (cfg_r_rdy),
		.ord_r         (ord_r),
		.ord_r_vld     (ord_r_vld),
		.ord_r_rdy     (ord_r_rdy),
		.frag_r        (frag_r),
		.frag_r_vld    (frag_r_vld),
		.frag_r_rdy    (frag_r_rdy),
		.mul_req_s     (mul_req_s),
		.mul_req_s_vld (mul_req_s_vld),
		.mul_req_s_rdy (mul_req_s_rdy),
		.mul_rsp_r     (mul_rsp_r),
		.mul_rsp_r_vld (mul_rsp_r_vld),
		.mul_rsp_r_rdy (mul_rsp_r_rdy),
		.amb_req_s     (xls_amb_req_dat),
		.amb_req_s_vld (xls_amb_req_vld),
		.amb_req_s_rdy (xls_amb_req_rdy),
		.amb_rsp_r     (xls_amb_rsp_dat),
		.amb_rsp_r_vld (xls_amb_rsp_vld),
		.amb_rsp_r_rdy (xls_amb_rsp_rdy),
		.occ_s         (occ_s),
		.occ_s_vld     (occ_s_vld),
		.occ_s_rdy     (occ_s_rdy)
	);

	/* --------------------------------------------------------------------
	 * Externalized 16x16->32b unsigned hw_mul (LAT=2) with valid shift-reg
	 *   mul_req_s [31:16] = a (frag.y, u16), [15:0] = b (pitch_bytes, u16)
	 *   mul_rsp_r [31:0]  = p (u32)
	 * ------------------------------------------------------------------ */
	reg  [1:0]  mul_vld_q;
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
endmodule

`default_nettype wire
