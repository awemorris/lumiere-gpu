/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx: Rasterizer top wrapper (Stage 2 Base RTL, Verilog-2005).
 *   - Instantiates atg_rx_core and externalized 32x32->64b signed hw_mul (LAT=2)
 *   - Interface Contract: Class E (valid/ready on all streaming channels)
 *   - Exposes pt_req_s / pt_rdata_r cleanly to SU0 PT RAM in atg_top
 *
 * Boundary Struct Bit-Maps (MSB-first, matching rx.x / gpu_types.x):
 *   ctrl_r [51:0] (StatePipe):
 *     [51] we, [50:41] idx, [40:9] wdata, [8:1] ctrl, [0] core_rst_n
 *   prim_r [26:0] (PrimCmd):
 *     [26:19] vtx0, [18:11] vtx1, [10:3] vtx2, [2:1] kind, [0] last
 *   pt_req_s [14:0] (PtReadReq):
 *     [14:7] idx, [6:0] word
 *   pt_rdata_r [31:0] (u32):
 *     [31:16] qy (s16), [15:0] qx (s16)
 *   ord_s [23:0] (OrdAlloc):
 *     [23:8] seq, [7:0] draw_id
 *   fl_s [92:0] (FragLaunch):
 *     [92:77] x, [76:61] y, [60:45] seq, [44] front, [43:32] layer, [31:0] prim_id
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx (
	input  wire        clk,
	input  wire        rst_n,
	/* Control / Primitive / Abort inputs */
	input  wire [51:0] ctrl_r,
	input  wire        ctrl_r_vld,
	output wire        ctrl_r_rdy,
	input  wire [26:0] prim_r,
	input  wire        prim_r_vld,
	output wire        prim_r_rdy,
	input  wire        abort_r,
	input  wire        abort_r_vld,
	output wire        abort_r_rdy,
	/* SU0 PT read interface */
	output wire [14:0] pt_req_s,
	output wire        pt_req_s_vld,
	input  wire        pt_req_s_rdy,
	input  wire [31:0] pt_rdata_r,
	input  wire        pt_rdata_r_vld,
	output wire        pt_rdata_r_rdy,
	/* ROP / SU0 / Busy outputs */
	output wire [23:0] ord_s,
	output wire        ord_s_vld,
	input  wire        ord_s_rdy,
	output wire [92:0] fl_s,
	output wire        fl_s_vld,
	input  wire        fl_s_rdy,
	output wire        busy_s,
	output wire        busy_s_vld,
	input  wire        busy_s_rdy
);
	/* Internal Class E channels between atg_rx_core and hw_mul (LAT=2) */
	wire [63:0] mul_req_s;
	wire        mul_req_s_vld;
	wire        mul_req_s_rdy;
	wire [63:0] mul_rsp_r;
	wire        mul_rsp_r_vld;
	wire        mul_rsp_r_rdy;

	atg_rx_core u_core (
		.clk            (clk),
		.rst_n          (rst_n),
		.ctrl_r         (ctrl_r),
		.ctrl_r_vld     (ctrl_r_vld),
		.ctrl_r_rdy     (ctrl_r_rdy),
		.prim_r         (prim_r),
		.prim_r_vld     (prim_r_vld),
		.prim_r_rdy     (prim_r_rdy),
		.abort_r        (abort_r),
		.abort_r_vld    (abort_r_vld),
		.abort_r_rdy    (abort_r_rdy),
		.pt_req_s       (pt_req_s),
		.pt_req_s_vld   (pt_req_s_vld),
		.pt_req_s_rdy   (pt_req_s_rdy),
		.pt_rdata_r     (pt_rdata_r),
		.pt_rdata_r_vld (pt_rdata_r_vld),
		.pt_rdata_r_rdy (pt_rdata_r_rdy),
		.mul_req_s      (mul_req_s),
		.mul_req_s_vld  (mul_req_s_vld),
		.mul_req_s_rdy  (mul_req_s_rdy),
		.mul_rsp_r      (mul_rsp_r),
		.mul_rsp_r_vld  (mul_rsp_r_vld),
		.mul_rsp_r_rdy  (mul_rsp_r_rdy),
		.ord_s          (ord_s),
		.ord_s_vld      (ord_s_vld),
		.ord_s_rdy      (ord_s_rdy),
		.fl_s           (fl_s),
		.fl_s_vld       (fl_s_vld),
		.fl_s_rdy       (fl_s_rdy),
		.busy_s         (busy_s),
		.busy_s_vld     (busy_s_vld),
		.busy_s_rdy     (busy_s_rdy)
	);

	/* --------------------------------------------------------------------
	 * Externalized 32x32->64b signed hw_mul (LAT=2) with valid shift-reg
	 *   mul_req_s [63:32] = a (s32), [31:0] = b (s32)
	 *   mul_rsp_r [63:0]  = p (s64)
	 * ------------------------------------------------------------------ */
	reg  [1:0]  mul_vld_q;
	wire        mul_pipe_en = ~mul_vld_q[1] | mul_rsp_r_rdy;
	wire [31:0] mul_a       = mul_req_s[63:32];
	wire [31:0] mul_b       = mul_req_s[31:0];
	wire [63:0] mul_p;

	hw_mul #(
		.AW(32),
		.BW(32),
		.SIGNED(1),
		.LAT(2)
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
endmodule

`default_nettype wire
