/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su: Shader Unit top wrapper (Stage 2 Base RTL, Verilog-2005).
 *   - Instantiates atg_su_core
 *   - Wraps amb_d_req_s / amb_d_rsp_r with atg_amb_wrap (64B AMB client port)
 *   - Externalizes FP32/SFU ALU via hw_fpu_core #(.LAT(4)) + 4-stage valid shift-reg
 *   - Externalizes 1 KiB LDS SRAM via hw_ram_block #(.W(32), .ADDR_W(8)) (1-cycle read)
 *   - Interface Contract: Class E (valid/ready on all streaming channels; AMB rsp has no ready)
 *
 * Boundary Struct Bit-Maps (MSB-first, matching su.x / gpu_types.x):
 *   ctrl_r [51:0] (StatePipe):
 *     [51] we, [50:41] idx, [40:9] wdata, [8:1] ctrl, [0] core_rst_n
 *   abort_r [0:0] (bool):
 *     [0] abort
 *   cs_kick_r [253:0] (CsKick):
 *     [253:222] base_x, [221:190] base_y, [189:158] base_z,
 *     [157:126] count_x, [125:94] count_y, [93:62] count_z,
 *     [61:52] wg_size_x, [51:42] wg_size_y, [41:32] wg_size_z, [31:0] pc
 *   vl_r [42:0] (VertexLoad):
 *     [42:41] warp_id, [40:33] vtx_slot, [32:1] data, [0] go
 *   fl_r [92:0] (FragLaunch):
 *     [92:77] x, [76:61] y, [60:45] seq, [44] front, [43:32] layer, [31:0] prim_id
 *   pt_req_r [14:0] (PtReadReq):
 *     [14:7] idx, [6:0] word
 *   pt_rdata_s [31:0] (u32):
 *     [31:0] rdata
 *   pt_done_s [7:0] (u8):
 *     [7:0] pt_done
 *   tex_req_s [438:0] (TexReq):
 *     [438:437] warp, [436:405] mask, [404:402] set_id, [401:389] idx, [388] vs,
 *     [387:260] u[4], [259:132] v[4], [131:4] lod[4], [3:0] op
 *   tex_rsp_r [514:0] (TexRsp):
 *     [514:513] warp, [512:1] rgba[4], [0] fault
 *   frag_s [379:0] (FragExport):
 *     [379:364] x, [363:348] y, [347:344] mask, [343:216] color, [215:184] depth,
 *     [183:168] seq, [167] front, [166:0] aux
 *   fault_s [36:0] (SuFault):
 *     [36] valid, [35:32] kind, [31:0] pc
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su (
	input  wire         clk,
	input  wire         rst_n,
	/* Control / Abort / Compute Kick */
	input  wire [51:0]  ctrl_r,
	input  wire         ctrl_r_vld,
	output wire         ctrl_r_rdy,
	input  wire         abort_r,
	input  wire         abort_r_vld,
	output wire         abort_r_rdy,
	input  wire [253:0] cs_kick_r,
	input  wire         cs_kick_r_vld,
	output wire         cs_kick_r_rdy,
	/* VF / RX streaming interfaces */
	input  wire [42:0]  vl_r,
	input  wire         vl_r_vld,
	output wire         vl_r_rdy,
	input  wire [92:0]  fl_r,
	input  wire         fl_r_vld,
	output wire         fl_r_rdy,
	input  wire [14:0]  pt_req_r,
	input  wire         pt_req_r_vld,
	output wire         pt_req_r_rdy,
	output wire [31:0]  pt_rdata_s,
	output wire         pt_rdata_s_vld,
	input  wire         pt_rdata_s_rdy,
	output wire [7:0]   pt_done_s,
	output wire         pt_done_s_vld,
	input  wire         pt_done_s_rdy,
	/* TU texture interface */
	output wire [438:0] tex_req_s,
	output wire         tex_req_s_vld,
	input  wire         tex_req_s_rdy,
	input  wire [514:0] tex_rsp_r,
	input  wire         tex_rsp_r_vld,
	output wire         tex_rsp_r_rdy,
	/* Lumiere Standard 64B AMB Client Port (rsp has NO ready) */
	output wire         amb_req_valid,
	input  wire         amb_req_ready,
	output wire         amb_req_write,
	output wire [33:0]  amb_req_line,
	output wire [63:0]  amb_req_be,
	output wire [511:0] amb_req_wdata,
	output wire [7:0]   amb_req_tag,
	output wire         amb_req_nocache,
	input  wire         amb_rsp_valid,
	input  wire         amb_rsp_write,
	input  wire [7:0]   amb_rsp_tag,
	input  wire [511:0] amb_rsp_rdata,
	input  wire         amb_rsp_error,
	input  wire         amb_rsp_nocache,
	/* ROP / CP outputs */
	output wire [379:0] frag_s,
	output wire         frag_s_vld,
	input  wire         frag_s_rdy,
	output wire [36:0]  fault_s,
	output wire         fault_s_vld,
	input  wire         fault_s_rdy
);
	/* Internal Class E channels between atg_su_core and externalized units */
	wire [67:0]  fpu_req_s;
	wire         fpu_req_s_vld;
	wire         fpu_req_s_rdy;
	wire [31:0]  fpu_rsp_r;
	wire         fpu_rsp_r_vld;
	wire         fpu_rsp_r_rdy;

	wire [40:0]  lds_req_s;
	wire         lds_req_s_vld;
	wire         lds_req_s_rdy;
	wire [31:0]  lds_rsp_r;
	wire         lds_rsp_r_vld;
	wire         lds_rsp_r_rdy;

	wire [619:0] amb_d_req_s;
	wire         amb_d_req_s_vld;
	wire         amb_d_req_s_rdy;
	wire [522:0] amb_d_rsp_r;
	wire         amb_d_rsp_r_vld;
	wire         amb_d_rsp_r_rdy;

	atg_su_core u_core (
		.clk             (clk),
		.rst_n           (rst_n),
		._ctrl_r         (ctrl_r),
		._ctrl_r_vld     (ctrl_r_vld),
		._ctrl_r_rdy     (ctrl_r_rdy),
		._abort_r        (abort_r),
		._abort_r_vld    (abort_r_vld),
		._abort_r_rdy    (abort_r_rdy),
		._cs_kick_r      (cs_kick_r),
		._cs_kick_r_vld  (cs_kick_r_vld),
		._cs_kick_r_rdy  (cs_kick_r_rdy),
		._vl_r           (vl_r),
		._vl_r_vld       (vl_r_vld),
		._vl_r_rdy       (vl_r_rdy),
		._fl_r           (fl_r),
		._fl_r_vld       (fl_r_vld),
		._fl_r_rdy       (fl_r_rdy),
		._pt_req_r       (pt_req_r),
		._pt_req_r_vld   (pt_req_r_vld),
		._pt_req_r_rdy   (pt_req_r_rdy),
		._pt_rdata_s     (pt_rdata_s),
		._pt_rdata_s_vld (pt_rdata_s_vld),
		._pt_rdata_s_rdy (pt_rdata_s_rdy),
		._pt_done_s      (pt_done_s),
		._pt_done_s_vld  (pt_done_s_vld),
		._pt_done_s_rdy  (pt_done_s_rdy),
		._fpu_req_s      (fpu_req_s),
		._fpu_req_s_vld  (fpu_req_s_vld),
		._fpu_req_s_rdy  (fpu_req_s_rdy),
		._fpu_rsp_r      (fpu_rsp_r),
		._fpu_rsp_r_vld  (fpu_rsp_r_vld),
		._fpu_rsp_r_rdy  (fpu_rsp_r_rdy),
		._lds_req_s      (lds_req_s),
		._lds_req_s_vld  (lds_req_s_vld),
		._lds_req_s_rdy  (lds_req_s_rdy),
		._lds_rsp_r      (lds_rsp_r),
		._lds_rsp_r_vld  (lds_rsp_r_vld),
		._lds_rsp_r_rdy  (lds_rsp_r_rdy),
		._tex_req_s      (tex_req_s),
		._tex_req_s_vld  (tex_req_s_vld),
		._tex_req_s_rdy  (tex_req_s_rdy),
		._tex_rsp_r      (tex_rsp_r),
		._tex_rsp_r_vld  (tex_rsp_r_vld),
		._tex_rsp_r_rdy  (tex_rsp_r_rdy),
		._amb_d_req_s    (amb_d_req_s),
		._amb_d_req_s_vld(amb_d_req_s_vld),
		._amb_d_req_s_rdy(amb_d_req_s_rdy),
		._amb_d_rsp_r    (amb_d_rsp_r),
		._amb_d_rsp_r_vld(amb_d_rsp_r_vld),
		._amb_d_rsp_r_rdy(amb_d_rsp_r_rdy),
		._frag_s         (frag_s),
		._frag_s_vld     (frag_s_vld),
		._frag_s_rdy     (frag_s_rdy),
		._fault_s        (fault_s),
		._fault_s_vld    (fault_s_vld),
		._fault_s_rdy    (fault_s_rdy)
	);

	/* --------------------------------------------------------------------
	 * 64B AMB Client Bridge (atg_amb_wrap)
	 * ------------------------------------------------------------------ */
	atg_amb_wrap #(
		.LINE_BYTES       (64),
		.LINE_SHIFT       (6),
		.PA_BITS          (40),
		.OUTSTANDING_LOG2 (3)
	) u_amb_wrap (
		.clk             (clk),
		.rst_n           (rst_n),
		.xls_amb_req_dat (amb_d_req_s),
		.xls_amb_req_vld (amb_d_req_s_vld),
		.xls_amb_req_rdy (amb_d_req_s_rdy),
		.xls_amb_rsp_dat (amb_d_rsp_r),
		.xls_amb_rsp_vld (amb_d_rsp_r_vld),
		.xls_amb_rsp_rdy (amb_d_rsp_r_rdy),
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
	 * Externalized FP32 / SFU ALU (hw_fpu_core LAT=6) + 6-stage valid SR
	 *   fpu_req_s [67:64] op, [63:32] a, [31:0] b
	 *   fpu_rsp_r [31:0]  res
	 * ------------------------------------------------------------------ */
	reg  [5:0]  fpu_vld_q;
	wire        fpu_pipe_en = ~fpu_vld_q[5] | fpu_rsp_r_rdy;
	wire [4:0]  fpu_op      = {1'b0, fpu_req_s[67:64]};
	wire [31:0] fpu_a       = fpu_req_s[63:32];
	wire [31:0] fpu_b       = fpu_req_s[31:0];
	wire [31:0] fpu_res;

	hw_fpu_core #(
		.LAT (6)
	) u_fpu (
		.clk   (clk),
		.rst_n (rst_n),
		.en    (fpu_pipe_en),
		.op    (fpu_op),
		.rm    (3'd0),
		.sat   (1'b0),
		.a     (fpu_a),
		.b     (fpu_b),
		.c     (32'd0),
		.res   (fpu_res)
	);

	always @(posedge clk) begin
		if (!rst_n) begin
			fpu_vld_q <= 6'b000000;
		end else if (fpu_pipe_en) begin
			fpu_vld_q <= {fpu_vld_q[4:0], fpu_req_s_vld};
		end
	end

	assign fpu_req_s_rdy = fpu_pipe_en;
	assign fpu_rsp_r_vld = fpu_vld_q[5];
	assign fpu_rsp_r     = fpu_res;

	/* --------------------------------------------------------------------
	 * Externalized 1 KiB LDS SRAM (hw_ram_block W=32, ADDR_W=8, 1-cycle read)
	 *   lds_req_s [40] write, [39:32] addr, [31:0] wdata
	 *   lds_rsp_r [31:0] rdata
	 * ------------------------------------------------------------------ */
	reg         lds_vld_q;
	wire        lds_pipe_en = ~lds_vld_q | lds_rsp_r_rdy;
	wire        lds_fire    = lds_req_s_vld & lds_pipe_en;
	wire        lds_write   = lds_req_s[40];
	wire [7:0]  lds_addr    = lds_req_s[39:32];
	wire [31:0] lds_wdata   = lds_req_s[31:0];
	wire [31:0] lds_dout;

	hw_ram_block #(
		.W      (32),
		.ADDR_W (8)
	) u_lds_ram (
		.clk   (clk),
		.ena   (lds_fire),
		.wea   (lds_write),
		.addra (lds_addr),
		.dina  (lds_wdata),
		.enb   (lds_fire & ~lds_write),
		.addrb (lds_addr),
		.doutb (lds_dout)
	);

	always @(posedge clk) begin
		if (!rst_n) begin
			lds_vld_q <= 1'b0;
		end else if (lds_pipe_en) begin
			lds_vld_q <= lds_req_s_vld;
		end
	end

	assign lds_req_s_rdy = lds_pipe_en;
	assign lds_rsp_r_vld = lds_vld_q;
	assign lds_rsp_r     = lds_dout;
endmodule

`default_nettype wire
