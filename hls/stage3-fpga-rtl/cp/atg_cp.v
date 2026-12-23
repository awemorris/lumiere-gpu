/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp: Command Processor top wrapper (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *   - Instantiates atg_cp_core + atg_amb_wrap
 *   - Exposes unpacked Class E valid/ready HCR, ring, MC, StatePipe, unit kick, and IRQ ports
 *   - Exposes Lumiere 64B AMB client port (amb_req_*, amb_rsp_* without rsp_ready)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer PA_BITS          = 40,
	parameter integer OUTSTANDING_LOG2 = 3
) (
	input  wire                          clk,
	input  wire                          rst_n,
	/* HCR Register Request channel (Class E) */
	input  wire                          reg_req_valid,
	output wire                          reg_req_ready,
	input  wire                          reg_req_write,
	input  wire [16:0]                   reg_req_addr,
	input  wire [31:0]                   reg_req_wdata,
	/* HCR Register Read Data channel (Class E) */
	output wire                          reg_rdata_valid,
	input  wire                          reg_rdata_ready,
	output wire [31:0]                   reg_rdata_data,
	/* Ring Packet Input channel (Class E) */
	input  wire                          pkt_valid,
	output wire                          pkt_ready,
	input  wire [31:0]                   pkt_data,
	/* Memory Ready channel (Class E) */
	input  wire                          mem_ready_valid,
	output wire                          mem_ready_ready,
	input  wire                          mem_ready,
	/* MC Idle channel (Class E) */
	input  wire                          mc_idle_valid,
	output wire                          mc_idle_ready,
	input  wire                          mc_idle,
	/* MC Quiesce Request channel (Class E) */
	output wire                          mc_quiesce_valid,
	input  wire                          mc_quiesce_ready,
	output wire                          mc_quiesce,
	/* StatePipe Broadcast channel (Class E) */
	output wire                          st_pipe_valid,
	input  wire                          st_pipe_ready,
	output wire                          st_pipe_we,
	output wire [9:0]                    st_pipe_idx,
	output wire [31:0]                   st_pipe_wdata,
	output wire [7:0]                    st_pipe_ctrl,
	output wire                          st_pipe_core_rst_n,
	/* VF DrawKick channel (Class E) */
	output wire                          vf_kick_valid,
	input  wire                          vf_kick_ready,
	output wire [31:0]                   vf_kick_index_count,
	output wire [31:0]                   vf_kick_instance_count,
	output wire [31:0]                   vf_kick_first_index,
	output wire [31:0]                   vf_kick_vertex_offset,
	output wire [31:0]                   vf_kick_first_instance,
	output wire                          vf_kick_indexed,
	output wire [3:0]                    vf_kick_topology,
	/* SU CsKick channel (Class E) */
	output wire                          su_kick_valid,
	input  wire                          su_kick_ready,
	output wire [31:0]                   su_kick_base_x,
	output wire [31:0]                   su_kick_base_y,
	output wire [31:0]                   su_kick_base_z,
	output wire [31:0]                   su_kick_count_x,
	output wire [31:0]                   su_kick_count_y,
	output wire [31:0]                   su_kick_count_z,
	output wire [9:0]                    su_kick_wg_size_x,
	output wire [9:0]                    su_kick_wg_size_y,
	output wire [9:0]                    su_kick_wg_size_z,
	output wire [31:0]                   su_kick_pc,
	/* BLT BltKick channel (Class E) */
	output wire                          blt_kick_valid,
	input  wire                          blt_kick_ready,
	output wire [2:0]                    blt_kick_op,
	output wire [31:0]                   blt_kick_dst_addr,
	output wire [31:0]                   blt_kick_src_addr,
	output wire [15:0]                   blt_kick_dst_pitch,
	output wire [15:0]                   blt_kick_src_pitch,
	output wire [15:0]                   blt_kick_width,
	output wire [15:0]                   blt_kick_height,
	output wire [127:0]                  blt_kick_color,
	output wire [7:0]                    blt_kick_fmt,
	/* CPU Firmware Window Command channel (Class E) */
	output wire                          cpu_cmd_valid,
	input  wire                          cpu_cmd_ready,
	output wire                          cpu_cmd_pkt_valid,
	output wire [31:0]                   cpu_cmd_pkt_word,
	output wire [39:0]                   cpu_cmd_dma_addr,
	output wire                          cpu_cmd_dma_go,
	/* Interrupt Edge Output channel (Class E) */
	output wire                          irq_valid,
	input  wire                          irq_ready,
	output wire                          irq,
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
	wire [49:0] reg_req_packed = {
		reg_req_write,
		reg_req_addr,
		reg_req_wdata
	};

	wire  [51:0] st_pipe_packed;
	assign st_pipe_we         = st_pipe_packed[51];
	assign st_pipe_idx        = st_pipe_packed[50:41];
	assign st_pipe_wdata      = st_pipe_packed[40:9];
	assign st_pipe_ctrl       = st_pipe_packed[8:1];
	assign st_pipe_core_rst_n = st_pipe_packed[0];

	wire [164:0] vf_kick_packed;
	assign vf_kick_index_count    = vf_kick_packed[164:133];
	assign vf_kick_instance_count = vf_kick_packed[132:101];
	assign vf_kick_first_index    = vf_kick_packed[100:69];
	assign vf_kick_vertex_offset  = vf_kick_packed[68:37];
	assign vf_kick_first_instance = vf_kick_packed[36:5];
	assign vf_kick_indexed        = vf_kick_packed[4];
	assign vf_kick_topology       = vf_kick_packed[3:0];

	wire [253:0] su_kick_packed;
	assign su_kick_base_x    = su_kick_packed[253:222];
	assign su_kick_base_y    = su_kick_packed[221:190];
	assign su_kick_base_z    = su_kick_packed[189:158];
	assign su_kick_count_x   = su_kick_packed[157:126];
	assign su_kick_count_y   = su_kick_packed[125:94];
	assign su_kick_count_z   = su_kick_packed[93:62];
	assign su_kick_wg_size_x = su_kick_packed[61:52];
	assign su_kick_wg_size_y = su_kick_packed[51:42];
	assign su_kick_wg_size_z = su_kick_packed[41:32];
	assign su_kick_pc        = su_kick_packed[31:0];

	wire [266:0] blt_kick_packed;
	assign blt_kick_op        = blt_kick_packed[266:264];
	assign blt_kick_dst_addr  = blt_kick_packed[263:232];
	assign blt_kick_src_addr  = blt_kick_packed[231:200];
	assign blt_kick_dst_pitch = blt_kick_packed[199:184];
	assign blt_kick_src_pitch = blt_kick_packed[183:168];
	assign blt_kick_width     = blt_kick_packed[167:152];
	assign blt_kick_height    = blt_kick_packed[151:136];
	assign blt_kick_color     = blt_kick_packed[135:8];
	assign blt_kick_fmt       = blt_kick_packed[7:0];

	wire  [73:0] cpu_cmd_packed;
	assign cpu_cmd_pkt_valid = cpu_cmd_packed[73];
	assign cpu_cmd_pkt_word  = cpu_cmd_packed[72:41];
	assign cpu_cmd_dma_addr  = cpu_cmd_packed[40:1];
	assign cpu_cmd_dma_go    = cpu_cmd_packed[0];

	wire [619:0] xls_amb_req_dat;
	wire         xls_amb_req_vld;
	wire         xls_amb_req_rdy;
	wire [522:0] xls_amb_rsp_dat;
	wire         xls_amb_rsp_vld;
	wire         xls_amb_rsp_rdy;

	atg_cp_core u_core (
		.clk               (clk),
		.rst_n             (rst_n),
		._reg_req_r        (reg_req_packed),
		._reg_req_r_vld    (reg_req_valid),
		._reg_req_r_rdy    (reg_req_ready),
		._reg_rdata_s      (reg_rdata_data),
		._reg_rdata_s_vld  (reg_rdata_valid),
		._reg_rdata_s_rdy  (reg_rdata_ready),
		._pkt_r            (pkt_data),
		._pkt_r_vld        (pkt_valid),
		._pkt_r_rdy        (pkt_ready),
		._mem_ready_r      (mem_ready),
		._mem_ready_r_vld  (mem_ready_valid),
		._mem_ready_r_rdy  (mem_ready_ready),
		._mc_idle_r        (mc_idle),
		._mc_idle_r_vld    (mc_idle_valid),
		._mc_idle_r_rdy    (mc_idle_ready),
		._mc_quiesce_s     (mc_quiesce),
		._mc_quiesce_s_vld (mc_quiesce_valid),
		._mc_quiesce_s_rdy (mc_quiesce_ready),
		._amb_req_s        (xls_amb_req_dat),
		._amb_req_s_vld    (xls_amb_req_vld),
		._amb_req_s_rdy    (xls_amb_req_rdy),
		._amb_rsp_r        (xls_amb_rsp_dat),
		._amb_rsp_r_vld    (xls_amb_rsp_vld),
		._amb_rsp_r_rdy    (xls_amb_rsp_rdy),
		._st_pipe_s        (st_pipe_packed),
		._st_pipe_s_vld    (st_pipe_valid),
		._st_pipe_s_rdy    (st_pipe_ready),
		._vf_kick_s        (vf_kick_packed),
		._vf_kick_s_vld    (vf_kick_valid),
		._vf_kick_s_rdy    (vf_kick_ready),
		._su_kick_s        (su_kick_packed),
		._su_kick_s_vld    (su_kick_valid),
		._su_kick_s_rdy    (su_kick_ready),
		._blt_kick_s       (blt_kick_packed),
		._blt_kick_s_vld   (blt_kick_valid),
		._blt_kick_s_rdy   (blt_kick_ready),
		._cpu_cmd_s        (cpu_cmd_packed),
		._cpu_cmd_s_vld    (cpu_cmd_valid),
		._cpu_cmd_s_rdy    (cpu_cmd_ready),
		._irq_s            (irq),
		._irq_s_vld        (irq_valid),
		._irq_s_rdy        (irq_ready)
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

endmodule

`default_nettype wire
