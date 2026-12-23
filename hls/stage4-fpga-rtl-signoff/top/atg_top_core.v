/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_top: Full-chip GPU top integration (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *   - Instantiates atg_top_router + all 10 active block wrappers:
 *     atg_cp, atg_cpu, atg_vf, atg_rx, atg_su, atg_tu, atg_rop, atg_blt, atg_mc, atg_dc
 *   - Connects all inter-block Class E streaming channels matching top.x
 *   - Connects dc_urgent / dc_panic from atg_dc into atg_mc ctrl_dc_urgent / ctrl_dc_panic
 *   - Arbitrates 64B AMB ring clients (BLT via router, CPU, VF, TU, ROP, SU) onto
 *     atg_mc ring_req / unit_rsp with Class E lock-while-waiting arbitration and ID demux
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_top_core #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer PA_BITS          = 40,
	parameter integer OUTSTANDING_LOG2 = 3,
	parameter integer CPU_MEM_ADDR_W   = 12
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
	/* Interrupt Edge Output channel (Class E) */
	output wire                          irq_valid,
	input  wire                          irq_ready,
	output wire                          irq,
	/* AXI4 Master request/response (Class E) */
	output wire                          axi_req_valid,
	input  wire                          axi_req_ready,
	output wire                          axi_req_id,
	output wire                          axi_req_write,
	output wire [63:0]                   axi_req_addr,
	output wire [63:0]                   axi_req_wstrb,
	output wire [511:0]                  axi_req_wdata,
	output wire [3:0]                    axi_req_client_id,
	output wire [7:0]                    axi_req_tag,
	output wire                          axi_req_nocache,
	input  wire                          axi_rsp_valid,
	output wire                          axi_rsp_ready,
	input  wire                          axi_rsp_id,
	input  wire                          axi_rsp_write,
	input  wire [511:0]                  axi_rsp_rdata,
	input  wire                          axi_rsp_error,
	input  wire [3:0]                    axi_rsp_client_id,
	input  wire [7:0]                    axi_rsp_tag,
	input  wire                          axi_rsp_nocache,
	/* Display Controller config & scanout (Class E) */
	input  wire                          dc_cfg_valid,
	output wire                          dc_cfg_ready,
	input  wire                          dc_cfg_enable,
	input  wire [PA_BITS-1:0]            dc_cfg_fb_base,
	input  wire [15:0]                   dc_cfg_pitch_bytes,
	output wire                          dc_px_valid,
	input  wire                          dc_px_ready,
	output wire [23:0]                   dc_px_rgb,
	output wire                          dc_px_de,
	output wire                          dc_px_hs,
	output wire                          dc_px_vs,
	output wire [29:0]                   dc_px_tmds,
	/* CPU Firmware Window Output & IMEM/DMEM Loader */
	output wire                          cpu_win_out_valid,
	input  wire                          cpu_win_out_ready,
	output wire                          cpu_win_out_fw_running,
	output wire                          cpu_win_out_wdt_hold,
	output wire                          cpu_win_out_uop_valid,
	output wire [31:0]                   cpu_win_out_uop_data,
	output wire                          cpu_win_out_dma_error,
	input  wire                          cpu_mem_load_en,
	input  wire [CPU_MEM_ADDR_W-1:0]     cpu_mem_load_addr,
	input  wire [31:0]                   cpu_mem_load_wdata
);

	/* ========================================================================
	 * Localparams (AMB Client IDs matching gpu_types.x)
	 * ======================================================================== */

	localparam [3:0] CLIENT_BLT  = 4'd1;
	localparam [3:0] CLIENT_CPU  = 4'd2;
	localparam [3:0] CLIENT_VF   = 4'd3;
	localparam [3:0] CLIENT_TU   = 4'd4;
	localparam [3:0] CLIENT_ROP  = 4'd5;
	localparam [3:0] CLIENT_SU_D = 4'd7;

	localparam [2:0] RING_SLOT_BLT = 3'd0;
	localparam [2:0] RING_SLOT_CPU = 3'd1;
	localparam [2:0] RING_SLOT_VF  = 3'd2;
	localparam [2:0] RING_SLOT_TU  = 3'd3;
	localparam [2:0] RING_SLOT_ROP = 3'd4;
	localparam [2:0] RING_SLOT_SU  = 3'd5;

	/* ========================================================================
	 * Inter-Block Wires
	 * ======================================================================== */

	/* CP <-> MC / Router */
	wire         mc_idle_vld;
	wire         mc_idle_rdy;
	wire         mc_idle_dat;
	wire         mc_quiesce_vld;
	wire         mc_quiesce_rdy;
	wire         mc_quiesce_dat;

	wire         st_pipe_vld;
	wire         st_pipe_rdy;
	wire         st_pipe_we;
	wire [9:0]   st_pipe_idx;
	wire [31:0]  st_pipe_wdata;
	wire [7:0]   st_pipe_ctrl;
	wire         st_pipe_core_rst_n;
	wire [51:0]  st_pipe_packed = {
		st_pipe_we,
		st_pipe_idx,
		st_pipe_wdata,
		st_pipe_ctrl,
		st_pipe_core_rst_n
	};

	/* Router -> Units StatePipe & Reset/Ctrl */
	wire [51:0]  st_blt_dat;
	wire         st_blt_vld;
	wire         st_blt_rdy;
	wire [51:0]  st_vf_dat;
	wire         st_vf_vld;
	wire         st_vf_rdy;
	wire [51:0]  st_rx_dat;
	wire         st_rx_vld;
	wire         st_rx_rdy;
	wire [51:0]  st_su_dat;
	wire         st_su_vld;
	wire         st_su_rdy;
	wire [51:0]  st_tu_dat;
	wire         st_tu_vld;
	wire         st_tu_rdy;
	wire [51:0]  st_rop_dat;
	wire         st_rop_vld;
	wire         st_rop_rdy;

	wire         cpu_rst_dat;
	wire         cpu_rst_vld;
	wire         cpu_rst_rdy;

	wire [3:0]   mc_ctrl_dat;
	wire         mc_ctrl_vld;
	wire         mc_ctrl_rdy;

	/* CP -> VF / SU / BLT / CPU kicks */
	wire         vf_kick_vld;
	wire         vf_kick_rdy;
	wire [31:0]  vf_kick_index_count;
	wire [31:0]  vf_kick_instance_count;
	wire [31:0]  vf_kick_first_index;
	wire [31:0]  vf_kick_vertex_offset;
	wire [31:0]  vf_kick_first_instance;
	wire         vf_kick_indexed;
	wire [3:0]   vf_kick_topology;
	wire [164:0] vf_kick_packed = {
		vf_kick_index_count,
		vf_kick_instance_count,
		vf_kick_first_index,
		vf_kick_vertex_offset,
		vf_kick_first_instance,
		vf_kick_indexed,
		vf_kick_topology
	};

	wire         su_kick_vld;
	wire         su_kick_rdy;
	wire [31:0]  su_kick_base_x;
	wire [31:0]  su_kick_base_y;
	wire [31:0]  su_kick_base_z;
	wire [31:0]  su_kick_count_x;
	wire [31:0]  su_kick_count_y;
	wire [31:0]  su_kick_count_z;
	wire [9:0]   su_kick_wg_size_x;
	wire [9:0]   su_kick_wg_size_y;
	wire [9:0]   su_kick_wg_size_z;
	wire [31:0]  su_kick_pc;
	wire [253:0] su_kick_packed = {
		su_kick_base_x,
		su_kick_base_y,
		su_kick_base_z,
		su_kick_count_x,
		su_kick_count_y,
		su_kick_count_z,
		su_kick_wg_size_x,
		su_kick_wg_size_y,
		su_kick_wg_size_z,
		su_kick_pc
	};

	wire         blt_kick_vld;
	wire         blt_kick_rdy;
	wire [2:0]   blt_kick_op;
	wire [31:0]  blt_kick_dst_addr;
	wire [31:0]  blt_kick_src_addr;
	wire [15:0]  blt_kick_dst_pitch;
	wire [15:0]  blt_kick_src_pitch;
	wire [15:0]  blt_kick_width;
	wire [15:0]  blt_kick_height;
	wire [127:0] blt_kick_color;
	wire [7:0]   blt_kick_fmt;

	wire         cpu_cmd_vld;
	wire         cpu_cmd_rdy;
	wire         cpu_cmd_pkt_valid;
	wire [31:0]  cpu_cmd_pkt_word;
	wire [39:0]  cpu_cmd_dma_addr;
	wire         cpu_cmd_dma_go;

	/* Graphics pipeline: VF <-> RX <-> SU <-> TU / ROP */
	wire [42:0]  vl_dat;
	wire         vl_vld;
	wire         vl_rdy;

	wire [26:0]  vf_prim_dat;
	wire         vf_prim_vld;
	wire         vf_prim_rdy;

	wire [26:0]  rx_prim_dat;
	wire         rx_prim_vld;
	wire         rx_prim_rdy;

	wire [14:0]  pt_req_dat;
	wire         pt_req_vld;
	wire         pt_req_rdy;

	wire [31:0]  pt_rdata_dat;
	wire         pt_rdata_vld;
	wire         pt_rdata_rdy;

	wire [7:0]   pt_done_dat;
	wire         pt_done_vld;
	wire         pt_done_rdy;

	wire [23:0]  ord_dat;
	wire         ord_vld;
	wire         ord_rdy;

	wire [92:0]  fl_dat;
	wire         fl_vld;
	wire         fl_rdy;

	wire [438:0] tex_req_dat;
	wire         tex_req_vld;
	wire         tex_req_rdy;

	wire         tex_rsp_vld;
	wire         tex_rsp_rdy;
	wire [1:0]   tex_rsp_warp;
	wire [127:0] tex_rsp_rgba0;
	wire [127:0] tex_rsp_rgba1;
	wire [127:0] tex_rsp_rgba2;
	wire [127:0] tex_rsp_rgba3;
	wire         tex_rsp_fault;
	wire [514:0] tex_rsp_packed = {
		tex_rsp_warp,
		tex_rsp_rgba3,
		tex_rsp_rgba2,
		tex_rsp_rgba1,
		tex_rsp_rgba0,
		tex_rsp_fault
	};

	wire [379:0] frag_dat;
	wire         frag_vld;
	wire         frag_rdy;

	/* DC <-> MC direct AMB & urgency */
	wire         dc_amb_req_vld;
	wire         dc_amb_req_rdy;
	wire         dc_amb_req_write;
	wire [33:0]  dc_amb_req_line;
	wire [63:0]  dc_amb_req_be;
	wire [511:0] dc_amb_req_wdata;
	wire [7:0]   dc_amb_req_tag;
	wire         dc_amb_req_nocache;
	wire         dc_amb_rsp_vld;
	wire         dc_amb_rsp_rdy;
	wire         dc_amb_rsp_write;
	wire [7:0]   dc_amb_rsp_tag;
	wire [511:0] dc_amb_rsp_rdata;
	wire         dc_amb_rsp_error;
	wire         dc_amb_rsp_nocache;
	wire         dc_urgent;
	wire         dc_panic;

	/* CP <-> MC direct AMB */
	wire         cp_amb_req_vld;
	wire         cp_amb_req_rdy;
	wire         cp_amb_req_write;
	wire [33:0]  cp_amb_req_line;
	wire [63:0]  cp_amb_req_be;
	wire [511:0] cp_amb_req_wdata;
	wire [7:0]   cp_amb_req_tag;
	wire         cp_amb_req_nocache;
	wire         cp_amb_rsp_vld;
	wire         cp_amb_rsp_rdy;
	wire         cp_amb_rsp_write;
	wire [7:0]   cp_amb_rsp_tag;
	wire [511:0] cp_amb_rsp_rdata;
	wire         cp_amb_rsp_error;
	wire         cp_amb_rsp_nocache;

	/* Ring client AMB ports: BLT (via router), CPU, VF, TU, ROP, SU */
	wire         blt_amb_req_vld;
	wire         blt_amb_req_rdy;
	wire         blt_amb_req_write;
	wire [33:0]  blt_amb_req_line;
	wire [63:0]  blt_amb_req_be;
	wire [511:0] blt_amb_req_wdata;
	wire [7:0]   blt_amb_req_tag;
	wire         blt_amb_req_nocache;
	wire [619:0] blt_amb_req_packed = {
		blt_amb_req_write,
		blt_amb_req_line,
		blt_amb_req_be,
		blt_amb_req_wdata,
		blt_amb_req_tag,
		blt_amb_req_nocache
	};
	wire [522:0] blt_amb_rsp_packed;
	wire         blt_amb_rsp_vld;

	wire [623:0] rtr_ring_req_packed;
	wire         rtr_ring_req_vld;
	wire         rtr_ring_req_rdy;
	wire [526:0] rtr_unit_rsp_packed;
	wire         rtr_unit_rsp_vld;
	wire         rtr_unit_rsp_rdy;

	wire         cpu_amb_req_vld;
	wire         cpu_amb_req_rdy;
	wire         cpu_amb_req_write;
	wire [33:0]  cpu_amb_req_line;
	wire [63:0]  cpu_amb_req_be;
	wire [511:0] cpu_amb_req_wdata;
	wire [7:0]   cpu_amb_req_tag;
	wire         cpu_amb_req_nocache;

	wire         vf_amb_req_vld;
	wire         vf_amb_req_rdy;
	wire         vf_amb_req_write;
	wire [33:0]  vf_amb_req_line;
	wire [63:0]  vf_amb_req_be;
	wire [511:0] vf_amb_req_wdata;
	wire [7:0]   vf_amb_req_tag;
	wire         vf_amb_req_nocache;

	wire         tu_amb_req_vld;
	wire         tu_amb_req_rdy;
	wire         tu_amb_req_write;
	wire [33:0]  tu_amb_req_line;
	wire [63:0]  tu_amb_req_be;
	wire [511:0] tu_amb_req_wdata;
	wire [7:0]   tu_amb_req_tag;
	wire         tu_amb_req_nocache;

	wire         rop_amb_req_vld;
	wire         rop_amb_req_rdy;
	wire         rop_amb_req_write;
	wire [33:0]  rop_amb_req_line;
	wire [63:0]  rop_amb_req_be;
	wire [511:0] rop_amb_req_wdata;
	wire [7:0]   rop_amb_req_tag;
	wire         rop_amb_req_nocache;

	wire         su_amb_req_vld;
	wire         su_amb_req_rdy;
	wire         su_amb_req_write;
	wire [33:0]  su_amb_req_line;
	wire [63:0]  su_amb_req_be;
	wire [511:0] su_amb_req_wdata;
	wire [7:0]   su_amb_req_tag;
	wire         su_amb_req_nocache;

	/* MC Ring Master Port */
	wire         mc_ring_req_vld;
	wire         mc_ring_req_rdy;
	reg  [3:0]   mc_ring_req_client_id;
	reg          mc_ring_req_write;
	reg  [33:0]  mc_ring_req_line;
	reg  [63:0]  mc_ring_req_be;
	reg  [511:0] mc_ring_req_wdata;
	reg  [7:0]   mc_ring_req_tag;
	reg          mc_ring_req_nocache;

	wire         mc_unit_rsp_vld;
	wire         mc_unit_rsp_rdy;
	wire [3:0]   mc_unit_rsp_client_id;
	wire         mc_unit_rsp_write;
	wire [7:0]   mc_unit_rsp_tag;
	wire [511:0] mc_unit_rsp_rdata;
	wire         mc_unit_rsp_error;
	wire         mc_unit_rsp_nocache;

	/* Unused tied-off status/abort/busy wires */
	wire         unused_vf_abort_rdy;
	wire         unused_vf_busy_dat;
	wire         unused_vf_busy_vld;
	wire         unused_rx_abort_rdy;
	wire         unused_rx_busy_dat;
	wire         unused_rx_busy_vld;
	wire         unused_su_abort_rdy;
	wire [36:0]  unused_su_fault_dat;
	wire         unused_su_fault_vld;
	wire         unused_tu_abort_rdy;
	wire         unused_tu_desc_rdy;
	wire         unused_rop_abort_rdy;
	wire         unused_rop_cfg_rdy;
	wire [39:0]  unused_rop_occ_dat;
	wire         unused_rop_occ_vld;
	wire         unused_blt_abort_rdy;
	wire         unused_blt_status_vld;
	wire         unused_blt_status_busy;
	wire         unused_blt_status_done;
	wire         unused_blt_status_error;

	/* ========================================================================
	 * 64B AMB Ring Arbiter (BLT-router, CPU, VF, TU, ROP, SU -> MC ring_req)
	 * ======================================================================== */

	reg        ring_lock_q;
	reg  [2:0] ring_grant_q;
	reg  [2:0] ring_pick;
	reg        ring_any;

	always @(*) begin
		ring_pick = RING_SLOT_BLT;
		ring_any  = 1'b0;
		if (su_amb_req_vld) begin
			ring_pick = RING_SLOT_SU;
			ring_any  = 1'b1;
		end
		if (rop_amb_req_vld) begin
			ring_pick = RING_SLOT_ROP;
			ring_any  = 1'b1;
		end
		if (tu_amb_req_vld) begin
			ring_pick = RING_SLOT_TU;
			ring_any  = 1'b1;
		end
		if (vf_amb_req_vld) begin
			ring_pick = RING_SLOT_VF;
			ring_any  = 1'b1;
		end
		if (cpu_amb_req_vld) begin
			ring_pick = RING_SLOT_CPU;
			ring_any  = 1'b1;
		end
		if (rtr_ring_req_vld) begin
			ring_pick = RING_SLOT_BLT;
			ring_any  = 1'b1;
		end
	end

	wire [2:0] ring_grant = ring_lock_q ? ring_grant_q : ring_pick;
	assign mc_ring_req_vld = ring_lock_q ? 1'b1 : ring_any;

	always @(posedge clk) begin
		if (!rst_n) begin
			ring_lock_q  <= 1'b0;
			ring_grant_q <= RING_SLOT_BLT;
		end else if (mc_ring_req_vld && !mc_ring_req_rdy) begin
			ring_lock_q  <= 1'b1;
			ring_grant_q <= ring_grant;
		end else if (mc_ring_req_vld && mc_ring_req_rdy) begin
			ring_lock_q  <= 1'b0;
		end
	end

	always @(*) begin
		mc_ring_req_client_id = CLIENT_BLT;
		mc_ring_req_write     = 1'b0;
		mc_ring_req_line      = 34'd0;
		mc_ring_req_be        = 64'd0;
		mc_ring_req_wdata     = 512'd0;
		mc_ring_req_tag       = 8'd0;
		mc_ring_req_nocache   = 1'b0;
		case (ring_grant)
			RING_SLOT_BLT: begin
				mc_ring_req_client_id = rtr_ring_req_packed[623:620];
				mc_ring_req_write     = rtr_ring_req_packed[619];
				mc_ring_req_line      = rtr_ring_req_packed[618:585];
				mc_ring_req_be        = rtr_ring_req_packed[584:521];
				mc_ring_req_wdata     = rtr_ring_req_packed[520:9];
				mc_ring_req_tag       = rtr_ring_req_packed[8:1];
				mc_ring_req_nocache   = rtr_ring_req_packed[0];
			end
			RING_SLOT_CPU: begin
				mc_ring_req_client_id = CLIENT_CPU;
				mc_ring_req_write     = cpu_amb_req_write;
				mc_ring_req_line      = cpu_amb_req_line;
				mc_ring_req_be        = cpu_amb_req_be;
				mc_ring_req_wdata     = cpu_amb_req_wdata;
				mc_ring_req_tag       = cpu_amb_req_tag;
				mc_ring_req_nocache   = cpu_amb_req_nocache;
			end
			RING_SLOT_VF: begin
				mc_ring_req_client_id = CLIENT_VF;
				mc_ring_req_write     = vf_amb_req_write;
				mc_ring_req_line      = vf_amb_req_line;
				mc_ring_req_be        = vf_amb_req_be;
				mc_ring_req_wdata     = vf_amb_req_wdata;
				mc_ring_req_tag       = vf_amb_req_tag;
				mc_ring_req_nocache   = vf_amb_req_nocache;
			end
			RING_SLOT_TU: begin
				mc_ring_req_client_id = CLIENT_TU;
				mc_ring_req_write     = tu_amb_req_write;
				mc_ring_req_line      = tu_amb_req_line;
				mc_ring_req_be        = tu_amb_req_be;
				mc_ring_req_wdata     = tu_amb_req_wdata;
				mc_ring_req_tag       = tu_amb_req_tag;
				mc_ring_req_nocache   = tu_amb_req_nocache;
			end
			RING_SLOT_ROP: begin
				mc_ring_req_client_id = CLIENT_ROP;
				mc_ring_req_write     = rop_amb_req_write;
				mc_ring_req_line      = rop_amb_req_line;
				mc_ring_req_be        = rop_amb_req_be;
				mc_ring_req_wdata     = rop_amb_req_wdata;
				mc_ring_req_tag       = rop_amb_req_tag;
				mc_ring_req_nocache   = rop_amb_req_nocache;
			end
			RING_SLOT_SU: begin
				mc_ring_req_client_id = CLIENT_SU_D;
				mc_ring_req_write     = su_amb_req_write;
				mc_ring_req_line      = su_amb_req_line;
				mc_ring_req_be        = su_amb_req_be;
				mc_ring_req_wdata     = su_amb_req_wdata;
				mc_ring_req_tag       = su_amb_req_tag;
				mc_ring_req_nocache   = su_amb_req_nocache;
			end
			default: ;
		endcase
	end

	wire ring_accept = mc_ring_req_vld & mc_ring_req_rdy;
	assign rtr_ring_req_rdy = ring_accept & (ring_grant == RING_SLOT_BLT);
	assign cpu_amb_req_rdy  = ring_accept & (ring_grant == RING_SLOT_CPU);
	assign vf_amb_req_rdy   = ring_accept & (ring_grant == RING_SLOT_VF);
	assign tu_amb_req_rdy   = ring_accept & (ring_grant == RING_SLOT_TU);
	assign rop_amb_req_rdy  = ring_accept & (ring_grant == RING_SLOT_ROP);
	assign su_amb_req_rdy   = ring_accept & (ring_grant == RING_SLOT_SU);

	/* ========================================================================
	 * 64B AMB Ring Response Demux (MC unit_rsp -> router / CPU / VF / TU / ROP / SU)
	 * ======================================================================== */

	assign rtr_unit_rsp_vld    = mc_unit_rsp_vld & (mc_unit_rsp_client_id == CLIENT_BLT);
	assign rtr_unit_rsp_packed = {
		mc_unit_rsp_client_id,
		mc_unit_rsp_write,
		mc_unit_rsp_tag,
		mc_unit_rsp_rdata,
		mc_unit_rsp_error,
		mc_unit_rsp_nocache
	};

	wire cpu_amb_rsp_vld = mc_unit_rsp_vld & (mc_unit_rsp_client_id == CLIENT_CPU);
	wire vf_amb_rsp_vld  = mc_unit_rsp_vld & (mc_unit_rsp_client_id == CLIENT_VF);
	wire tu_amb_rsp_vld  = mc_unit_rsp_vld & (mc_unit_rsp_client_id == CLIENT_TU);
	wire rop_amb_rsp_vld = mc_unit_rsp_vld & (mc_unit_rsp_client_id == CLIENT_ROP);
	wire su_amb_rsp_vld  = mc_unit_rsp_vld & (mc_unit_rsp_client_id == CLIENT_SU_D);

	assign mc_unit_rsp_rdy = (mc_unit_rsp_client_id == CLIENT_BLT) ? rtr_unit_rsp_rdy : 1'b1;

	/* ========================================================================
	 * Top Router Instance
	 * ======================================================================== */

	atg_top_router u_router (
		.clk               (clk),
		.rst_n             (rst_n),
		._st_pipe_r        (st_pipe_packed),
		._st_pipe_r_vld    (st_pipe_vld),
		._st_pipe_r_rdy    (st_pipe_rdy),
		._mc_quiesce_r     (mc_quiesce_dat),
		._mc_quiesce_r_vld (mc_quiesce_vld),
		._mc_quiesce_r_rdy (mc_quiesce_rdy),
		._pt_done_r        (pt_done_dat),
		._pt_done_r_vld    (pt_done_vld),
		._pt_done_r_rdy    (pt_done_rdy),
		._vf_prim_r        (vf_prim_dat),
		._vf_prim_r_vld    (vf_prim_vld),
		._vf_prim_r_rdy    (vf_prim_rdy),
		._rx_prim_s        (rx_prim_dat),
		._rx_prim_s_vld    (rx_prim_vld),
		._rx_prim_s_rdy    (rx_prim_rdy),
		._blt_req_r        (blt_amb_req_packed),
		._blt_req_r_vld    (blt_amb_req_vld),
		._blt_req_r_rdy    (blt_amb_req_rdy),
		._unit_rsp_r       (rtr_unit_rsp_packed),
		._unit_rsp_r_vld   (rtr_unit_rsp_vld),
		._unit_rsp_r_rdy   (rtr_unit_rsp_rdy),
		._blt_rsp_s        (blt_amb_rsp_packed),
		._blt_rsp_s_vld    (blt_amb_rsp_vld),
		._blt_rsp_s_rdy    (1'b1),
		._cpu_rst_s        (cpu_rst_dat),
		._cpu_rst_s_vld    (cpu_rst_vld),
		._cpu_rst_s_rdy    (cpu_rst_rdy),
		._mc_ctrl_s        (mc_ctrl_dat),
		._mc_ctrl_s_vld    (mc_ctrl_vld),
		._mc_ctrl_s_rdy    (mc_ctrl_rdy),
		._ring_req_s       (rtr_ring_req_packed),
		._ring_req_s_vld   (rtr_ring_req_vld),
		._ring_req_s_rdy   (rtr_ring_req_rdy),
		._st_blt_s         (st_blt_dat),
		._st_blt_s_vld     (st_blt_vld),
		._st_blt_s_rdy     (st_blt_rdy),
		._st_vf_s          (st_vf_dat),
		._st_vf_s_vld      (st_vf_vld),
		._st_vf_s_rdy      (st_vf_rdy),
		._st_rx_s          (st_rx_dat),
		._st_rx_s_vld      (st_rx_vld),
		._st_rx_s_rdy      (st_rx_rdy),
		._st_su_s          (st_su_dat),
		._st_su_s_vld      (st_su_vld),
		._st_su_s_rdy      (st_su_rdy),
		._st_tu_s          (st_tu_dat),
		._st_tu_s_vld      (st_tu_vld),
		._st_tu_s_rdy      (st_tu_rdy),
		._st_rop_s         (st_rop_dat),
		._st_rop_s_vld     (st_rop_vld),
		._st_rop_s_rdy     (st_rop_rdy)
	);

	/* ========================================================================
	 * 10 Active Block Instances
	 * ======================================================================== */

	atg_cp #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2)
	) u_cp (
		.clk                    (clk),
		.rst_n                  (rst_n),
		.reg_req_valid          (reg_req_valid),
		.reg_req_ready          (reg_req_ready),
		.reg_req_write          (reg_req_write),
		.reg_req_addr           (reg_req_addr),
		.reg_req_wdata          (reg_req_wdata),
		.reg_rdata_valid        (reg_rdata_valid),
		.reg_rdata_ready        (reg_rdata_ready),
		.reg_rdata_data         (reg_rdata_data),
		.pkt_valid              (pkt_valid),
		.pkt_ready              (pkt_ready),
		.pkt_data               (pkt_data),
		.mem_ready_valid        (mem_ready_valid),
		.mem_ready_ready        (mem_ready_ready),
		.mem_ready              (mem_ready),
		.mc_idle_valid          (mc_idle_vld),
		.mc_idle_ready          (mc_idle_rdy),
		.mc_idle                (mc_idle_dat),
		.mc_quiesce_valid       (mc_quiesce_vld),
		.mc_quiesce_ready       (mc_quiesce_rdy),
		.mc_quiesce             (mc_quiesce_dat),
		.st_pipe_valid          (st_pipe_vld),
		.st_pipe_ready          (st_pipe_rdy),
		.st_pipe_we             (st_pipe_we),
		.st_pipe_idx            (st_pipe_idx),
		.st_pipe_wdata          (st_pipe_wdata),
		.st_pipe_ctrl           (st_pipe_ctrl),
		.st_pipe_core_rst_n     (st_pipe_core_rst_n),
		.vf_kick_valid          (vf_kick_vld),
		.vf_kick_ready          (vf_kick_rdy),
		.vf_kick_index_count    (vf_kick_index_count),
		.vf_kick_instance_count (vf_kick_instance_count),
		.vf_kick_first_index    (vf_kick_first_index),
		.vf_kick_vertex_offset  (vf_kick_vertex_offset),
		.vf_kick_first_instance (vf_kick_first_instance),
		.vf_kick_indexed        (vf_kick_indexed),
		.vf_kick_topology       (vf_kick_topology),
		.su_kick_valid          (su_kick_vld),
		.su_kick_ready          (su_kick_rdy),
		.su_kick_base_x         (su_kick_base_x),
		.su_kick_base_y         (su_kick_base_y),
		.su_kick_base_z         (su_kick_base_z),
		.su_kick_count_x        (su_kick_count_x),
		.su_kick_count_y        (su_kick_count_y),
		.su_kick_count_z        (su_kick_count_z),
		.su_kick_wg_size_x      (su_kick_wg_size_x),
		.su_kick_wg_size_y      (su_kick_wg_size_y),
		.su_kick_wg_size_z      (su_kick_wg_size_z),
		.su_kick_pc             (su_kick_pc),
		.blt_kick_valid         (blt_kick_vld),
		.blt_kick_ready         (blt_kick_rdy),
		.blt_kick_op            (blt_kick_op),
		.blt_kick_dst_addr      (blt_kick_dst_addr),
		.blt_kick_src_addr      (blt_kick_src_addr),
		.blt_kick_dst_pitch     (blt_kick_dst_pitch),
		.blt_kick_src_pitch     (blt_kick_src_pitch),
		.blt_kick_width         (blt_kick_width),
		.blt_kick_height        (blt_kick_height),
		.blt_kick_color         (blt_kick_color),
		.blt_kick_fmt           (blt_kick_fmt),
		.cpu_cmd_valid          (cpu_cmd_vld),
		.cpu_cmd_ready          (cpu_cmd_rdy),
		.cpu_cmd_pkt_valid      (cpu_cmd_pkt_valid),
		.cpu_cmd_pkt_word       (cpu_cmd_pkt_word),
		.cpu_cmd_dma_addr       (cpu_cmd_dma_addr),
		.cpu_cmd_dma_go         (cpu_cmd_dma_go),
		.irq_valid              (irq_valid),
		.irq_ready              (irq_ready),
		.irq                    (irq),
		.amb_req_valid          (cp_amb_req_vld),
		.amb_req_ready          (cp_amb_req_rdy),
		.amb_req_write          (cp_amb_req_write),
		.amb_req_line           (cp_amb_req_line),
		.amb_req_be             (cp_amb_req_be),
		.amb_req_wdata          (cp_amb_req_wdata),
		.amb_req_tag            (cp_amb_req_tag),
		.amb_req_nocache        (cp_amb_req_nocache),
		.amb_rsp_valid          (cp_amb_rsp_vld),
		.amb_rsp_write          (cp_amb_rsp_write),
		.amb_rsp_tag            (cp_amb_rsp_tag),
		.amb_rsp_rdata          (cp_amb_rsp_rdata),
		.amb_rsp_error          (cp_amb_rsp_error),
		.amb_rsp_nocache        (cp_amb_rsp_nocache)
	);

	atg_cpu #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2),
		.MEM_ADDR_W       (CPU_MEM_ADDR_W)
	) u_cpu (
		.clk                (clk),
		.rst_n              (rst_n),
		.core_rst_n_valid   (cpu_rst_vld),
		.core_rst_n_ready   (cpu_rst_rdy),
		.core_rst_n         (cpu_rst_dat),
		.mem_load_en        (cpu_mem_load_en),
		.mem_load_addr      (cpu_mem_load_addr),
		.mem_load_wdata     (cpu_mem_load_wdata),
		.win_cmd_valid      (cpu_cmd_vld),
		.win_cmd_ready      (cpu_cmd_rdy),
		.win_cmd_pkt_valid  (cpu_cmd_pkt_valid),
		.win_cmd_pkt_word   (cpu_cmd_pkt_word),
		.win_cmd_dma_addr   (cpu_cmd_dma_addr),
		.win_cmd_dma_go     (cpu_cmd_dma_go),
		.win_out_valid      (cpu_win_out_valid),
		.win_out_ready      (cpu_win_out_ready),
		.win_out_fw_running (cpu_win_out_fw_running),
		.win_out_wdt_hold   (cpu_win_out_wdt_hold),
		.win_out_uop_valid  (cpu_win_out_uop_valid),
		.win_out_uop_data   (cpu_win_out_uop_data),
		.win_out_dma_error  (cpu_win_out_dma_error),
		.amb_req_valid      (cpu_amb_req_vld),
		.amb_req_ready      (cpu_amb_req_rdy),
		.amb_req_write      (cpu_amb_req_write),
		.amb_req_line       (cpu_amb_req_line),
		.amb_req_be         (cpu_amb_req_be),
		.amb_req_wdata      (cpu_amb_req_wdata),
		.amb_req_tag        (cpu_amb_req_tag),
		.amb_req_nocache    (cpu_amb_req_nocache),
		.amb_rsp_valid      (cpu_amb_rsp_vld),
		.amb_rsp_write      (mc_unit_rsp_write),
		.amb_rsp_tag        (mc_unit_rsp_tag),
		.amb_rsp_rdata      (mc_unit_rsp_rdata),
		.amb_rsp_error      (mc_unit_rsp_error),
		.amb_rsp_nocache    (mc_unit_rsp_nocache)
	);

	atg_vf #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2)
	) u_vf (
		.clk             (clk),
		.rst_n           (rst_n),
		.ctrl_r          (st_vf_dat),
		.ctrl_r_vld      (st_vf_vld),
		.ctrl_r_rdy      (st_vf_rdy),
		.kick_r          (vf_kick_packed),
		.kick_r_vld      (vf_kick_vld),
		.kick_r_rdy      (vf_kick_rdy),
		.abort_r         (1'b0),
		.abort_r_vld     (1'b0),
		.abort_r_rdy     (unused_vf_abort_rdy),
		.amb_req_valid   (vf_amb_req_vld),
		.amb_req_ready   (vf_amb_req_rdy),
		.amb_req_write   (vf_amb_req_write),
		.amb_req_line    (vf_amb_req_line),
		.amb_req_be      (vf_amb_req_be),
		.amb_req_wdata   (vf_amb_req_wdata),
		.amb_req_tag     (vf_amb_req_tag),
		.amb_req_nocache (vf_amb_req_nocache),
		.amb_rsp_valid   (vf_amb_rsp_vld),
		.amb_rsp_write   (mc_unit_rsp_write),
		.amb_rsp_tag     (mc_unit_rsp_tag),
		.amb_rsp_rdata   (mc_unit_rsp_rdata),
		.amb_rsp_error   (mc_unit_rsp_error),
		.amb_rsp_nocache (mc_unit_rsp_nocache),
		.vl_s            (vl_dat),
		.vl_s_vld        (vl_vld),
		.vl_s_rdy        (vl_rdy),
		.prim_s          (vf_prim_dat),
		.prim_s_vld      (vf_prim_vld),
		.prim_s_rdy      (vf_prim_rdy),
		.busy_s          (unused_vf_busy_dat),
		.busy_s_vld      (unused_vf_busy_vld),
		.busy_s_rdy      (1'b1)
	);

	atg_rx u_rx (
		.clk            (clk),
		.rst_n          (rst_n),
		.ctrl_r         (st_rx_dat),
		.ctrl_r_vld     (st_rx_vld),
		.ctrl_r_rdy     (st_rx_rdy),
		.prim_r         (rx_prim_dat),
		.prim_r_vld     (rx_prim_vld),
		.prim_r_rdy     (rx_prim_rdy),
		.abort_r        (1'b0),
		.abort_r_vld    (1'b0),
		.abort_r_rdy    (unused_rx_abort_rdy),
		.pt_req_s       (pt_req_dat),
		.pt_req_s_vld   (pt_req_vld),
		.pt_req_s_rdy   (pt_req_rdy),
		.pt_rdata_r     (pt_rdata_dat),
		.pt_rdata_r_vld (pt_rdata_vld),
		.pt_rdata_r_rdy (pt_rdata_rdy),
		.ord_s          (ord_dat),
		.ord_s_vld      (ord_vld),
		.ord_s_rdy      (ord_rdy),
		.fl_s           (fl_dat),
		.fl_s_vld       (fl_vld),
		.fl_s_rdy       (fl_rdy),
		.busy_s         (unused_rx_busy_dat),
		.busy_s_vld     (unused_rx_busy_vld),
		.busy_s_rdy     (1'b1)
	);

	atg_su u_su (
		.clk             (clk),
		.rst_n           (rst_n),
		.ctrl_r          (st_su_dat),
		.ctrl_r_vld      (st_su_vld),
		.ctrl_r_rdy      (st_su_rdy),
		.abort_r         (1'b0),
		.abort_r_vld     (1'b0),
		.abort_r_rdy     (unused_su_abort_rdy),
		.cs_kick_r       (su_kick_packed),
		.cs_kick_r_vld   (su_kick_vld),
		.cs_kick_r_rdy   (su_kick_rdy),
		.vl_r            (vl_dat),
		.vl_r_vld        (vl_vld),
		.vl_r_rdy        (vl_rdy),
		.fl_r            (fl_dat),
		.fl_r_vld        (fl_vld),
		.fl_r_rdy        (fl_rdy),
		.pt_req_r        (pt_req_dat),
		.pt_req_r_vld    (pt_req_vld),
		.pt_req_r_rdy    (pt_req_rdy),
		.pt_rdata_s      (pt_rdata_dat),
		.pt_rdata_s_vld  (pt_rdata_vld),
		.pt_rdata_s_rdy  (pt_rdata_rdy),
		.pt_done_s       (pt_done_dat),
		.pt_done_s_vld   (pt_done_vld),
		.pt_done_s_rdy   (pt_done_rdy),
		.tex_req_s       (tex_req_dat),
		.tex_req_s_vld   (tex_req_vld),
		.tex_req_s_rdy   (tex_req_rdy),
		.tex_rsp_r       (tex_rsp_packed),
		.tex_rsp_r_vld   (tex_rsp_vld),
		.tex_rsp_r_rdy   (tex_rsp_rdy),
		.amb_req_valid   (su_amb_req_vld),
		.amb_req_ready   (su_amb_req_rdy),
		.amb_req_write   (su_amb_req_write),
		.amb_req_line    (su_amb_req_line),
		.amb_req_be      (su_amb_req_be),
		.amb_req_wdata   (su_amb_req_wdata),
		.amb_req_tag     (su_amb_req_tag),
		.amb_req_nocache (su_amb_req_nocache),
		.amb_rsp_valid   (su_amb_rsp_vld),
		.amb_rsp_write   (mc_unit_rsp_write),
		.amb_rsp_tag     (mc_unit_rsp_tag),
		.amb_rsp_rdata   (mc_unit_rsp_rdata),
		.amb_rsp_error   (mc_unit_rsp_error),
		.amb_rsp_nocache (mc_unit_rsp_nocache),
		.frag_s          (frag_dat),
		.frag_s_vld      (frag_vld),
		.frag_s_rdy      (frag_rdy),
		.fault_s         (unused_su_fault_dat),
		.fault_s_vld     (unused_su_fault_vld),
		.fault_s_rdy     (1'b1)
	);

	atg_tu #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2)
	) u_tu (
		.clk             (clk),
		.rst_n           (rst_n),
		.ctrl_valid      (st_tu_vld),
		.ctrl_ready      (st_tu_rdy),
		.ctrl_we         (st_tu_dat[51]),
		.ctrl_idx        (st_tu_dat[50:41]),
		.ctrl_wdata      (st_tu_dat[40:9]),
		.ctrl_ctrl       (st_tu_dat[8:1]),
		.ctrl_core_rst_n (st_tu_dat[0]),
		.abort_valid     (1'b0),
		.abort_ready     (unused_tu_abort_rdy),
		.abort_flag      (1'b0),
		.req_valid       (tex_req_vld),
		.req_ready       (tex_req_rdy),
		.req_warp        (tex_req_dat[438:437]),
		.req_mask        (tex_req_dat[436:405]),
		.req_set_id      (tex_req_dat[404:402]),
		.req_idx         (tex_req_dat[401:389]),
		.req_vs          (tex_req_dat[388]),
		.req_u0          (tex_req_dat[291:260]),
		.req_u1          (tex_req_dat[323:292]),
		.req_u2          (tex_req_dat[355:324]),
		.req_u3          (tex_req_dat[387:356]),
		.req_v0          (tex_req_dat[163:132]),
		.req_v1          (tex_req_dat[195:164]),
		.req_v2          (tex_req_dat[227:196]),
		.req_v3          (tex_req_dat[259:228]),
		.req_lod0        (tex_req_dat[35:4]),
		.req_lod1        (tex_req_dat[67:36]),
		.req_lod2        (tex_req_dat[99:68]),
		.req_lod3        (tex_req_dat[131:100]),
		.req_op          (tex_req_dat[3:0]),
		.desc_valid      (1'b0),
		.desc_ready      (unused_tu_desc_rdy),
		.desc_base_addr  (40'd0),
		.desc_width      (16'd0),
		.desc_height     (16'd0),
		.desc_fmt        (8'd0),
		.desc_is_null    (1'b0),
		.desc_is_int_fmt (1'b0),
		.rsp_valid       (tex_rsp_vld),
		.rsp_ready       (tex_rsp_rdy),
		.rsp_warp        (tex_rsp_warp),
		.rsp_rgba0       (tex_rsp_rgba0),
		.rsp_rgba1       (tex_rsp_rgba1),
		.rsp_rgba2       (tex_rsp_rgba2),
		.rsp_rgba3       (tex_rsp_rgba3),
		.rsp_fault       (tex_rsp_fault),
		.amb_req_valid   (tu_amb_req_vld),
		.amb_req_ready   (tu_amb_req_rdy),
		.amb_req_write   (tu_amb_req_write),
		.amb_req_line    (tu_amb_req_line),
		.amb_req_be      (tu_amb_req_be),
		.amb_req_wdata   (tu_amb_req_wdata),
		.amb_req_tag     (tu_amb_req_tag),
		.amb_req_nocache (tu_amb_req_nocache),
		.amb_rsp_valid   (tu_amb_rsp_vld),
		.amb_rsp_write   (mc_unit_rsp_write),
		.amb_rsp_tag     (mc_unit_rsp_tag),
		.amb_rsp_rdata   (mc_unit_rsp_rdata),
		.amb_rsp_error   (mc_unit_rsp_error),
		.amb_rsp_nocache (mc_unit_rsp_nocache)
	);

	atg_rop #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2)
	) u_rop (
		.clk             (clk),
		.rst_n           (rst_n),
		.ctrl_r          (st_rop_dat),
		.ctrl_r_vld      (st_rop_vld),
		.ctrl_r_rdy      (st_rop_rdy),
		.abort_r         (1'b0),
		.abort_r_vld     (1'b0),
		.abort_r_rdy     (unused_rop_abort_rdy),
		.cfg_r           (102'd0),
		.cfg_r_vld       (1'b0),
		.cfg_r_rdy       (unused_rop_cfg_rdy),
		.ord_r           (ord_dat),
		.ord_r_vld       (ord_vld),
		.ord_r_rdy       (ord_rdy),
		.frag_r          (frag_dat),
		.frag_r_vld      (frag_vld),
		.frag_r_rdy      (frag_rdy),
		.occ_s           (unused_rop_occ_dat),
		.occ_s_vld       (unused_rop_occ_vld),
		.occ_s_rdy       (1'b1),
		.amb_req_valid   (rop_amb_req_vld),
		.amb_req_ready   (rop_amb_req_rdy),
		.amb_req_write   (rop_amb_req_write),
		.amb_req_line    (rop_amb_req_line),
		.amb_req_be      (rop_amb_req_be),
		.amb_req_wdata   (rop_amb_req_wdata),
		.amb_req_tag     (rop_amb_req_tag),
		.amb_req_nocache (rop_amb_req_nocache),
		.amb_rsp_valid   (rop_amb_rsp_vld),
		.amb_rsp_write   (mc_unit_rsp_write),
		.amb_rsp_tag     (mc_unit_rsp_tag),
		.amb_rsp_rdata   (mc_unit_rsp_rdata),
		.amb_rsp_error   (mc_unit_rsp_error),
		.amb_rsp_nocache (mc_unit_rsp_nocache)
	);

	atg_blt #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2)
	) u_blt (
		.clk             (clk),
		.rst_n           (rst_n),
		.ctrl_valid      (st_blt_vld),
		.ctrl_ready      (st_blt_rdy),
		.ctrl_we         (st_blt_dat[51]),
		.ctrl_idx        (st_blt_dat[50:41]),
		.ctrl_wdata      (st_blt_dat[40:9]),
		.ctrl_ctrl       (st_blt_dat[8:1]),
		.ctrl_core_rst_n (st_blt_dat[0]),
		.kick_valid      (blt_kick_vld),
		.kick_ready      (blt_kick_rdy),
		.kick_op         (blt_kick_op),
		.kick_dst_addr   (blt_kick_dst_addr),
		.kick_src_addr   (blt_kick_src_addr),
		.kick_dst_pitch  (blt_kick_dst_pitch),
		.kick_src_pitch  (blt_kick_src_pitch),
		.kick_width      (blt_kick_width),
		.kick_height     (blt_kick_height),
		.kick_color      (blt_kick_color),
		.kick_fmt        (blt_kick_fmt),
		.abort_valid     (1'b0),
		.abort_ready     (unused_blt_abort_rdy),
		.abort_flag      (1'b0),
		.status_valid    (unused_blt_status_vld),
		.status_ready    (1'b1),
		.status_busy     (unused_blt_status_busy),
		.status_done     (unused_blt_status_done),
		.status_error    (unused_blt_status_error),
		.amb_req_valid   (blt_amb_req_vld),
		.amb_req_ready   (blt_amb_req_rdy),
		.amb_req_write   (blt_amb_req_write),
		.amb_req_line    (blt_amb_req_line),
		.amb_req_be      (blt_amb_req_be),
		.amb_req_wdata   (blt_amb_req_wdata),
		.amb_req_tag     (blt_amb_req_tag),
		.amb_req_nocache (blt_amb_req_nocache),
		.amb_rsp_valid   (blt_amb_rsp_vld),
		.amb_rsp_write   (blt_amb_rsp_packed[522]),
		.amb_rsp_tag     (blt_amb_rsp_packed[521:514]),
		.amb_rsp_rdata   (blt_amb_rsp_packed[513:2]),
		.amb_rsp_error   (blt_amb_rsp_packed[1]),
		.amb_rsp_nocache (blt_amb_rsp_packed[0])
	);

	atg_mc u_mc (
		.clk                (clk),
		.rst_n              (rst_n),
		.ctrl_valid         (mc_ctrl_vld),
		.ctrl_ready         (mc_ctrl_rdy),
		.ctrl_quiesce       (mc_ctrl_dat[3]),
		.ctrl_flush         (mc_ctrl_dat[2]),
		.ctrl_dc_urgent     (dc_urgent),
		.ctrl_dc_panic      (dc_panic),
		.dc_req_valid       (dc_amb_req_vld),
		.dc_req_ready       (dc_amb_req_rdy),
		.dc_req_write       (dc_amb_req_write),
		.dc_req_line        (dc_amb_req_line),
		.dc_req_be          (dc_amb_req_be),
		.dc_req_wdata       (dc_amb_req_wdata),
		.dc_req_tag         (dc_amb_req_tag),
		.dc_req_nocache     (dc_amb_req_nocache),
		.dc_rsp_valid       (dc_amb_rsp_vld),
		.dc_rsp_ready       (dc_amb_rsp_rdy),
		.dc_rsp_write       (dc_amb_rsp_write),
		.dc_rsp_tag         (dc_amb_rsp_tag),
		.dc_rsp_rdata       (dc_amb_rsp_rdata),
		.dc_rsp_error       (dc_amb_rsp_error),
		.dc_rsp_nocache     (dc_amb_rsp_nocache),
		.cp_req_valid       (cp_amb_req_vld),
		.cp_req_ready       (cp_amb_req_rdy),
		.cp_req_write       (cp_amb_req_write),
		.cp_req_line        (cp_amb_req_line),
		.cp_req_be          (cp_amb_req_be),
		.cp_req_wdata       (cp_amb_req_wdata),
		.cp_req_tag         (cp_amb_req_tag),
		.cp_req_nocache     (cp_amb_req_nocache),
		.cp_rsp_valid       (cp_amb_rsp_vld),
		.cp_rsp_ready       (cp_amb_rsp_rdy),
		.cp_rsp_write       (cp_amb_rsp_write),
		.cp_rsp_tag         (cp_amb_rsp_tag),
		.cp_rsp_rdata       (cp_amb_rsp_rdata),
		.cp_rsp_error       (cp_amb_rsp_error),
		.cp_rsp_nocache     (cp_amb_rsp_nocache),
		.ring_req_valid     (mc_ring_req_vld),
		.ring_req_ready     (mc_ring_req_rdy),
		.ring_req_client_id (mc_ring_req_client_id),
		.ring_req_write     (mc_ring_req_write),
		.ring_req_line      (mc_ring_req_line),
		.ring_req_be        (mc_ring_req_be),
		.ring_req_wdata     (mc_ring_req_wdata),
		.ring_req_tag       (mc_ring_req_tag),
		.ring_req_nocache   (mc_ring_req_nocache),
		.unit_rsp_valid     (mc_unit_rsp_vld),
		.unit_rsp_ready     (mc_unit_rsp_rdy),
		.unit_rsp_client_id (mc_unit_rsp_client_id),
		.unit_rsp_write     (mc_unit_rsp_write),
		.unit_rsp_tag       (mc_unit_rsp_tag),
		.unit_rsp_rdata     (mc_unit_rsp_rdata),
		.unit_rsp_error     (mc_unit_rsp_error),
		.unit_rsp_nocache   (mc_unit_rsp_nocache),
		.axi_req_valid      (axi_req_valid),
		.axi_req_ready      (axi_req_ready),
		.axi_req_id         (axi_req_id),
		.axi_req_write      (axi_req_write),
		.axi_req_addr       (axi_req_addr),
		.axi_req_wstrb      (axi_req_wstrb),
		.axi_req_wdata      (axi_req_wdata),
		.axi_req_client_id  (axi_req_client_id),
		.axi_req_tag        (axi_req_tag),
		.axi_req_nocache    (axi_req_nocache),
		.axi_rsp_valid      (axi_rsp_valid),
		.axi_rsp_ready      (axi_rsp_ready),
		.axi_rsp_id         (axi_rsp_id),
		.axi_rsp_write      (axi_rsp_write),
		.axi_rsp_rdata      (axi_rsp_rdata),
		.axi_rsp_error      (axi_rsp_error),
		.axi_rsp_client_id  (axi_rsp_client_id),
		.axi_rsp_tag        (axi_rsp_tag),
		.axi_rsp_nocache    (axi_rsp_nocache),
		.mc_idle_valid      (mc_idle_vld),
		.mc_idle_ready      (mc_idle_rdy),
		.mc_idle            (mc_idle_dat)
	);

	assign dc_amb_rsp_rdy = 1'b1;
	assign cp_amb_rsp_rdy = 1'b1;

	atg_dc #(
		.LINE_BYTES       (LINE_BYTES),
		.LINE_SHIFT       (LINE_SHIFT),
		.PA_BITS          (PA_BITS),
		.OUTSTANDING_LOG2 (OUTSTANDING_LOG2)
	) u_dc (
		.clk             (clk),
		.rst_n           (rst_n),
		.cfg_valid       (dc_cfg_valid),
		.cfg_ready       (dc_cfg_ready),
		.cfg_enable      (dc_cfg_enable),
		.cfg_fb_base     (dc_cfg_fb_base),
		.cfg_pitch_bytes (dc_cfg_pitch_bytes),
		.px_valid        (dc_px_valid),
		.px_ready        (dc_px_ready),
		.px_rgb          (dc_px_rgb),
		.px_de           (dc_px_de),
		.px_hs           (dc_px_hs),
		.px_vs           (dc_px_vs),
		.px_tmds         (dc_px_tmds),
		.dc_urgent       (dc_urgent),
		.dc_panic        (dc_panic),
		.amb_req_valid   (dc_amb_req_vld),
		.amb_req_ready   (dc_amb_req_rdy),
		.amb_req_write   (dc_amb_req_write),
		.amb_req_line    (dc_amb_req_line),
		.amb_req_be      (dc_amb_req_be),
		.amb_req_wdata   (dc_amb_req_wdata),
		.amb_req_tag     (dc_amb_req_tag),
		.amb_req_nocache (dc_amb_req_nocache),
		.amb_rsp_valid   (dc_amb_rsp_vld),
		.amb_rsp_write   (dc_amb_rsp_write),
		.amb_rsp_tag     (dc_amb_rsp_tag),
		.amb_rsp_rdata   (dc_amb_rsp_rdata),
		.amb_rsp_error   (dc_amb_rsp_error),
		.amb_rsp_nocache (dc_amb_rsp_nocache)
	);

	wire unused_ok = &{
		1'b0,
		mc_ctrl_dat[1:0],
		unused_vf_abort_rdy,
		unused_vf_busy_dat,
		unused_vf_busy_vld,
		unused_rx_abort_rdy,
		unused_rx_busy_dat,
		unused_rx_busy_vld,
		unused_su_abort_rdy,
		unused_su_fault_dat,
		unused_su_fault_vld,
		unused_tu_abort_rdy,
		unused_tu_desc_rdy,
		unused_rop_abort_rdy,
		unused_rop_cfg_rdy,
		unused_rop_occ_dat,
		unused_rop_occ_vld,
		unused_blt_abort_rdy,
		unused_blt_status_vld,
		unused_blt_status_busy,
		unused_blt_status_done,
		unused_blt_status_error
	};

endmodule

`default_nettype wire
