/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_core: Command Processor core (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *
 * Interface Contract: Class E (valid/ready on all channels, 1-deep skid buffers).
 *
 * Boundary Struct Bit-Maps (MSB-first):
 *   _reg_req_r    [49:0]  RegReq    : {write[49], addr[48:32], wdata[31:0]}
 *   _reg_rdata_s  [31:0]  u32       : {rdata[31:0]}
 *   _pkt_r        [31:0]  u32       : {pkt[31:0]}
 *   _mem_ready_r  [0:0]   bool      : {mem_ready[0]}
 *   _mc_idle_r    [0:0]   bool      : {mc_idle[0]}
 *   _mc_quiesce_s [0:0]   bool      : {mc_quiesce[0]}
 *   _amb_req_s    [619:0] AmbReq    : {write[619], line[618:585], be[584:521], wdata[520:9],
 *                                      tag[8:1], nocache[0]}
 *   _amb_rsp_r    [522:0] AmbRsp    : {write[522], tag[521:514], rdata[513:2], error[1],
 *                                      nocache[0]}
 *   _st_pipe_s    [51:0]  StatePipe : {we[51], idx[50:41], wdata[40:9], ctrl[8:1],
 *                                      core_rst_n[0]}
 *   _vf_kick_s    [164:0] DrawKick  : {index_count[164:133], instance_count[132:101],
 *                                      first_index[100:69], vertex_offset[68:37],
 *                                      first_instance[36:5], indexed[4], topology[3:0]}
 *   _su_kick_s    [253:0] CsKick    : {base_x[253:222], base_y[221:190], base_z[189:158],
 *                                      count_x[157:126], count_y[125:94], count_z[93:62],
 *                                      wg_size_x[61:52], wg_size_y[51:42], wg_size_z[41:32],
 *                                      pc[31:0]}
 *   _blt_kick_s   [266:0] BltKick   : {op[266:264], dst_addr[263:232], src_addr[231:200],
 *                                      dst_pitch[199:184], src_pitch[183:168], width[167:152],
 *                                      height[151:136], color[135:8], fmt[7:0]}
 *   _cpu_cmd_s    [73:0]  CpuWinCmd : {pkt_valid[73], pkt_word[72:41], dma_addr[40:1],
 *                                      dma_go[0]}
 *   _irq_s        [0:0]   bool      : {irq[0]}
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [49:0]  _reg_req_r,
	input  wire         _reg_req_r_vld,
	output wire         _reg_req_r_rdy,
	output wire [31:0]  _reg_rdata_s,
	output wire         _reg_rdata_s_vld,
	input  wire         _reg_rdata_s_rdy,
	input  wire [31:0]  _pkt_r,
	input  wire         _pkt_r_vld,
	output wire         _pkt_r_rdy,
	input  wire         _mem_ready_r,
	input  wire         _mem_ready_r_vld,
	output wire         _mem_ready_r_rdy,
	input  wire         _mc_idle_r,
	input  wire         _mc_idle_r_vld,
	output wire         _mc_idle_r_rdy,
	output wire         _mc_quiesce_s,
	output wire         _mc_quiesce_s_vld,
	input  wire         _mc_quiesce_s_rdy,
	output wire [619:0] _amb_req_s,
	output wire         _amb_req_s_vld,
	input  wire         _amb_req_s_rdy,
	input  wire [522:0] _amb_rsp_r,
	input  wire         _amb_rsp_r_vld,
	output wire         _amb_rsp_r_rdy,
	output wire [51:0]  _st_pipe_s,
	output wire         _st_pipe_s_vld,
	input  wire         _st_pipe_s_rdy,
	output wire [164:0] _vf_kick_s,
	output wire         _vf_kick_s_vld,
	input  wire         _vf_kick_s_rdy,
	output wire [253:0] _su_kick_s,
	output wire         _su_kick_s_vld,
	input  wire         _su_kick_s_rdy,
	output wire [266:0] _blt_kick_s,
	output wire         _blt_kick_s_vld,
	input  wire         _blt_kick_s_rdy,
	output wire [73:0]  _cpu_cmd_s,
	output wire         _cpu_cmd_s_vld,
	input  wire         _cpu_cmd_s_rdy,
	output wire         _irq_s,
	output wire         _irq_s_vld,
	input  wire         _irq_s_rdy
);

	/* ========================================================================
	 * Localparams
	 * ======================================================================== */

	localparam [31:0] GHCI_MAGIC       = 32'h4748_4349;
	localparam [31:0] GHCI_VERSION_1_0 = 32'h0001_0000;
	localparam [31:0] BOOT_CAPS_VAL    = 32'h0000_0039;

	localparam [16:0] REG_MAGIC      = 17'h0_0000;
	localparam [16:0] REG_VERSION    = 17'h0_0004;
	localparam [16:0] REG_BOOT_CAPS  = 17'h0_0008;
	localparam [16:0] REG_STATUS     = 17'h0_0010;
	localparam [16:0] REG_CTRL       = 17'h0_0014;
	localparam [16:0] REG_FAULT_INFO = 17'h0_0018;
	localparam [16:0] REG_IRQ_STATUS = 17'h0_0038;
	localparam [16:0] REG_IRQ_ENABLE = 17'h0_003C;

	localparam [2:0] CP_IDLE         = 3'd0;
	localparam [2:0] CP_RUNNING      = 3'd1;
	localparam [2:0] CP_HALTED       = 3'd2;
	localparam [2:0] CP_FAULTED      = 3'd3;
	localparam [2:0] CP_RESET_WAIT   = 3'd4;
	localparam [2:0] CP_RESET_REPLAY = 3'd5;

	localparam [7:0] OP_NOP         = 8'h00;
	localparam [7:0] OP_QUERY_CAPS  = 8'h15;
	localparam [7:0] OP_DRAW        = 8'h27;
	localparam [7:0] OP_DISPATCH    = 8'h30;
	localparam [7:0] OP_FENCE       = 8'h33;
	localparam [7:0] OP_FILL_BUFFER = 8'h43;

	localparam [2:0] CLS_NOP     = 3'd0;
	localparam [2:0] CLS_VF      = 3'd1;
	localparam [2:0] CLS_SU      = 3'd2;
	localparam [2:0] CLS_BLT     = 3'd3;
	localparam [2:0] CLS_FENCE   = 3'd4;
	localparam [2:0] CLS_CPU     = 3'd5;
	localparam [2:0] CLS_INVALID = 3'd7;

	localparam [31:0] FAULT_INVALID_OP = 32'd1;
	localparam [31:0] FAULT_AXI_ERROR  = 32'd5;

	localparam [619:0] FENCE_AMB_REQ = {
		1'b1, 34'd0, 64'h0000_0000_0000_00FF, 512'd1, 8'd0, 1'b1
	};
	localparam [164:0] VF_KICK_CONST = {
		32'd3, 32'd1, 32'd0, 32'd0, 32'd0, 1'b0, 4'd3
	};
	localparam [253:0] SU_KICK_CONST = {
		32'd0, 32'd0, 32'd0, 32'd1, 32'd1, 32'd1, 10'd1, 10'd1, 10'd1, 32'd0
	};
	localparam [266:0] BLT_KICK_CONST = {
		3'd0, 32'd0, 32'd0, 16'd0, 16'd0, 16'd1, 16'd1, 128'd0, 8'd0
	};

	/* ========================================================================
	 * Pipeline & Skid Buffer Registers
	 * ======================================================================== */

	reg         p0_arsp_v_q;
	reg         p0_arsp_error_q;
	reg         p0_rreq_v_q;
	reg         p0_rreq_write_q;
	reg  [31:0] p0_rreq_wdata_q;
	reg         p0_is_ctrl_q;
	reg         p0_is_fault_info_q;
	reg         p0_is_irq_status_q;
	reg         p0_is_irq_enable_q;
	reg         p0_is_status_q;
	reg         p0_is_boot_caps_q;
	reg         p0_is_version_q;
	reg         p0_is_magic_q;
	reg         p0_ctrl_wr_q;
	reg         p0_req_reset_q;
	reg         p0_req_halt_q;
	reg         p0_mc_idle_q;
	reg         p0_mem_ready_q;
	reg         p1_inputs_vld_q;

	reg         reg_req_not_latched_q;
	reg         mem_ready_not_latched_q;
	reg         mc_idle_not_latched_q;
	reg         amb_rsp_not_latched_q;
	reg         pkt_not_latched_q;

	reg  [49:0] reg_req_dat_q;
	reg         reg_req_vld_q;
	reg  [49:0] reg_req_skid_dat_q;
	reg         reg_req_skid_vld_q;

	reg         mem_ready_dat_q;
	reg         mem_ready_vld_q;
	reg         mem_ready_skid_dat_q;
	reg         mem_ready_skid_vld_q;

	reg         mc_idle_dat_q;
	reg         mc_idle_vld_q;
	reg         mc_idle_skid_dat_q;
	reg         mc_idle_skid_vld_q;

	reg [522:0] amb_rsp_dat_q;
	reg         amb_rsp_vld_q;
	reg [522:0] amb_rsp_skid_dat_q;
	reg         amb_rsp_skid_vld_q;

	reg  [31:0] pkt_dat_q;
	reg         pkt_vld_q;
	reg  [31:0] pkt_skid_dat_q;
	reg         pkt_skid_vld_q;

	reg  [31:0] reg_rdata_dat_q;
	reg         reg_rdata_vld_q;
	reg  [31:0] reg_rdata_skid_dat_q;
	reg         reg_rdata_skid_vld_q;
	reg         reg_rdata_already_done_q;

	reg         mc_quiesce_dat_q;
	reg         mc_quiesce_vld_q;
	reg         mc_quiesce_skid_dat_q;
	reg         mc_quiesce_skid_vld_q;
	reg         mc_quiesce_already_done_q;

	reg [619:0] amb_req_dat_q;
	reg         amb_req_vld_q;
	reg [619:0] amb_req_skid_dat_q;
	reg         amb_req_skid_vld_q;
	reg         amb_req_already_done_q;

	reg  [51:0] st_pipe_dat_q;
	reg         st_pipe_vld_q;
	reg  [51:0] st_pipe_skid_dat_q;
	reg         st_pipe_skid_vld_q;
	reg         st_pipe_already_done_q;

	reg [164:0] vf_kick_dat_q;
	reg         vf_kick_vld_q;
	reg [164:0] vf_kick_skid_dat_q;
	reg         vf_kick_skid_vld_q;
	reg         vf_kick_already_done_q;

	reg [253:0] su_kick_dat_q;
	reg         su_kick_vld_q;
	reg [253:0] su_kick_skid_dat_q;
	reg         su_kick_skid_vld_q;
	reg         su_kick_already_done_q;

	reg [266:0] blt_kick_dat_q;
	reg         blt_kick_vld_q;
	reg [266:0] blt_kick_skid_dat_q;
	reg         blt_kick_skid_vld_q;
	reg         blt_kick_already_done_q;

	reg  [73:0] cpu_cmd_dat_q;
	reg         cpu_cmd_vld_q;
	reg  [73:0] cpu_cmd_skid_dat_q;
	reg         cpu_cmd_skid_vld_q;
	reg         cpu_cmd_already_done_q;

	reg         irq_dat_q;
	reg         irq_vld_q;
	reg         irq_skid_dat_q;
	reg         irq_skid_vld_q;
	reg         irq_already_done_q;

	/* ========================================================================
	 * Architectural State Registers
	 * ======================================================================== */

	reg   [2:0] fsm_q;
	reg  [31:0] ctrl_reg_q;
	reg  [31:0] irq_status_q;
	reg  [31:0] irq_enable_q;
	reg         prev_irq_line_q;
	reg  [31:0] fault_info_q;
	reg   [9:0] replay_idx_q;
	reg         mem_ready_q;
	reg         mc_idle_q;
	reg  [31:0] pending_pkt_q;
	reg         has_pending_pkt_q;
	reg         fence_waiting_rsp_q;

	/* ========================================================================
	 * Handshake & Skid Control Wires
	 * ======================================================================== */

	reg         send_amb_req;
	reg         send_blt_kick;
	reg         send_cpu_cmd;
	reg         send_su_kick;
	reg         send_vf_kick;
	wire        send_irq;
	wire        send_mc_quiesce;
	wire        send_reg_rdata;
	wire        send_st_pipe;

	wire reg_rdata_from_skid_rdy  = ~reg_rdata_skid_vld_q;
	wire reg_rdata_flop_rdy       = reg_rdata_from_skid_rdy | ~reg_rdata_vld_q;
	wire mc_quiesce_from_skid_rdy = ~mc_quiesce_skid_vld_q;
	wire mc_quiesce_flop_rdy      = mc_quiesce_from_skid_rdy | ~mc_quiesce_vld_q;
	wire amb_req_from_skid_rdy    = ~amb_req_skid_vld_q;
	wire amb_req_flop_rdy         = amb_req_from_skid_rdy | ~amb_req_vld_q;
	wire st_pipe_from_skid_rdy    = ~st_pipe_skid_vld_q;
	wire st_pipe_flop_rdy         = st_pipe_from_skid_rdy | ~st_pipe_vld_q;
	wire vf_kick_from_skid_rdy    = ~vf_kick_skid_vld_q;
	wire vf_kick_flop_rdy         = vf_kick_from_skid_rdy | ~vf_kick_vld_q;
	wire su_kick_from_skid_rdy    = ~su_kick_skid_vld_q;
	wire su_kick_flop_rdy         = su_kick_from_skid_rdy | ~su_kick_vld_q;
	wire blt_kick_from_skid_rdy   = ~blt_kick_skid_vld_q;
	wire blt_kick_flop_rdy        = blt_kick_from_skid_rdy | ~blt_kick_vld_q;
	wire cpu_cmd_from_skid_rdy    = ~cpu_cmd_skid_vld_q;
	wire cpu_cmd_flop_rdy         = cpu_cmd_from_skid_rdy | ~cpu_cmd_vld_q;
	wire irq_from_skid_rdy        = ~irq_skid_vld_q;
	wire irq_flop_rdy             = irq_from_skid_rdy | ~irq_vld_q;

	wire active_outputs_rdy =
		(amb_req_flop_rdy    | amb_req_already_done_q    | ~send_amb_req)    &
		(blt_kick_flop_rdy   | blt_kick_already_done_q   | ~send_blt_kick)   &
		(cpu_cmd_flop_rdy    | cpu_cmd_already_done_q    | ~send_cpu_cmd)    &
		(irq_flop_rdy        | irq_already_done_q        | ~send_irq)        &
		(mc_quiesce_flop_rdy | mc_quiesce_already_done_q | ~send_mc_quiesce) &
		(reg_rdata_flop_rdy  | reg_rdata_already_done_q  | ~send_reg_rdata)  &
		(st_pipe_flop_rdy    | st_pipe_already_done_q    | ~send_st_pipe)    &
		(su_kick_flop_rdy    | su_kick_already_done_q    | ~send_su_kick)    &
		(vf_kick_flop_rdy    | vf_kick_already_done_q    | ~send_vf_kick);

	wire p1_stage_done  = p1_inputs_vld_q & active_outputs_rdy;
	wire stage0_out_rdy = ~p1_inputs_vld_q | p1_stage_done;

	/* --- Input channel: reg_req_r (Stage 0) --- */
	wire        reg_req_vld_or       = reg_req_vld_q | reg_req_skid_vld_q;
	wire [49:0] reg_req_dat_sel      = reg_req_skid_vld_q ? reg_req_skid_dat_q : reg_req_dat_q;
	wire        rreq_v               = reg_req_vld_or & reg_req_not_latched_q;
	wire [49:0] rreq_dat             = rreq_v ? reg_req_dat_sel : 50'd0;
	wire        reg_req_consumed     = stage0_out_rdy & reg_req_not_latched_q;
	wire        reg_req_from_skid    = ~reg_req_skid_vld_q;
	wire        reg_req_flop_rdy     = reg_req_from_skid | ~reg_req_vld_q;
	wire        reg_req_load_en      = _reg_req_r_vld & reg_req_flop_rdy;
	wire        reg_req_skid_dat_en  = reg_req_vld_q & reg_req_from_skid & ~reg_req_consumed;
	wire        reg_req_skid_vld_en  = reg_req_skid_dat_en |
	                                   (reg_req_skid_vld_q & reg_req_consumed);
	wire        reg_req_not_latch_en = ~reg_req_vld_or | stage0_out_rdy;

	/* --- Input channel: mem_ready_r (Stage 0) --- */
	wire        mem_ready_vld_or       = mem_ready_vld_q | mem_ready_skid_vld_q;
	wire        mem_ready_dat_sel      = mem_ready_skid_vld_q ?
	                                     mem_ready_skid_dat_q : mem_ready_dat_q;
	wire        mr_v                   = mem_ready_vld_or & mem_ready_not_latched_q;
	wire        mr_dat                 = mr_v ? mem_ready_dat_sel : 1'b0;
	wire        mem_ready_consumed     = stage0_out_rdy & mem_ready_not_latched_q;
	wire        mem_ready_from_skid    = ~mem_ready_skid_vld_q;
	wire        mem_ready_flop_rdy     = mem_ready_from_skid | ~mem_ready_vld_q;
	wire        mem_ready_load_en      = _mem_ready_r_vld & mem_ready_flop_rdy;
	wire        mem_ready_skid_dat_en  = mem_ready_vld_q & mem_ready_from_skid &
	                                     ~mem_ready_consumed;
	wire        mem_ready_skid_vld_en  = mem_ready_skid_dat_en |
	                                     (mem_ready_skid_vld_q & mem_ready_consumed);
	wire        mem_ready_not_latch_en = ~mem_ready_vld_or | stage0_out_rdy;

	/* --- Input channel: mc_idle_r (Stage 0) --- */
	wire        mc_idle_vld_or       = mc_idle_vld_q | mc_idle_skid_vld_q;
	wire        mc_idle_dat_sel      = mc_idle_skid_vld_q ? mc_idle_skid_dat_q : mc_idle_dat_q;
	wire        mi_v                 = mc_idle_vld_or & mc_idle_not_latched_q;
	wire        mi_dat               = mi_v ? mc_idle_dat_sel : 1'b0;
	wire        mc_idle_consumed     = stage0_out_rdy & mc_idle_not_latched_q;
	wire        mc_idle_from_skid    = ~mc_idle_skid_vld_q;
	wire        mc_idle_flop_rdy     = mc_idle_from_skid | ~mc_idle_vld_q;
	wire        mc_idle_load_en      = _mc_idle_r_vld & mc_idle_flop_rdy;
	wire        mc_idle_skid_dat_en  = mc_idle_vld_q & mc_idle_from_skid & ~mc_idle_consumed;
	wire        mc_idle_skid_vld_en  = mc_idle_skid_dat_en |
	                                   (mc_idle_skid_vld_q & mc_idle_consumed);
	wire        mc_idle_not_latch_en = ~mc_idle_vld_or | stage0_out_rdy;

	/* --- Input channel: amb_rsp_r (Stage 0) --- */
	wire         amb_rsp_vld_or       = amb_rsp_vld_q | amb_rsp_skid_vld_q;
	wire [522:0] amb_rsp_dat_sel      = amb_rsp_skid_vld_q ? amb_rsp_skid_dat_q : amb_rsp_dat_q;
	wire         arsp_v               = amb_rsp_vld_or & amb_rsp_not_latched_q;
	wire [522:0] arsp_dat             = arsp_v ? amb_rsp_dat_sel : 523'd0;
	wire         amb_rsp_consumed     = stage0_out_rdy & amb_rsp_not_latched_q;
	wire         amb_rsp_from_skid    = ~amb_rsp_skid_vld_q;
	wire         amb_rsp_flop_rdy     = amb_rsp_from_skid | ~amb_rsp_vld_q;
	wire         amb_rsp_load_en      = _amb_rsp_r_vld & amb_rsp_flop_rdy;
	wire         amb_rsp_skid_dat_en  = amb_rsp_vld_q & amb_rsp_from_skid & ~amb_rsp_consumed;
	wire         amb_rsp_skid_vld_en  = amb_rsp_skid_dat_en |
	                                    (amb_rsp_skid_vld_q & amb_rsp_consumed);
	wire         amb_rsp_not_latch_en = ~amb_rsp_vld_or | stage0_out_rdy;

	/* --- Input channel: pkt_r (Stage 1, conditional) --- */
	wire        can_fetch_pkt    = ~p0_req_reset_q & (fsm_q == CP_RUNNING) &
	                               ~has_pending_pkt_q & ~fence_waiting_rsp_q;
	wire        pkt_vld_or       = pkt_vld_q | pkt_skid_vld_q;
	wire [31:0] pkt_dat_sel      = pkt_skid_vld_q ? pkt_skid_dat_q : pkt_dat_q;
	wire        pkt_active       = can_fetch_pkt & pkt_not_latched_q;
	wire        fetched_v        = pkt_active & pkt_vld_or;
	wire [31:0] fetched_pkt      = fetched_v ? pkt_dat_sel : 32'd0;
	wire        pkt_consumed     = p1_stage_done & pkt_active;
	wire        pkt_from_skid    = ~pkt_skid_vld_q;
	wire        pkt_flop_rdy     = pkt_from_skid | ~pkt_vld_q;
	wire        pkt_load_en      = _pkt_r_vld & pkt_flop_rdy;
	wire        pkt_skid_dat_en  = pkt_vld_q & pkt_from_skid & ~pkt_consumed;
	wire        pkt_skid_vld_en  = pkt_skid_dat_en | (pkt_skid_vld_q & pkt_consumed);
	wire        pkt_not_latch_en = (p1_inputs_vld_q & ~pkt_vld_or & can_fetch_pkt) |
	                               p1_stage_done;

	/* --- Output channel: reg_rdata_s --- */
	wire reg_rdata_vld_buf         = p1_inputs_vld_q & send_reg_rdata & ~reg_rdata_already_done_q;
	wire reg_rdata_load_en         = reg_rdata_vld_buf & reg_rdata_flop_rdy;
	wire reg_rdata_skid_dat_en     = reg_rdata_vld_q & reg_rdata_from_skid_rdy &
	                                 ~_reg_rdata_s_rdy;
	wire reg_rdata_skid_vld_en     = reg_rdata_skid_dat_en |
	                                 (reg_rdata_skid_vld_q & _reg_rdata_s_rdy);
	wire reg_rdata_done_this_cycle = send_reg_rdata & p1_stage_done;
	wire reg_rdata_already_done_en = reg_rdata_load_en | reg_rdata_done_this_cycle;
	wire reg_rdata_already_done_d  = reg_rdata_load_en & ~reg_rdata_done_this_cycle;

	/* --- Output channel: mc_quiesce_s --- */
	wire mc_quiesce_vld_buf         = p1_inputs_vld_q & send_mc_quiesce &
	                                  ~mc_quiesce_already_done_q;
	wire mc_quiesce_load_en         = mc_quiesce_vld_buf & mc_quiesce_flop_rdy;
	wire mc_quiesce_skid_dat_en     = mc_quiesce_vld_q & mc_quiesce_from_skid_rdy &
	                                  ~_mc_quiesce_s_rdy;
	wire mc_quiesce_skid_vld_en     = mc_quiesce_skid_dat_en |
	                                  (mc_quiesce_skid_vld_q & _mc_quiesce_s_rdy);
	wire mc_quiesce_done_this_cycle = send_mc_quiesce & p1_stage_done;
	wire mc_quiesce_already_done_en = mc_quiesce_load_en | mc_quiesce_done_this_cycle;
	wire mc_quiesce_already_done_d  = mc_quiesce_load_en & ~mc_quiesce_done_this_cycle;

	/* --- Output channel: amb_req_s --- */
	wire amb_req_vld_buf         = p1_inputs_vld_q & send_amb_req & ~amb_req_already_done_q;
	wire amb_req_load_en         = amb_req_vld_buf & amb_req_flop_rdy;
	wire amb_req_skid_dat_en     = amb_req_vld_q & amb_req_from_skid_rdy & ~_amb_req_s_rdy;
	wire amb_req_skid_vld_en     = amb_req_skid_dat_en | (amb_req_skid_vld_q & _amb_req_s_rdy);
	wire amb_req_done_this_cycle = send_amb_req & p1_stage_done;
	wire amb_req_already_done_en = amb_req_load_en | amb_req_done_this_cycle;
	wire amb_req_already_done_d  = amb_req_load_en & ~amb_req_done_this_cycle;

	/* --- Output channel: st_pipe_s --- */
	wire st_pipe_vld_buf         = p1_inputs_vld_q & send_st_pipe & ~st_pipe_already_done_q;
	wire st_pipe_load_en         = st_pipe_vld_buf & st_pipe_flop_rdy;
	wire st_pipe_skid_dat_en     = st_pipe_vld_q & st_pipe_from_skid_rdy & ~_st_pipe_s_rdy;
	wire st_pipe_skid_vld_en     = st_pipe_skid_dat_en | (st_pipe_skid_vld_q & _st_pipe_s_rdy);
	wire st_pipe_done_this_cycle = send_st_pipe & p1_stage_done;
	wire st_pipe_already_done_en = st_pipe_load_en | st_pipe_done_this_cycle;
	wire st_pipe_already_done_d  = st_pipe_load_en & ~st_pipe_done_this_cycle;

	/* --- Output channel: vf_kick_s --- */
	wire vf_kick_vld_buf         = p1_inputs_vld_q & send_vf_kick & ~vf_kick_already_done_q;
	wire vf_kick_load_en         = vf_kick_vld_buf & vf_kick_flop_rdy;
	wire vf_kick_skid_dat_en     = vf_kick_vld_q & vf_kick_from_skid_rdy & ~_vf_kick_s_rdy;
	wire vf_kick_skid_vld_en     = vf_kick_skid_dat_en | (vf_kick_skid_vld_q & _vf_kick_s_rdy);
	wire vf_kick_done_this_cycle = send_vf_kick & p1_stage_done;
	wire vf_kick_already_done_en = vf_kick_load_en | vf_kick_done_this_cycle;
	wire vf_kick_already_done_d  = vf_kick_load_en & ~vf_kick_done_this_cycle;

	/* --- Output channel: su_kick_s --- */
	wire su_kick_vld_buf         = p1_inputs_vld_q & send_su_kick & ~su_kick_already_done_q;
	wire su_kick_load_en         = su_kick_vld_buf & su_kick_flop_rdy;
	wire su_kick_skid_dat_en     = su_kick_vld_q & su_kick_from_skid_rdy & ~_su_kick_s_rdy;
	wire su_kick_skid_vld_en     = su_kick_skid_dat_en | (su_kick_skid_vld_q & _su_kick_s_rdy);
	wire su_kick_done_this_cycle = send_su_kick & p1_stage_done;
	wire su_kick_already_done_en = su_kick_load_en | su_kick_done_this_cycle;
	wire su_kick_already_done_d  = su_kick_load_en & ~su_kick_done_this_cycle;

	/* --- Output channel: blt_kick_s --- */
	wire blt_kick_vld_buf         = p1_inputs_vld_q & send_blt_kick & ~blt_kick_already_done_q;
	wire blt_kick_load_en         = blt_kick_vld_buf & blt_kick_flop_rdy;
	wire blt_kick_skid_dat_en     = blt_kick_vld_q & blt_kick_from_skid_rdy & ~_blt_kick_s_rdy;
	wire blt_kick_skid_vld_en     = blt_kick_skid_dat_en |
	                                (blt_kick_skid_vld_q & _blt_kick_s_rdy);
	wire blt_kick_done_this_cycle = send_blt_kick & p1_stage_done;
	wire blt_kick_already_done_en = blt_kick_load_en | blt_kick_done_this_cycle;
	wire blt_kick_already_done_d  = blt_kick_load_en & ~blt_kick_done_this_cycle;

	/* --- Output channel: cpu_cmd_s --- */
	wire cpu_cmd_vld_buf         = p1_inputs_vld_q & send_cpu_cmd & ~cpu_cmd_already_done_q;
	wire cpu_cmd_load_en         = cpu_cmd_vld_buf & cpu_cmd_flop_rdy;
	wire cpu_cmd_skid_dat_en     = cpu_cmd_vld_q & cpu_cmd_from_skid_rdy & ~_cpu_cmd_s_rdy;
	wire cpu_cmd_skid_vld_en     = cpu_cmd_skid_dat_en | (cpu_cmd_skid_vld_q & _cpu_cmd_s_rdy);
	wire cpu_cmd_done_this_cycle = send_cpu_cmd & p1_stage_done;
	wire cpu_cmd_already_done_en = cpu_cmd_load_en | cpu_cmd_done_this_cycle;
	wire cpu_cmd_already_done_d  = cpu_cmd_load_en & ~cpu_cmd_done_this_cycle;

	/* --- Output channel: irq_s --- */
	wire irq_vld_buf         = p1_inputs_vld_q & send_irq & ~irq_already_done_q;
	wire irq_load_en         = irq_vld_buf & irq_flop_rdy;
	wire irq_skid_dat_en     = irq_vld_q & irq_from_skid_rdy & ~_irq_s_rdy;
	wire irq_skid_vld_en     = irq_skid_dat_en | (irq_skid_vld_q & _irq_s_rdy);
	wire irq_done_this_cycle = send_irq & p1_stage_done;
	wire irq_already_done_en = irq_load_en | irq_done_this_cycle;
	wire irq_already_done_d  = irq_load_en & ~irq_done_this_cycle;

	/* ========================================================================
	 * Stage 0: Boundary Unpack & HCR Address Decode
	 * ======================================================================== */

	wire        rreq_write = rreq_dat[49];
	wire [16:0] rreq_addr  = rreq_dat[48:32];
	wire [31:0] rreq_wdata = rreq_dat[31:0];
	wire        arsp_error = arsp_dat[1];

	wire is_magic      = (rreq_addr == REG_MAGIC);
	wire is_version    = (rreq_addr == REG_VERSION);
	wire is_boot_caps  = (rreq_addr == REG_BOOT_CAPS);
	wire is_status     = (rreq_addr == REG_STATUS);
	wire is_ctrl       = (rreq_addr == REG_CTRL);
	wire is_fault_info = (rreq_addr == REG_FAULT_INFO);
	wire is_irq_status = (rreq_addr == REG_IRQ_STATUS);
	wire is_irq_enable = (rreq_addr == REG_IRQ_ENABLE);

	wire ctrl_wr   = rreq_v & rreq_write & is_ctrl;
	wire req_reset = ctrl_wr & rreq_wdata[0];
	wire req_halt  = ~req_reset & ctrl_wr & rreq_wdata[2];

	wire mem_ready_s0 = mr_v ? mr_dat : mem_ready_q;
	wire mc_idle_s0   = mi_v ? mi_dat : mc_idle_q;

	/* ========================================================================
	 * Stage 1: Datapath Arithmetic & HCR Read Mux (hw_add, arith-lint = 0)
	 * ======================================================================== */

	wire [9:0] replay_idx_inc;

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(10)) u_add_replay_idx (
		.a  (replay_idx_q),
		.b  (10'h001),
		.ci (1'b0),
		.s  (replay_idx_inc),
		.co ()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	wire is_quiesce = (fsm_q == CP_HALTED) || (fsm_q == CP_FAULTED) || (fsm_q == CP_RESET_WAIT);
	wire [31:0] status_word = {
		17'd0,
		is_quiesce,
		1'b0,
		p0_mem_ready_q,
		~has_pending_pkt_q,
		2'd0,
		p0_mc_idle_q,
		5'd0,
		(fsm_q == CP_FAULTED),
		(fsm_q == CP_HALTED),
		(fsm_q == CP_RUNNING)
	};

	reg [31:0] reg_rdata_mux;
	always @(*) begin
		if (p0_is_magic_q) begin
			reg_rdata_mux = GHCI_MAGIC;
		end else if (p0_is_version_q) begin
			reg_rdata_mux = GHCI_VERSION_1_0;
		end else if (p0_is_boot_caps_q) begin
			reg_rdata_mux = BOOT_CAPS_VAL;
		end else if (p0_is_status_q) begin
			reg_rdata_mux = status_word;
		end else if (p0_is_ctrl_q) begin
			reg_rdata_mux = ctrl_reg_q;
		end else if (p0_is_fault_info_q) begin
			reg_rdata_mux = fault_info_q;
		end else if (p0_is_irq_status_q) begin
			reg_rdata_mux = irq_status_q;
		end else if (p0_is_irq_enable_q) begin
			reg_rdata_mux = irq_enable_q;
		end else begin
			reg_rdata_mux = 32'h0000_0000;
		end
	end

	assign send_reg_rdata = p0_rreq_v_q & ~p0_rreq_write_q;

	/* ========================================================================
	 * Stage 1: Lifecycle FSM & Packet Decode
	 * ======================================================================== */

	wire req_run    = ~p0_req_reset_q & ~p0_req_halt_q & p0_ctrl_wr_q &  p0_rreq_wdata_q[1];
	wire req_unhalt = ~p0_req_reset_q & ~p0_req_halt_q & p0_ctrl_wr_q & ~p0_rreq_wdata_q[1];

	wire reset_pulse = ~p0_req_reset_q & (fsm_q == CP_RESET_WAIT) & p0_mc_idle_q;
	wire replay_step = ~p0_req_reset_q & (fsm_q == CP_RESET_REPLAY);
	wire replay_done = replay_step & (replay_idx_q >= 10'd767);

	assign send_mc_quiesce = p0_req_reset_q | reset_pulse;
	assign send_st_pipe    = reset_pulse | replay_step;

	wire [51:0] st_pipe_payload = {
		replay_step,
		replay_idx_q,
		32'h0000_0000,
		OP_NOP,
		~reset_pulse
	};

	wire [73:0] cpu_cmd_payload = {
		1'b1,
		pending_pkt_q,
		40'h00_0000_0000,
		1'b0
	};

	wire fence_ack_ok    = ~p0_req_reset_q & fence_waiting_rsp_q & p0_arsp_v_q & ~p0_arsp_error_q;
	wire fence_ack_err   = ~p0_req_reset_q & fence_waiting_rsp_q & p0_arsp_v_q &  p0_arsp_error_q;
	wire next_fence_wait = fence_waiting_rsp_q & ~(p0_arsp_v_q | p0_req_reset_q);

	wire can_exec = has_pending_pkt_q & (fsm_q == CP_RUNNING) &
	                ~p0_req_reset_q & ~p0_req_halt_q & ~req_unhalt;

	reg [2:0] pkt_cls;
	always @(*) begin
		case (pending_pkt_q[7:0])
			OP_NOP:         pkt_cls = CLS_NOP;
			OP_DRAW:        pkt_cls = CLS_VF;
			OP_DISPATCH:    pkt_cls = CLS_SU;
			OP_FILL_BUFFER: pkt_cls = CLS_BLT;
			OP_FENCE:       pkt_cls = CLS_FENCE;
			OP_QUERY_CAPS:  pkt_cls = CLS_CPU;
			default:        pkt_cls = CLS_INVALID;
		endcase
	end

	reg  [2:0] base_fsm_d;
	reg  [9:0] replay_idx_d;
	always @(*) begin
		base_fsm_d   = fsm_q;
		replay_idx_d = 10'd0;
		case (fsm_q)
			CP_IDLE: begin
				if (req_run) begin
					base_fsm_d = CP_RUNNING;
				end
			end
			CP_RUNNING: begin
				if (p0_req_halt_q) begin
					base_fsm_d = CP_HALTED;
				end else if (req_unhalt) begin
					base_fsm_d = CP_IDLE;
				end
			end
			CP_HALTED: begin
				if (req_run) begin
					base_fsm_d = CP_RUNNING;
				end else if (req_unhalt) begin
					base_fsm_d = CP_IDLE;
				end
			end
			CP_RESET_WAIT: begin
				if (reset_pulse) begin
					base_fsm_d = CP_RESET_REPLAY;
				end
			end
			CP_RESET_REPLAY: begin
				if (replay_done) begin
					base_fsm_d = CP_IDLE;
				end else if (replay_step) begin
					base_fsm_d   = CP_RESET_REPLAY;
					replay_idx_d = replay_idx_inc;
				end
			end
			default: begin
				base_fsm_d = fsm_q;
			end
		endcase
	end

	reg  [2:0] fsm_d;
	reg [31:0] pkt_irq;
	reg [31:0] pkt_fault;
	reg        fence_waiting_rsp_d;

	always @(*) begin
		fsm_d               = base_fsm_d;
		pkt_irq             = 32'd0;
		pkt_fault           = 32'd0;
		fence_waiting_rsp_d = next_fence_wait;
		send_amb_req        = 1'b0;
		send_blt_kick       = 1'b0;
		send_cpu_cmd        = 1'b0;
		send_su_kick        = 1'b0;
		send_vf_kick        = 1'b0;

		if (p0_req_reset_q) begin
			fsm_d               = CP_RESET_WAIT;
			fence_waiting_rsp_d = 1'b0;
		end else if (fence_ack_err) begin
			fsm_d               = CP_FAULTED;
			pkt_irq             = 32'd2;
			pkt_fault           = FAULT_AXI_ERROR;
			fence_waiting_rsp_d = 1'b0;
		end else if (fence_ack_ok) begin
			pkt_irq             = 32'd1;
			fence_waiting_rsp_d = 1'b0;
		end else if (can_exec) begin
			case (pkt_cls)
				CLS_NOP: begin
					fence_waiting_rsp_d = next_fence_wait;
				end
				CLS_VF: begin
					send_vf_kick = 1'b1;
				end
				CLS_SU: begin
					send_su_kick = 1'b1;
				end
				CLS_BLT: begin
					send_blt_kick = 1'b1;
				end
				CLS_FENCE: begin
					send_amb_req        = 1'b1;
					fence_waiting_rsp_d = 1'b1;
				end
				CLS_CPU: begin
					send_cpu_cmd = 1'b1;
				end
				default: begin
					fsm_d               = CP_FAULTED;
					pkt_irq             = 32'd2;
					pkt_fault           = FAULT_INVALID_OP;
					fence_waiting_rsp_d = 1'b0;
				end
			endcase
		end
	end

	/* ========================================================================
	 * Stage 1: Control, Fault, IRQ & Pending Packet Next-State Logic
	 * ======================================================================== */

	wire in_reset = (fsm_d == CP_RESET_WAIT) || (fsm_d == CP_RESET_REPLAY);

	reg [31:0] ctrl_reg_d;
	always @(*) begin
		if (p0_req_reset_q || (in_reset && !replay_done)) begin
			ctrl_reg_d = 32'h0000_0001;
		end else if (replay_done) begin
			ctrl_reg_d = 32'h0000_0000;
		end else if (p0_ctrl_wr_q) begin
			ctrl_reg_d = {p0_rreq_wdata_q[31:1], 1'b0};
		end else begin
			ctrl_reg_d = ctrl_reg_q;
		end
	end

	wire [31:0] fault_after_rw1c =
		(p0_rreq_v_q & p0_rreq_write_q & p0_is_fault_info_q) ?
		(fault_info_q & ~p0_rreq_wdata_q) : fault_info_q;

	reg [31:0] fault_info_d;
	always @(*) begin
		if (p0_req_reset_q || replay_done) begin
			fault_info_d = 32'h0000_0000;
		end else if ((fault_after_rw1c == 32'd0) && (pkt_fault != 32'd0)) begin
			fault_info_d = pkt_fault;
		end else begin
			fault_info_d = fault_after_rw1c;
		end
	end

	wire [31:0] halt_irq = ((fsm_d == CP_HALTED) && (fsm_q != CP_HALTED)) ? 32'h0000_0040 : 32'd0;
	wire [31:0] irq_st_cleared =
		(p0_req_reset_q || replay_done) ? 32'd0 :
		((p0_rreq_v_q & p0_rreq_write_q & p0_is_irq_status_q) ?
		(irq_status_q & ~p0_rreq_wdata_q) : irq_status_q);
	wire [31:0] irq_status_d = irq_st_cleared | pkt_irq | halt_irq;

	wire        irq_en_wr    = p0_rreq_v_q & p0_rreq_write_q & p0_is_irq_enable_q;
	wire [31:0] irq_enable_d = irq_en_wr ? p0_rreq_wdata_q : irq_enable_q;

	wire irq_global = ctrl_reg_d[6];
	wire irq_line   = irq_global & ((irq_status_d & irq_enable_d) != 32'd0);
	assign send_irq = irq_line ^ prev_irq_line_q;

	wire        keep_pending      = has_pending_pkt_q & ~can_exec & ~p0_req_reset_q;
	wire [31:0] pending_pkt_d     = keep_pending ? pending_pkt_q :
	                                (fetched_v ? fetched_pkt : 32'd0);
	wire        has_pending_pkt_d = keep_pending | fetched_v;

	/* ========================================================================
	 * Sequential State & Skid Buffer Registers
	 * ======================================================================== */

	always @(posedge clk) begin
		if (stage0_out_rdy) begin
			p0_arsp_v_q        <= arsp_v;
			p0_arsp_error_q    <= arsp_error;
			p0_rreq_v_q        <= rreq_v;
			p0_rreq_write_q    <= rreq_write;
			p0_rreq_wdata_q    <= rreq_wdata;
			p0_is_ctrl_q       <= is_ctrl;
			p0_is_fault_info_q <= is_fault_info;
			p0_is_irq_status_q <= is_irq_status;
			p0_is_irq_enable_q <= is_irq_enable;
			p0_is_status_q     <= is_status;
			p0_is_boot_caps_q  <= is_boot_caps;
			p0_is_version_q    <= is_version;
			p0_is_magic_q      <= is_magic;
			p0_ctrl_wr_q       <= ctrl_wr;
			p0_req_reset_q     <= req_reset;
			p0_req_halt_q      <= req_halt;
			p0_mc_idle_q       <= mc_idle_s0;
			p0_mem_ready_q     <= mem_ready_s0;
		end
		if (reg_req_skid_dat_en) begin
			reg_req_skid_dat_q <= reg_req_dat_q;
		end
		if (reg_req_load_en) begin
			reg_req_dat_q <= _reg_req_r;
		end
		if (mem_ready_skid_dat_en) begin
			mem_ready_skid_dat_q <= mem_ready_dat_q;
		end
		if (mem_ready_load_en) begin
			mem_ready_dat_q <= _mem_ready_r;
		end
		if (mc_idle_skid_dat_en) begin
			mc_idle_skid_dat_q <= mc_idle_dat_q;
		end
		if (mc_idle_load_en) begin
			mc_idle_dat_q <= _mc_idle_r;
		end
		if (amb_rsp_skid_dat_en) begin
			amb_rsp_skid_dat_q <= amb_rsp_dat_q;
		end
		if (amb_rsp_load_en) begin
			amb_rsp_dat_q <= _amb_rsp_r;
		end
		if (pkt_skid_dat_en) begin
			pkt_skid_dat_q <= pkt_dat_q;
		end
		if (pkt_load_en) begin
			pkt_dat_q <= _pkt_r;
		end
		if (reg_rdata_skid_dat_en) begin
			reg_rdata_skid_dat_q <= reg_rdata_dat_q;
		end
		if (reg_rdata_load_en) begin
			reg_rdata_dat_q <= reg_rdata_mux;
		end
		if (mc_quiesce_skid_dat_en) begin
			mc_quiesce_skid_dat_q <= mc_quiesce_dat_q;
		end
		if (mc_quiesce_load_en) begin
			mc_quiesce_dat_q <= p0_req_reset_q;
		end
		if (amb_req_skid_dat_en) begin
			amb_req_skid_dat_q <= amb_req_dat_q;
		end
		if (amb_req_load_en) begin
			amb_req_dat_q <= FENCE_AMB_REQ;
		end
		if (st_pipe_skid_dat_en) begin
			st_pipe_skid_dat_q <= st_pipe_dat_q;
		end
		if (st_pipe_load_en) begin
			st_pipe_dat_q <= st_pipe_payload;
		end
		if (vf_kick_skid_dat_en) begin
			vf_kick_skid_dat_q <= vf_kick_dat_q;
		end
		if (vf_kick_load_en) begin
			vf_kick_dat_q <= VF_KICK_CONST;
		end
		if (su_kick_skid_dat_en) begin
			su_kick_skid_dat_q <= su_kick_dat_q;
		end
		if (su_kick_load_en) begin
			su_kick_dat_q <= SU_KICK_CONST;
		end
		if (blt_kick_skid_dat_en) begin
			blt_kick_skid_dat_q <= blt_kick_dat_q;
		end
		if (blt_kick_load_en) begin
			blt_kick_dat_q <= BLT_KICK_CONST;
		end
		if (cpu_cmd_skid_dat_en) begin
			cpu_cmd_skid_dat_q <= cpu_cmd_dat_q;
		end
		if (cpu_cmd_load_en) begin
			cpu_cmd_dat_q <= cpu_cmd_payload;
		end
		if (irq_skid_dat_en) begin
			irq_skid_dat_q <= irq_dat_q;
		end
		if (irq_load_en) begin
			irq_dat_q <= irq_line;
		end
	end

	always @(posedge clk) begin
		if (!rst_n) begin
			fsm_q                    <= CP_IDLE;
			ctrl_reg_q               <= 32'd0;
			irq_status_q             <= 32'd0;
			irq_enable_q             <= 32'd0;
			prev_irq_line_q          <= 1'b0;
			fault_info_q             <= 32'd0;
			replay_idx_q             <= 10'd0;
			mem_ready_q              <= 1'b1;
			mc_idle_q                <= 1'b1;
			pending_pkt_q            <= 32'd0;
			has_pending_pkt_q        <= 1'b0;
			fence_waiting_rsp_q      <= 1'b0;
			p1_inputs_vld_q          <= 1'b0;
			reg_req_not_latched_q    <= 1'b1;
			mem_ready_not_latched_q  <= 1'b1;
			mc_idle_not_latched_q    <= 1'b1;
			amb_rsp_not_latched_q    <= 1'b1;
			pkt_not_latched_q        <= 1'b1;
			reg_req_vld_q            <= 1'b0;
			reg_req_skid_vld_q       <= 1'b0;
			mem_ready_vld_q          <= 1'b0;
			mem_ready_skid_vld_q     <= 1'b0;
			mc_idle_vld_q            <= 1'b0;
			mc_idle_skid_vld_q       <= 1'b0;
			amb_rsp_vld_q            <= 1'b0;
			amb_rsp_skid_vld_q       <= 1'b0;
			pkt_vld_q                <= 1'b0;
			pkt_skid_vld_q           <= 1'b0;
			reg_rdata_vld_q          <= 1'b0;
			reg_rdata_skid_vld_q     <= 1'b0;
			reg_rdata_already_done_q <= 1'b0;
			mc_quiesce_vld_q         <= 1'b0;
			mc_quiesce_skid_vld_q    <= 1'b0;
			mc_quiesce_already_done_q <= 1'b0;
			amb_req_vld_q            <= 1'b0;
			amb_req_skid_vld_q       <= 1'b0;
			amb_req_already_done_q   <= 1'b0;
			st_pipe_vld_q            <= 1'b0;
			st_pipe_skid_vld_q       <= 1'b0;
			st_pipe_already_done_q   <= 1'b0;
			vf_kick_vld_q            <= 1'b0;
			vf_kick_skid_vld_q       <= 1'b0;
			vf_kick_already_done_q   <= 1'b0;
			su_kick_vld_q            <= 1'b0;
			su_kick_skid_vld_q       <= 1'b0;
			su_kick_already_done_q   <= 1'b0;
			blt_kick_vld_q           <= 1'b0;
			blt_kick_skid_vld_q      <= 1'b0;
			blt_kick_already_done_q  <= 1'b0;
			cpu_cmd_vld_q            <= 1'b0;
			cpu_cmd_skid_vld_q       <= 1'b0;
			cpu_cmd_already_done_q   <= 1'b0;
			irq_vld_q                <= 1'b0;
			irq_skid_vld_q           <= 1'b0;
			irq_already_done_q       <= 1'b0;
		end else begin
			if (stage0_out_rdy && mr_v) begin
				mem_ready_q <= mr_dat;
			end
			if (stage0_out_rdy && mi_v) begin
				mc_idle_q <= mi_dat;
			end
			if (p1_stage_done) begin
				fsm_q               <= fsm_d;
				ctrl_reg_q          <= ctrl_reg_d;
				irq_status_q        <= irq_status_d;
				if (irq_en_wr) begin
					irq_enable_q <= p0_rreq_wdata_q;
				end
				prev_irq_line_q     <= irq_line;
				fault_info_q        <= fault_info_d;
				replay_idx_q        <= replay_idx_d;
				pending_pkt_q       <= pending_pkt_d;
				has_pending_pkt_q   <= has_pending_pkt_d;
				fence_waiting_rsp_q <= fence_waiting_rsp_d;
			end
			if (stage0_out_rdy || p1_stage_done) begin
				p1_inputs_vld_q <= stage0_out_rdy;
			end

			if (reg_req_not_latch_en) begin
				reg_req_not_latched_q <= stage0_out_rdy;
			end
			if (mem_ready_not_latch_en) begin
				mem_ready_not_latched_q <= stage0_out_rdy;
			end
			if (mc_idle_not_latch_en) begin
				mc_idle_not_latched_q <= stage0_out_rdy;
			end
			if (amb_rsp_not_latch_en) begin
				amb_rsp_not_latched_q <= stage0_out_rdy;
			end
			if (pkt_not_latch_en) begin
				pkt_not_latched_q <= p1_stage_done;
			end

			if (reg_req_skid_vld_en) begin
				reg_req_skid_vld_q <= reg_req_from_skid;
			end
			if (reg_req_flop_rdy) begin
				reg_req_vld_q <= _reg_req_r_vld;
			end
			if (mem_ready_skid_vld_en) begin
				mem_ready_skid_vld_q <= mem_ready_from_skid;
			end
			if (mem_ready_flop_rdy) begin
				mem_ready_vld_q <= _mem_ready_r_vld;
			end
			if (mc_idle_skid_vld_en) begin
				mc_idle_skid_vld_q <= mc_idle_from_skid;
			end
			if (mc_idle_flop_rdy) begin
				mc_idle_vld_q <= _mc_idle_r_vld;
			end
			if (amb_rsp_skid_vld_en) begin
				amb_rsp_skid_vld_q <= amb_rsp_from_skid;
			end
			if (amb_rsp_flop_rdy) begin
				amb_rsp_vld_q <= _amb_rsp_r_vld;
			end
			if (pkt_skid_vld_en) begin
				pkt_skid_vld_q <= pkt_from_skid;
			end
			if (pkt_flop_rdy) begin
				pkt_vld_q <= _pkt_r_vld;
			end

			if (reg_rdata_already_done_en) begin
				reg_rdata_already_done_q <= reg_rdata_already_done_d;
			end
			if (reg_rdata_skid_vld_en) begin
				reg_rdata_skid_vld_q <= reg_rdata_from_skid_rdy;
			end
			if (reg_rdata_flop_rdy) begin
				reg_rdata_vld_q <= reg_rdata_vld_buf;
			end

			if (mc_quiesce_already_done_en) begin
				mc_quiesce_already_done_q <= mc_quiesce_already_done_d;
			end
			if (mc_quiesce_skid_vld_en) begin
				mc_quiesce_skid_vld_q <= mc_quiesce_from_skid_rdy;
			end
			if (mc_quiesce_flop_rdy) begin
				mc_quiesce_vld_q <= mc_quiesce_vld_buf;
			end

			if (amb_req_already_done_en) begin
				amb_req_already_done_q <= amb_req_already_done_d;
			end
			if (amb_req_skid_vld_en) begin
				amb_req_skid_vld_q <= amb_req_from_skid_rdy;
			end
			if (amb_req_flop_rdy) begin
				amb_req_vld_q <= amb_req_vld_buf;
			end

			if (st_pipe_already_done_en) begin
				st_pipe_already_done_q <= st_pipe_already_done_d;
			end
			if (st_pipe_skid_vld_en) begin
				st_pipe_skid_vld_q <= st_pipe_from_skid_rdy;
			end
			if (st_pipe_flop_rdy) begin
				st_pipe_vld_q <= st_pipe_vld_buf;
			end

			if (vf_kick_already_done_en) begin
				vf_kick_already_done_q <= vf_kick_already_done_d;
			end
			if (vf_kick_skid_vld_en) begin
				vf_kick_skid_vld_q <= vf_kick_from_skid_rdy;
			end
			if (vf_kick_flop_rdy) begin
				vf_kick_vld_q <= vf_kick_vld_buf;
			end

			if (su_kick_already_done_en) begin
				su_kick_already_done_q <= su_kick_already_done_d;
			end
			if (su_kick_skid_vld_en) begin
				su_kick_skid_vld_q <= su_kick_from_skid_rdy;
			end
			if (su_kick_flop_rdy) begin
				su_kick_vld_q <= su_kick_vld_buf;
			end

			if (blt_kick_already_done_en) begin
				blt_kick_already_done_q <= blt_kick_already_done_d;
			end
			if (blt_kick_skid_vld_en) begin
				blt_kick_skid_vld_q <= blt_kick_from_skid_rdy;
			end
			if (blt_kick_flop_rdy) begin
				blt_kick_vld_q <= blt_kick_vld_buf;
			end

			if (cpu_cmd_already_done_en) begin
				cpu_cmd_already_done_q <= cpu_cmd_already_done_d;
			end
			if (cpu_cmd_skid_vld_en) begin
				cpu_cmd_skid_vld_q <= cpu_cmd_from_skid_rdy;
			end
			if (cpu_cmd_flop_rdy) begin
				cpu_cmd_vld_q <= cpu_cmd_vld_buf;
			end

			if (irq_already_done_en) begin
				irq_already_done_q <= irq_already_done_d;
			end
			if (irq_skid_vld_en) begin
				irq_skid_vld_q <= irq_from_skid_rdy;
			end
			if (irq_flop_rdy) begin
				irq_vld_q <= irq_vld_buf;
			end
		end
	end

	/* ========================================================================
	 * Output Assignments
	 * ======================================================================== */

	assign _reg_req_r_rdy    = reg_req_flop_rdy;
	assign _mem_ready_r_rdy  = mem_ready_flop_rdy;
	assign _mc_idle_r_rdy    = mc_idle_flop_rdy;
	assign _amb_rsp_r_rdy    = amb_rsp_flop_rdy;
	assign _pkt_r_rdy        = pkt_flop_rdy;

	assign _reg_rdata_s      = reg_rdata_skid_vld_q ? reg_rdata_skid_dat_q : reg_rdata_dat_q;
	assign _reg_rdata_s_vld  = reg_rdata_vld_q | reg_rdata_skid_vld_q;

	assign _mc_quiesce_s     = mc_quiesce_skid_vld_q ? mc_quiesce_skid_dat_q : mc_quiesce_dat_q;
	assign _mc_quiesce_s_vld = mc_quiesce_vld_q | mc_quiesce_skid_vld_q;

	assign _amb_req_s        = amb_req_skid_vld_q ? amb_req_skid_dat_q : amb_req_dat_q;
	assign _amb_req_s_vld    = amb_req_vld_q | amb_req_skid_vld_q;

	assign _st_pipe_s        = st_pipe_skid_vld_q ? st_pipe_skid_dat_q : st_pipe_dat_q;
	assign _st_pipe_s_vld    = st_pipe_vld_q | st_pipe_skid_vld_q;

	assign _vf_kick_s        = vf_kick_skid_vld_q ? vf_kick_skid_dat_q : vf_kick_dat_q;
	assign _vf_kick_s_vld    = vf_kick_vld_q | vf_kick_skid_vld_q;

	assign _su_kick_s        = su_kick_skid_vld_q ? su_kick_skid_dat_q : su_kick_dat_q;
	assign _su_kick_s_vld    = su_kick_vld_q | su_kick_skid_vld_q;

	assign _blt_kick_s       = blt_kick_skid_vld_q ? blt_kick_skid_dat_q : blt_kick_dat_q;
	assign _blt_kick_s_vld   = blt_kick_vld_q | blt_kick_skid_vld_q;

	assign _cpu_cmd_s        = cpu_cmd_skid_vld_q ? cpu_cmd_skid_dat_q : cpu_cmd_dat_q;
	assign _cpu_cmd_s_vld    = cpu_cmd_vld_q | cpu_cmd_skid_vld_q;

	assign _irq_s            = irq_skid_vld_q ? irq_skid_dat_q : irq_dat_q;
	assign _irq_s_vld        = irq_vld_q | irq_skid_vld_q;

	wire unused_ok = &{1'b0, arsp_dat[522:2], arsp_dat[0]};

endmodule

`default_nettype wire
