/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_top_router: Top-level control, pt_done gating, and BLT ring router
 *                 (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *
 * Interface Contract: Class E (valid/ready on all channels, 1-deep skid buffers).
 *
 * Boundary Struct Bit-Maps (MSB-first):
 *   _st_pipe_r/_st_*_s [51:0]  StatePipe : {we[51], idx[50:41], wdata[40:9], ctrl[8:1],
 *                                           core_rst_n[0]}
 *   _mc_quiesce_r      [0:0]   bool      : {quiesce[0]}
 *   _pt_done_r         [7:0]   u8        : {pt_done[7:0]}
 *   _vf_prim_r/_rx_prim_s [26:0] PrimCmd : {vtx0[26:19], vtx1[18:11], vtx2[10:3], kind[2:1],
 *                                           last[0]}
 *   _blt_req_r         [619:0] AmbReq    : {write[619], line[618:585], be[584:521],
 *                                           wdata[520:9], tag[8:1], nocache[0]}
 *   _unit_rsp_r        [526:0] RingRsp   : {client_id[526:523], write[522], tag[521:514],
 *                                           rdata[513:2], error[1], nocache[0]}
 *   _blt_rsp_s         [522:0] AmbRsp    : {write[522], tag[521:514], rdata[513:2],
 *                                           error[1], nocache[0]}
 *   _cpu_rst_s         [0:0]   bool      : {core_rst_n[0]}
 *   _mc_ctrl_s         [3:0]   McCtrl    : {quiesce[3], flush[2], dc_urgent[1], dc_panic[0]}
 *   _ring_req_s        [623:0] RingReq   : {client_id[623:620], write[619], line[618:585],
 *                                           be[584:521], wdata[520:9], tag[8:1], nocache[0]}
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_top_router (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [51:0]  _st_pipe_r,
	input  wire         _st_pipe_r_vld,
	output wire         _st_pipe_r_rdy,
	input  wire         _mc_quiesce_r,
	input  wire         _mc_quiesce_r_vld,
	output wire         _mc_quiesce_r_rdy,
	input  wire [7:0]   _pt_done_r,
	input  wire         _pt_done_r_vld,
	output wire         _pt_done_r_rdy,
	input  wire [26:0]  _vf_prim_r,
	input  wire         _vf_prim_r_vld,
	output wire         _vf_prim_r_rdy,
	output wire [26:0]  _rx_prim_s,
	output wire         _rx_prim_s_vld,
	input  wire         _rx_prim_s_rdy,
	input  wire [619:0] _blt_req_r,
	input  wire         _blt_req_r_vld,
	output wire         _blt_req_r_rdy,
	input  wire [526:0] _unit_rsp_r,
	input  wire         _unit_rsp_r_vld,
	output wire         _unit_rsp_r_rdy,
	output wire [522:0] _blt_rsp_s,
	output wire         _blt_rsp_s_vld,
	input  wire         _blt_rsp_s_rdy,
	output wire         _cpu_rst_s,
	output wire         _cpu_rst_s_vld,
	input  wire         _cpu_rst_s_rdy,
	output wire [3:0]   _mc_ctrl_s,
	output wire         _mc_ctrl_s_vld,
	input  wire         _mc_ctrl_s_rdy,
	output wire [623:0] _ring_req_s,
	output wire         _ring_req_s_vld,
	input  wire         _ring_req_s_rdy,
	output wire [51:0]  _st_blt_s,
	output wire         _st_blt_s_vld,
	input  wire         _st_blt_s_rdy,
	output wire [51:0]  _st_vf_s,
	output wire         _st_vf_s_vld,
	input  wire         _st_vf_s_rdy,
	output wire [51:0]  _st_rx_s,
	output wire         _st_rx_s_vld,
	input  wire         _st_rx_s_rdy,
	output wire [51:0]  _st_su_s,
	output wire         _st_su_s_vld,
	input  wire         _st_su_s_rdy,
	output wire [51:0]  _st_tu_s,
	output wire         _st_tu_s_vld,
	input  wire         _st_tu_s_rdy,
	output wire [51:0]  _st_rop_s,
	output wire         _st_rop_s_vld,
	input  wire         _st_rop_s_rdy
);

	/* ========================================================================
	 * Localparams
	 * ======================================================================== */

	localparam [3:0] CLIENT_BLT  = 4'd1;
	localparam [1:0] PRIM_TRI    = 2'd2;

	/* ========================================================================
	 * Router State & Pipeline Registers
	 * ======================================================================== */

	reg  [7:0] pt_done_q;
	reg        has_prim_q;
	reg  [7:0] pend_vtx0_q;
	reg  [7:0] pend_vtx1_q;
	reg  [7:0] pend_vtx2_q;
	reg  [1:0] pend_kind_q;
	reg        pend_last_q;
	reg        mc_quiesce_q;

	reg        p0_is_rst_q;
	reg        p0_not_rst_q;
	reg  [7:0] p0_cur_ptd_q;
	reg        p1_inputs_vld_q;

	/* ========================================================================
	 * Input / Output Skid Buffers (Class E 1-deep)
	 * ======================================================================== */

	reg  [51:0] st_pipe_dat_q;
	reg         st_pipe_vld_q;
	reg  [51:0] st_pipe_skid_dat_q;
	reg         st_pipe_skid_vld_q;
	reg         st_pipe_not_latched_q;

	reg         mc_quiesce_dat_q;
	reg         mc_quiesce_vld_q;
	reg         mc_quiesce_skid_dat_q;
	reg         mc_quiesce_skid_vld_q;
	reg         mc_quiesce_not_latched_q;

	reg  [7:0]  pt_done_dat_q;
	reg         pt_done_vld_q;
	reg  [7:0]  pt_done_skid_dat_q;
	reg         pt_done_skid_vld_q;
	reg         pt_done_not_latched_q;

	reg  [26:0] vf_prim_dat_q;
	reg         vf_prim_vld_q;
	reg  [26:0] vf_prim_skid_dat_q;
	reg         vf_prim_skid_vld_q;
	reg         vf_prim_not_latched_q;

	reg [619:0] blt_req_dat_q;
	reg         blt_req_vld_q;
	reg [619:0] blt_req_skid_dat_q;
	reg         blt_req_skid_vld_q;
	reg         blt_req_not_latched_q;

	reg [526:0] unit_rsp_dat_q;
	reg         unit_rsp_vld_q;
	reg [526:0] unit_rsp_skid_dat_q;
	reg         unit_rsp_skid_vld_q;
	reg         unit_rsp_not_latched_q;

	reg  [26:0] rx_prim_dat_q;
	reg         rx_prim_vld_q;
	reg  [26:0] rx_prim_skid_dat_q;
	reg         rx_prim_skid_vld_q;
	reg         rx_prim_already_done_q;

	reg [522:0] blt_rsp_dat_q;
	reg         blt_rsp_vld_q;
	reg [522:0] blt_rsp_skid_dat_q;
	reg         blt_rsp_skid_vld_q;
	reg         blt_rsp_already_done_q;

	reg         cpu_rst_dat_q;
	reg         cpu_rst_vld_q;
	reg         cpu_rst_skid_dat_q;
	reg         cpu_rst_skid_vld_q;
	reg         cpu_rst_already_done_q;

	reg  [3:0]  mc_ctrl_dat_q;
	reg         mc_ctrl_vld_q;
	reg  [3:0]  mc_ctrl_skid_dat_q;
	reg         mc_ctrl_skid_vld_q;
	reg         mc_ctrl_already_done_q;

	reg [623:0] ring_req_dat_q;
	reg         ring_req_vld_q;
	reg [623:0] ring_req_skid_dat_q;
	reg         ring_req_skid_vld_q;
	reg         ring_req_already_done_q;

	reg  [51:0] st_blt_dat_q;
	reg         st_blt_vld_q;
	reg  [51:0] st_blt_skid_dat_q;
	reg         st_blt_skid_vld_q;
	reg         st_blt_already_done_q;

	reg  [51:0] st_vf_dat_q;
	reg         st_vf_vld_q;
	reg  [51:0] st_vf_skid_dat_q;
	reg         st_vf_skid_vld_q;
	reg         st_vf_already_done_q;

	reg  [51:0] st_rx_dat_q;
	reg         st_rx_vld_q;
	reg  [51:0] st_rx_skid_dat_q;
	reg         st_rx_skid_vld_q;
	reg         st_rx_already_done_q;

	reg  [51:0] st_su_dat_q;
	reg         st_su_vld_q;
	reg  [51:0] st_su_skid_dat_q;
	reg         st_su_skid_vld_q;
	reg         st_su_already_done_q;

	reg  [51:0] st_tu_dat_q;
	reg         st_tu_vld_q;
	reg  [51:0] st_tu_skid_dat_q;
	reg         st_tu_skid_vld_q;
	reg         st_tu_already_done_q;

	reg  [51:0] st_rop_dat_q;
	reg         st_rop_vld_q;
	reg  [51:0] st_rop_skid_dat_q;
	reg         st_rop_skid_vld_q;
	reg         st_rop_already_done_q;

	/* ========================================================================
	 * Stage 0: StatePipe, MC Quiesce, and PT Done Capture
	 * ======================================================================== */

	wire        st_pipe_vld_or    = st_pipe_vld_q | st_pipe_skid_vld_q;
	wire [51:0] st_pipe_select    = st_pipe_skid_vld_q ? st_pipe_skid_dat_q : st_pipe_dat_q;
	wire        stp_v             = st_pipe_vld_or & st_pipe_not_latched_q;
	wire [51:0] stp               = stp_v ? st_pipe_select : 52'd0;
	wire        stp_core_rst_n    = stp[0];
	wire        is_rst            = stp_v & ~stp_core_rst_n;
	wire        not_rst           = ~is_rst;

	wire        mc_quiesce_vld_or = mc_quiesce_vld_q | mc_quiesce_skid_vld_q;
	wire        mc_quiesce_select = mc_quiesce_skid_vld_q
	                              ? mc_quiesce_skid_dat_q : mc_quiesce_dat_q;
	wire        q_v               = mc_quiesce_vld_or & mc_quiesce_not_latched_q;
	wire        cur_q             = q_v ? mc_quiesce_select : mc_quiesce_q;
	wire        send_mc_ctrl      = q_v | is_rst;
	wire [3:0]  mc_ctrl_payload   = {cur_q, is_rst, 1'b0, 1'b0};

	wire        pt_done_vld_or    = pt_done_vld_q | pt_done_skid_vld_q;
	wire [7:0]  pt_done_select    = pt_done_skid_vld_q ? pt_done_skid_dat_q : pt_done_dat_q;
	wire        ptd_v             = pt_done_vld_or & pt_done_not_latched_q;
	wire [7:0]  cur_ptd           = ptd_v ? pt_done_select : pt_done_q;
	wire        pt_done_upd_en    = not_rst & ptd_v;

	reg  [7:0]  pt_done_next;
	always @(*) begin
		case ({is_rst, pt_done_upd_en})
			2'b10:   pt_done_next = 8'h00;
			2'b01:   pt_done_next = pt_done_select;
			default: pt_done_next = pt_done_q;
		endcase
	end

	/* ========================================================================
	 * Stage 1: VF->RX PrimCmd Gating and BLT Ring Bridging
	 * ======================================================================== */

	wire        vf_prim_take_en   = ~has_prim_q & vf_prim_not_latched_q;
	wire        vf_prim_vld_or    = vf_prim_vld_q | vf_prim_skid_vld_q;
	wire        vf_prim_v         = vf_prim_take_en & vf_prim_vld_or;
	wire [26:0] vf_prim_select    = vf_prim_skid_vld_q ? vf_prim_skid_dat_q : vf_prim_dat_q;
	wire [26:0] vf_prim_dat       = vf_prim_v ? vf_prim_select : 27'd0;

	wire        use_pend_prim     = has_prim_q | ~vf_prim_v;
	wire [7:0]  prim_vtx0         = use_pend_prim ? pend_vtx0_q : vf_prim_dat[26:19];
	wire [7:0]  prim_vtx1         = use_pend_prim ? pend_vtx1_q : vf_prim_dat[18:11];
	wire [7:0]  prim_vtx2         = use_pend_prim ? pend_vtx2_q : vf_prim_dat[10:3];
	wire [1:0]  prim_kind         = use_pend_prim ? pend_kind_q : vf_prim_dat[2:1];
	wire        prim_last         = use_pend_prim ? pend_last_q : vf_prim_dat[0];
	wire [26:0] prim_out          = {prim_vtx0, prim_vtx1, prim_vtx2, prim_kind, prim_last};

	wire [7:0]  ptd_shrl_vtx0;
	wire [7:0]  ptd_shrl_vtx1;
	wire [7:0]  ptd_shrl_vtx2;

	hw_shift #(.W(8), .SW(3), .DIR(1)) u_ptd_shrl_vtx0 (
		.a     (p0_cur_ptd_q),
		.amt   (prim_vtx0[7:5]),
		.left  (1'b0),
		.arith (1'b0),
		.y     (ptd_shrl_vtx0)
	);

	hw_shift #(.W(8), .SW(3), .DIR(1)) u_ptd_shrl_vtx1 (
		.a     (p0_cur_ptd_q),
		.amt   (prim_vtx1[7:5]),
		.left  (1'b0),
		.arith (1'b0),
		.y     (ptd_shrl_vtx1)
	);

	hw_shift #(.W(8), .SW(3), .DIR(1)) u_ptd_shrl_vtx2 (
		.a     (p0_cur_ptd_q),
		.amt   (prim_vtx2[7:5]),
		.left  (1'b0),
		.arith (1'b0),
		.y     (ptd_shrl_vtx2)
	);

	wire        prim_held         = p0_not_rst_q & (has_prim_q | vf_prim_v);
	wire        vtx0_rdy          = ptd_shrl_vtx0[0];
	wire        vtx1_rdy          = ptd_shrl_vtx1[0] | ~(prim_kind[1] | prim_kind[0]);
	wire        vtx2_rdy          = ~((prim_kind == PRIM_TRI) & ~ptd_shrl_vtx2[0]);
	wire        can_send_prim     = prim_held & vtx0_rdy & vtx1_rdy & vtx2_rdy;

	wire        blt_req_vld_or    = blt_req_vld_q | blt_req_skid_vld_q;
	wire [619:0] blt_req_select   = blt_req_skid_vld_q ? blt_req_skid_dat_q : blt_req_dat_q;
	wire        breq_v            = blt_req_vld_or & blt_req_not_latched_q;
	wire [619:0] breq             = breq_v ? blt_req_select : 620'd0;
	wire [623:0] ring_req_payload = {CLIENT_BLT, breq};

	wire        unit_rsp_vld_or   = unit_rsp_vld_q | unit_rsp_skid_vld_q;
	wire [526:0] unit_rsp_select  = unit_rsp_skid_vld_q ? unit_rsp_skid_dat_q : unit_rsp_dat_q;
	wire        ursp_v            = unit_rsp_vld_or & unit_rsp_not_latched_q;
	wire [526:0] ursp             = ursp_v ? unit_rsp_select : 527'd0;
	wire [3:0]  ursp_client_id    = ursp[526:523];
	wire [522:0] ursp_rsp         = ursp[522:0];
	wire        send_blt_rsp      = ursp_v & (ursp_client_id == CLIENT_BLT);

	wire        pend_capture_en   = p0_not_rst_q & (~has_prim_q & vf_prim_v);

	reg  [7:0]  pend_vtx0_next;
	reg  [7:0]  pend_vtx1_next;
	reg  [7:0]  pend_vtx2_next;
	reg  [1:0]  pend_kind_next;
	always @(*) begin
		case ({p0_is_rst_q, pend_capture_en})
			2'b10: begin
				pend_vtx0_next = 8'h00;
				pend_vtx1_next = 8'h00;
				pend_vtx2_next = 8'h00;
				pend_kind_next = 2'h0;
			end
			2'b01: begin
				pend_vtx0_next = vf_prim_dat[26:19];
				pend_vtx1_next = vf_prim_dat[18:11];
				pend_vtx2_next = vf_prim_dat[10:3];
				pend_kind_next = vf_prim_dat[2:1];
			end
			default: begin
				pend_vtx0_next = 8'h00;
				pend_vtx1_next = 8'h00;
				pend_vtx2_next = 8'h00;
				pend_kind_next = 2'h0;
			end
		endcase
	end

	/* ========================================================================
	 * Skid Buffer Handshake & Pipeline Control
	 * ======================================================================== */

	wire blt_rsp_flop_rdy  = ~blt_rsp_skid_vld_q  | ~blt_rsp_vld_q;
	wire ring_req_flop_rdy = ~ring_req_skid_vld_q | ~ring_req_vld_q;
	wire rx_prim_flop_rdy  = ~rx_prim_skid_vld_q  | ~rx_prim_vld_q;

	wire cpu_rst_flop_rdy  = ~cpu_rst_skid_vld_q  | ~cpu_rst_vld_q;
	wire mc_ctrl_flop_rdy  = ~mc_ctrl_skid_vld_q  | ~mc_ctrl_vld_q;
	wire st_blt_flop_rdy   = ~st_blt_skid_vld_q   | ~st_blt_vld_q;
	wire st_rop_flop_rdy   = ~st_rop_skid_vld_q   | ~st_rop_vld_q;
	wire st_rx_flop_rdy    = ~st_rx_skid_vld_q    | ~st_rx_vld_q;
	wire st_su_flop_rdy    = ~st_su_skid_vld_q    | ~st_su_vld_q;
	wire st_tu_flop_rdy    = ~st_tu_skid_vld_q    | ~st_tu_vld_q;
	wire st_vf_flop_rdy    = ~st_vf_skid_vld_q    | ~st_vf_vld_q;

	wire active_outputs_ready_1 =
		(blt_rsp_flop_rdy  | blt_rsp_already_done_q  | ~send_blt_rsp) &
		(ring_req_flop_rdy | ring_req_already_done_q | ~breq_v)       &
		(rx_prim_flop_rdy  | rx_prim_already_done_q  | ~can_send_prim);

	wire p1_stage_done         = p1_inputs_vld_q & active_outputs_ready_1;
	wire stage_outputs_ready_0 = ~p1_inputs_vld_q | p1_stage_done;

	wire active_outputs_ready_0 =
		(cpu_rst_flop_rdy | cpu_rst_already_done_q | ~stp_v)        &
		(mc_ctrl_flop_rdy | mc_ctrl_already_done_q | ~send_mc_ctrl) &
		(st_blt_flop_rdy  | st_blt_already_done_q  | ~stp_v)        &
		(st_rop_flop_rdy  | st_rop_already_done_q  | ~stp_v)        &
		(st_rx_flop_rdy   | st_rx_already_done_q   | ~stp_v)        &
		(st_su_flop_rdy   | st_su_already_done_q   | ~stp_v)        &
		(st_tu_flop_rdy   | st_tu_already_done_q   | ~stp_v)        &
		(st_vf_flop_rdy   | st_vf_already_done_q   | ~stp_v);

	wire p0_stage_done = stage_outputs_ready_0 & active_outputs_ready_0;

	/* Input skid control */
	wire st_pipe_consume    = p0_stage_done & st_pipe_not_latched_q;
	wire mc_quiesce_consume = p0_stage_done & mc_quiesce_not_latched_q;
	wire pt_done_consume    = p0_stage_done & pt_done_not_latched_q;
	wire blt_req_consume    = p1_stage_done & blt_req_not_latched_q;
	wire unit_rsp_consume   = p1_stage_done & unit_rsp_not_latched_q;
	wire vf_prim_consume    = p1_stage_done & vf_prim_take_en;

	wire st_pipe_flop_rdy    = ~st_pipe_skid_vld_q    | ~st_pipe_vld_q;
	wire mc_quiesce_flop_rdy = ~mc_quiesce_skid_vld_q | ~mc_quiesce_vld_q;
	wire pt_done_flop_rdy    = ~pt_done_skid_vld_q    | ~pt_done_vld_q;
	wire vf_prim_flop_rdy    = ~vf_prim_skid_vld_q    | ~vf_prim_vld_q;
	wire blt_req_flop_rdy    = ~blt_req_skid_vld_q    | ~blt_req_vld_q;
	wire unit_rsp_flop_rdy   = ~unit_rsp_skid_vld_q   | ~unit_rsp_vld_q;

	wire st_pipe_load_en     = _st_pipe_r_vld    & st_pipe_flop_rdy;
	wire mc_quiesce_load_en  = _mc_quiesce_r_vld & mc_quiesce_flop_rdy;
	wire pt_done_load_en     = _pt_done_r_vld    & pt_done_flop_rdy;
	wire vf_prim_load_en     = _vf_prim_r_vld    & vf_prim_flop_rdy;
	wire blt_req_load_en     = _blt_req_r_vld    & blt_req_flop_rdy;
	wire unit_rsp_load_en    = _unit_rsp_r_vld   & unit_rsp_flop_rdy;

	wire st_pipe_skid_dat_en    = st_pipe_vld_q    & ~st_pipe_skid_vld_q    & ~st_pipe_consume;
	wire mc_quiesce_skid_dat_en = mc_quiesce_vld_q & ~mc_quiesce_skid_vld_q & ~mc_quiesce_consume;
	wire pt_done_skid_dat_en    = pt_done_vld_q    & ~pt_done_skid_vld_q    & ~pt_done_consume;
	wire vf_prim_skid_dat_en    = vf_prim_vld_q    & ~vf_prim_skid_vld_q    & ~vf_prim_consume;
	wire blt_req_skid_dat_en    = blt_req_vld_q    & ~blt_req_skid_vld_q    & ~blt_req_consume;
	wire unit_rsp_skid_dat_en   = unit_rsp_vld_q   & ~unit_rsp_skid_vld_q   & ~unit_rsp_consume;

	wire st_pipe_skid_vld_en    = st_pipe_skid_dat_en    | (st_pipe_skid_vld_q    & st_pipe_consume);
	wire mc_quiesce_skid_vld_en = mc_quiesce_skid_dat_en
	                            | (mc_quiesce_skid_vld_q & mc_quiesce_consume);
	wire pt_done_skid_vld_en    = pt_done_skid_dat_en    | (pt_done_skid_vld_q    & pt_done_consume);
	wire vf_prim_skid_vld_en    = vf_prim_skid_dat_en    | (vf_prim_skid_vld_q    & vf_prim_consume);
	wire blt_req_skid_vld_en    = blt_req_skid_dat_en    | (blt_req_skid_vld_q    & blt_req_consume);
	wire unit_rsp_skid_vld_en   = unit_rsp_skid_dat_en   | (unit_rsp_skid_vld_q   & unit_rsp_consume);

	/* Output skid control */
	wire blt_rsp_vld_buf  = p1_inputs_vld_q & send_blt_rsp  & ~blt_rsp_already_done_q;
	wire ring_req_vld_buf = p1_inputs_vld_q & breq_v        & ~ring_req_already_done_q;
	wire rx_prim_vld_buf  = p1_inputs_vld_q & can_send_prim & ~rx_prim_already_done_q;

	wire cpu_rst_vld_buf  = stp_v        & ~cpu_rst_already_done_q;
	wire mc_ctrl_vld_buf  = send_mc_ctrl & ~mc_ctrl_already_done_q;
	wire st_blt_vld_buf   = stp_v        & ~st_blt_already_done_q;
	wire st_rop_vld_buf   = stp_v        & ~st_rop_already_done_q;
	wire st_rx_vld_buf    = stp_v        & ~st_rx_already_done_q;
	wire st_su_vld_buf    = stp_v        & ~st_su_already_done_q;
	wire st_tu_vld_buf    = stp_v        & ~st_tu_already_done_q;
	wire st_vf_vld_buf    = stp_v        & ~st_vf_already_done_q;

	wire blt_rsp_load_en  = blt_rsp_vld_buf  & blt_rsp_flop_rdy;
	wire ring_req_load_en = ring_req_vld_buf & ring_req_flop_rdy;
	wire rx_prim_load_en  = rx_prim_vld_buf  & rx_prim_flop_rdy;
	wire cpu_rst_load_en  = cpu_rst_vld_buf  & cpu_rst_flop_rdy;
	wire mc_ctrl_load_en  = mc_ctrl_vld_buf  & mc_ctrl_flop_rdy;
	wire st_blt_load_en   = st_blt_vld_buf   & st_blt_flop_rdy;
	wire st_rop_load_en   = st_rop_vld_buf   & st_rop_flop_rdy;
	wire st_rx_load_en    = st_rx_vld_buf    & st_rx_flop_rdy;
	wire st_su_load_en    = st_su_vld_buf    & st_su_flop_rdy;
	wire st_tu_load_en    = st_tu_vld_buf    & st_tu_flop_rdy;
	wire st_vf_load_en    = st_vf_vld_buf    & st_vf_flop_rdy;

	wire blt_rsp_fire_done  = send_blt_rsp  & p1_stage_done;
	wire ring_req_fire_done = breq_v        & p1_stage_done;
	wire rx_prim_fire_done  = can_send_prim & p1_stage_done;
	wire cpu_rst_fire_done  = stp_v         & p0_stage_done;
	wire mc_ctrl_fire_done  = send_mc_ctrl  & p0_stage_done;

	wire blt_rsp_skid_dat_en  = blt_rsp_vld_q  & ~blt_rsp_skid_vld_q  & ~_blt_rsp_s_rdy;
	wire ring_req_skid_dat_en = ring_req_vld_q & ~ring_req_skid_vld_q & ~_ring_req_s_rdy;
	wire rx_prim_skid_dat_en  = rx_prim_vld_q  & ~rx_prim_skid_vld_q  & ~_rx_prim_s_rdy;
	wire cpu_rst_skid_dat_en  = cpu_rst_vld_q  & ~cpu_rst_skid_vld_q  & ~_cpu_rst_s_rdy;
	wire mc_ctrl_skid_dat_en  = mc_ctrl_vld_q  & ~mc_ctrl_skid_vld_q  & ~_mc_ctrl_s_rdy;
	wire st_blt_skid_dat_en   = st_blt_vld_q   & ~st_blt_skid_vld_q   & ~_st_blt_s_rdy;
	wire st_rop_skid_dat_en   = st_rop_vld_q   & ~st_rop_skid_vld_q   & ~_st_rop_s_rdy;
	wire st_rx_skid_dat_en    = st_rx_vld_q    & ~st_rx_skid_vld_q    & ~_st_rx_s_rdy;
	wire st_su_skid_dat_en    = st_su_vld_q    & ~st_su_skid_vld_q    & ~_st_su_s_rdy;
	wire st_tu_skid_dat_en    = st_tu_vld_q    & ~st_tu_skid_vld_q    & ~_st_tu_s_rdy;
	wire st_vf_skid_dat_en    = st_vf_vld_q    & ~st_vf_skid_vld_q    & ~_st_vf_s_rdy;

	wire blt_rsp_skid_vld_en  = blt_rsp_skid_dat_en  | (blt_rsp_skid_vld_q  & _blt_rsp_s_rdy);
	wire ring_req_skid_vld_en = ring_req_skid_dat_en | (ring_req_skid_vld_q & _ring_req_s_rdy);
	wire rx_prim_skid_vld_en  = rx_prim_skid_dat_en  | (rx_prim_skid_vld_q  & _rx_prim_s_rdy);
	wire cpu_rst_skid_vld_en  = cpu_rst_skid_dat_en  | (cpu_rst_skid_vld_q  & _cpu_rst_s_rdy);
	wire mc_ctrl_skid_vld_en  = mc_ctrl_skid_dat_en  | (mc_ctrl_skid_vld_q  & _mc_ctrl_s_rdy);
	wire st_blt_skid_vld_en   = st_blt_skid_dat_en   | (st_blt_skid_vld_q   & _st_blt_s_rdy);
	wire st_rop_skid_vld_en   = st_rop_skid_dat_en   | (st_rop_skid_vld_q   & _st_rop_s_rdy);
	wire st_rx_skid_vld_en    = st_rx_skid_dat_en    | (st_rx_skid_vld_q    & _st_rx_s_rdy);
	wire st_su_skid_vld_en    = st_su_skid_dat_en    | (st_su_skid_vld_q    & _st_su_s_rdy);
	wire st_tu_skid_vld_en    = st_tu_skid_dat_en    | (st_tu_skid_vld_q    & _st_tu_s_rdy);
	wire st_vf_skid_vld_en    = st_vf_skid_dat_en    | (st_vf_skid_vld_q    & _st_vf_s_rdy);

	/* ========================================================================
	 * Sequential State & Skid Registers
	 * ======================================================================== */

	always @(posedge clk) begin
		if (p0_stage_done) begin
			p0_is_rst_q  <= is_rst;
			p0_not_rst_q <= not_rst;
			p0_cur_ptd_q <= cur_ptd;
		end
		if (blt_req_skid_dat_en)    blt_req_skid_dat_q    <= blt_req_dat_q;
		if (blt_req_load_en)        blt_req_dat_q         <= _blt_req_r;
		if (blt_rsp_skid_dat_en)    blt_rsp_skid_dat_q    <= blt_rsp_dat_q;
		if (blt_rsp_load_en)        blt_rsp_dat_q         <= ursp_rsp;
		if (cpu_rst_skid_dat_en)    cpu_rst_skid_dat_q    <= cpu_rst_dat_q;
		if (cpu_rst_load_en)        cpu_rst_dat_q         <= stp_core_rst_n;
		if (mc_ctrl_skid_dat_en)    mc_ctrl_skid_dat_q    <= mc_ctrl_dat_q;
		if (mc_ctrl_load_en)        mc_ctrl_dat_q         <= mc_ctrl_payload;
		if (mc_quiesce_skid_dat_en) mc_quiesce_skid_dat_q <= mc_quiesce_dat_q;
		if (mc_quiesce_load_en)     mc_quiesce_dat_q      <= _mc_quiesce_r;
		if (pt_done_skid_dat_en)    pt_done_skid_dat_q    <= pt_done_dat_q;
		if (pt_done_load_en)        pt_done_dat_q         <= _pt_done_r;
		if (ring_req_skid_dat_en)   ring_req_skid_dat_q   <= ring_req_dat_q;
		if (ring_req_load_en)       ring_req_dat_q        <= ring_req_payload;
		if (rx_prim_skid_dat_en)    rx_prim_skid_dat_q    <= rx_prim_dat_q;
		if (rx_prim_load_en)        rx_prim_dat_q         <= prim_out;
		if (st_blt_skid_dat_en)     st_blt_skid_dat_q     <= st_blt_dat_q;
		if (st_blt_load_en)         st_blt_dat_q          <= stp;
		if (st_pipe_skid_dat_en)    st_pipe_skid_dat_q    <= st_pipe_dat_q;
		if (st_pipe_load_en)        st_pipe_dat_q         <= _st_pipe_r;
		if (st_rop_skid_dat_en)     st_rop_skid_dat_q     <= st_rop_dat_q;
		if (st_rop_load_en)         st_rop_dat_q          <= stp;
		if (st_rx_skid_dat_en)      st_rx_skid_dat_q      <= st_rx_dat_q;
		if (st_rx_load_en)          st_rx_dat_q           <= stp;
		if (st_su_skid_dat_en)      st_su_skid_dat_q      <= st_su_dat_q;
		if (st_su_load_en)          st_su_dat_q           <= stp;
		if (st_tu_skid_dat_en)      st_tu_skid_dat_q      <= st_tu_dat_q;
		if (st_tu_load_en)          st_tu_dat_q           <= stp;
		if (st_vf_skid_dat_en)      st_vf_skid_dat_q      <= st_vf_dat_q;
		if (st_vf_load_en)          st_vf_dat_q           <= stp;
		if (unit_rsp_skid_dat_en)   unit_rsp_skid_dat_q   <= unit_rsp_dat_q;
		if (unit_rsp_load_en)       unit_rsp_dat_q        <= _unit_rsp_r;
		if (vf_prim_skid_dat_en)    vf_prim_skid_dat_q    <= vf_prim_dat_q;
		if (vf_prim_load_en)        vf_prim_dat_q         <= _vf_prim_r;
	end

	always @(posedge clk) begin
		if (!rst_n) begin
			pt_done_q                <= 8'h00;
			has_prim_q               <= 1'b0;
			pend_vtx0_q              <= 8'h00;
			pend_vtx1_q              <= 8'h00;
			pend_vtx2_q              <= 8'h00;
			pend_kind_q              <= 2'h0;
			pend_last_q              <= 1'b0;
			mc_quiesce_q             <= 1'b0;
			blt_rsp_already_done_q   <= 1'b0;
			cpu_rst_already_done_q   <= 1'b0;
			mc_ctrl_already_done_q   <= 1'b0;
			ring_req_already_done_q  <= 1'b0;
			rx_prim_already_done_q   <= 1'b0;
			st_blt_already_done_q    <= 1'b0;
			st_rop_already_done_q    <= 1'b0;
			st_rx_already_done_q     <= 1'b0;
			st_su_already_done_q     <= 1'b0;
			st_tu_already_done_q     <= 1'b0;
			st_vf_already_done_q     <= 1'b0;
			blt_req_not_latched_q    <= 1'b1;
			mc_quiesce_not_latched_q <= 1'b1;
			pt_done_not_latched_q    <= 1'b1;
			st_pipe_not_latched_q    <= 1'b1;
			unit_rsp_not_latched_q   <= 1'b1;
			vf_prim_not_latched_q    <= 1'b1;
			blt_req_skid_vld_q       <= 1'b0;
			blt_req_vld_q            <= 1'b0;
			blt_rsp_skid_vld_q       <= 1'b0;
			blt_rsp_vld_q            <= 1'b0;
			cpu_rst_skid_vld_q       <= 1'b0;
			cpu_rst_vld_q            <= 1'b0;
			mc_ctrl_skid_vld_q       <= 1'b0;
			mc_ctrl_vld_q            <= 1'b0;
			mc_quiesce_skid_vld_q    <= 1'b0;
			mc_quiesce_vld_q         <= 1'b0;
			pt_done_skid_vld_q       <= 1'b0;
			pt_done_vld_q            <= 1'b0;
			ring_req_skid_vld_q      <= 1'b0;
			ring_req_vld_q           <= 1'b0;
			rx_prim_skid_vld_q       <= 1'b0;
			rx_prim_vld_q            <= 1'b0;
			st_blt_skid_vld_q        <= 1'b0;
			st_blt_vld_q             <= 1'b0;
			st_pipe_skid_vld_q       <= 1'b0;
			st_pipe_vld_q            <= 1'b0;
			st_rop_skid_vld_q        <= 1'b0;
			st_rop_vld_q             <= 1'b0;
			st_rx_skid_vld_q         <= 1'b0;
			st_rx_vld_q              <= 1'b0;
			st_su_skid_vld_q         <= 1'b0;
			st_su_vld_q              <= 1'b0;
			st_tu_skid_vld_q         <= 1'b0;
			st_tu_vld_q              <= 1'b0;
			st_vf_skid_vld_q         <= 1'b0;
			st_vf_vld_q              <= 1'b0;
			unit_rsp_skid_vld_q      <= 1'b0;
			unit_rsp_vld_q           <= 1'b0;
			vf_prim_skid_vld_q       <= 1'b0;
			vf_prim_vld_q            <= 1'b0;
			p1_inputs_vld_q          <= 1'b0;
		end else begin
			if (p0_stage_done & (is_rst | pt_done_upd_en))
				pt_done_q <= pt_done_next;

			if (p1_stage_done)
				has_prim_q <= prim_held & ~can_send_prim;

			if (p1_stage_done & (p0_is_rst_q | pend_capture_en)) begin
				pend_vtx0_q <= pend_vtx0_next;
				pend_vtx1_q <= pend_vtx1_next;
				pend_vtx2_q <= pend_vtx2_next;
				pend_kind_q <= pend_kind_next;
			end

			if (p1_stage_done)
				pend_last_q <= p0_not_rst_q & prim_last;

			if (p0_stage_done & q_v)
				mc_quiesce_q <= mc_quiesce_select;

			if (blt_rsp_load_en  | blt_rsp_fire_done)
				blt_rsp_already_done_q  <= blt_rsp_load_en  & ~blt_rsp_fire_done;
			if (cpu_rst_load_en  | cpu_rst_fire_done)
				cpu_rst_already_done_q  <= cpu_rst_load_en  & ~cpu_rst_fire_done;
			if (mc_ctrl_load_en  | mc_ctrl_fire_done)
				mc_ctrl_already_done_q  <= mc_ctrl_load_en  & ~mc_ctrl_fire_done;
			if (ring_req_load_en | ring_req_fire_done)
				ring_req_already_done_q <= ring_req_load_en & ~ring_req_fire_done;
			if (rx_prim_load_en  | rx_prim_fire_done)
				rx_prim_already_done_q  <= rx_prim_load_en  & ~rx_prim_fire_done;
			if (st_blt_load_en   | cpu_rst_fire_done)
				st_blt_already_done_q   <= st_blt_load_en   & ~cpu_rst_fire_done;
			if (st_rop_load_en   | cpu_rst_fire_done)
				st_rop_already_done_q   <= st_rop_load_en   & ~cpu_rst_fire_done;
			if (st_rx_load_en    | cpu_rst_fire_done)
				st_rx_already_done_q    <= st_rx_load_en    & ~cpu_rst_fire_done;
			if (st_su_load_en    | cpu_rst_fire_done)
				st_su_already_done_q    <= st_su_load_en    & ~cpu_rst_fire_done;
			if (st_tu_load_en    | cpu_rst_fire_done)
				st_tu_already_done_q    <= st_tu_load_en    & ~cpu_rst_fire_done;
			if (st_vf_load_en    | cpu_rst_fire_done)
				st_vf_already_done_q    <= st_vf_load_en    & ~cpu_rst_fire_done;

			if ((p1_inputs_vld_q & ~blt_req_vld_or) | p1_stage_done)
				blt_req_not_latched_q <= p1_stage_done;
			if (~mc_quiesce_vld_or | p0_stage_done)
				mc_quiesce_not_latched_q <= p0_stage_done;
			if (~pt_done_vld_or | p0_stage_done)
				pt_done_not_latched_q <= p0_stage_done;
			if (~st_pipe_vld_or | p0_stage_done)
				st_pipe_not_latched_q <= p0_stage_done;
			if ((p1_inputs_vld_q & ~unit_rsp_vld_or) | p1_stage_done)
				unit_rsp_not_latched_q <= p1_stage_done;
			if ((p1_inputs_vld_q & ~vf_prim_vld_or & ~has_prim_q) | p1_stage_done)
				vf_prim_not_latched_q <= p1_stage_done;

			if (blt_req_skid_vld_en)    blt_req_skid_vld_q    <= ~blt_req_skid_vld_q;
			if (blt_req_flop_rdy)       blt_req_vld_q         <= _blt_req_r_vld;
			if (blt_rsp_skid_vld_en)    blt_rsp_skid_vld_q    <= ~blt_rsp_skid_vld_q;
			if (blt_rsp_flop_rdy)       blt_rsp_vld_q         <= blt_rsp_vld_buf;
			if (cpu_rst_skid_vld_en)    cpu_rst_skid_vld_q    <= ~cpu_rst_skid_vld_q;
			if (cpu_rst_flop_rdy)       cpu_rst_vld_q         <= cpu_rst_vld_buf;
			if (mc_ctrl_skid_vld_en)    mc_ctrl_skid_vld_q    <= ~mc_ctrl_skid_vld_q;
			if (mc_ctrl_flop_rdy)       mc_ctrl_vld_q         <= mc_ctrl_vld_buf;
			if (mc_quiesce_skid_vld_en) mc_quiesce_skid_vld_q <= ~mc_quiesce_skid_vld_q;
			if (mc_quiesce_flop_rdy)    mc_quiesce_vld_q      <= _mc_quiesce_r_vld;
			if (pt_done_skid_vld_en)    pt_done_skid_vld_q    <= ~pt_done_skid_vld_q;
			if (pt_done_flop_rdy)       pt_done_vld_q         <= _pt_done_r_vld;
			if (ring_req_skid_vld_en)   ring_req_skid_vld_q   <= ~ring_req_skid_vld_q;
			if (ring_req_flop_rdy)      ring_req_vld_q        <= ring_req_vld_buf;
			if (rx_prim_skid_vld_en)    rx_prim_skid_vld_q    <= ~rx_prim_skid_vld_q;
			if (rx_prim_flop_rdy)       rx_prim_vld_q         <= rx_prim_vld_buf;
			if (st_blt_skid_vld_en)     st_blt_skid_vld_q     <= ~st_blt_skid_vld_q;
			if (st_blt_flop_rdy)        st_blt_vld_q          <= st_blt_vld_buf;
			if (st_pipe_skid_vld_en)    st_pipe_skid_vld_q    <= ~st_pipe_skid_vld_q;
			if (st_pipe_flop_rdy)       st_pipe_vld_q         <= _st_pipe_r_vld;
			if (st_rop_skid_vld_en)     st_rop_skid_vld_q     <= ~st_rop_skid_vld_q;
			if (st_rop_flop_rdy)        st_rop_vld_q          <= st_rop_vld_buf;
			if (st_rx_skid_vld_en)      st_rx_skid_vld_q      <= ~st_rx_skid_vld_q;
			if (st_rx_flop_rdy)         st_rx_vld_q           <= st_rx_vld_buf;
			if (st_su_skid_vld_en)      st_su_skid_vld_q      <= ~st_su_skid_vld_q;
			if (st_su_flop_rdy)         st_su_vld_q           <= st_su_vld_buf;
			if (st_tu_skid_vld_en)      st_tu_skid_vld_q      <= ~st_tu_skid_vld_q;
			if (st_tu_flop_rdy)         st_tu_vld_q           <= st_tu_vld_buf;
			if (st_vf_skid_vld_en)      st_vf_skid_vld_q      <= ~st_vf_skid_vld_q;
			if (st_vf_flop_rdy)         st_vf_vld_q           <= st_vf_vld_buf;
			if (unit_rsp_skid_vld_en)   unit_rsp_skid_vld_q   <= ~unit_rsp_skid_vld_q;
			if (unit_rsp_flop_rdy)      unit_rsp_vld_q        <= _unit_rsp_r_vld;
			if (vf_prim_skid_vld_en)    vf_prim_skid_vld_q    <= ~vf_prim_skid_vld_q;
			if (vf_prim_flop_rdy)       vf_prim_vld_q         <= _vf_prim_r_vld;

			if (p0_stage_done | p1_stage_done)
				p1_inputs_vld_q <= p0_stage_done;
		end
	end

	/* ========================================================================
	 * Output Assignments
	 * ======================================================================== */

	assign _st_pipe_r_rdy    = st_pipe_flop_rdy;
	assign _mc_quiesce_r_rdy = mc_quiesce_flop_rdy;
	assign _pt_done_r_rdy    = pt_done_flop_rdy;
	assign _vf_prim_r_rdy    = vf_prim_flop_rdy;
	assign _blt_req_r_rdy    = blt_req_flop_rdy;
	assign _unit_rsp_r_rdy   = unit_rsp_flop_rdy;

	assign _rx_prim_s        = rx_prim_skid_vld_q  ? rx_prim_skid_dat_q  : rx_prim_dat_q;
	assign _rx_prim_s_vld    = rx_prim_vld_q       | rx_prim_skid_vld_q;
	assign _blt_rsp_s        = blt_rsp_skid_vld_q  ? blt_rsp_skid_dat_q  : blt_rsp_dat_q;
	assign _blt_rsp_s_vld    = blt_rsp_vld_q       | blt_rsp_skid_vld_q;
	assign _cpu_rst_s        = cpu_rst_skid_vld_q  ? cpu_rst_skid_dat_q  : cpu_rst_dat_q;
	assign _cpu_rst_s_vld    = cpu_rst_vld_q       | cpu_rst_skid_vld_q;
	assign _mc_ctrl_s        = mc_ctrl_skid_vld_q  ? mc_ctrl_skid_dat_q  : mc_ctrl_dat_q;
	assign _mc_ctrl_s_vld    = mc_ctrl_vld_q       | mc_ctrl_skid_vld_q;
	assign _ring_req_s       = ring_req_skid_vld_q ? ring_req_skid_dat_q : ring_req_dat_q;
	assign _ring_req_s_vld   = ring_req_vld_q      | ring_req_skid_vld_q;
	assign _st_blt_s         = st_blt_skid_vld_q   ? st_blt_skid_dat_q   : st_blt_dat_q;
	assign _st_blt_s_vld     = st_blt_vld_q        | st_blt_skid_vld_q;
	assign _st_vf_s          = st_vf_skid_vld_q    ? st_vf_skid_dat_q    : st_vf_dat_q;
	assign _st_vf_s_vld      = st_vf_vld_q         | st_vf_skid_vld_q;
	assign _st_rx_s          = st_rx_skid_vld_q    ? st_rx_skid_dat_q    : st_rx_dat_q;
	assign _st_rx_s_vld      = st_rx_vld_q         | st_rx_skid_vld_q;
	assign _st_su_s          = st_su_skid_vld_q    ? st_su_skid_dat_q    : st_su_dat_q;
	assign _st_su_s_vld      = st_su_vld_q         | st_su_skid_vld_q;
	assign _st_tu_s          = st_tu_skid_vld_q    ? st_tu_skid_dat_q    : st_tu_dat_q;
	assign _st_tu_s_vld      = st_tu_vld_q         | st_tu_skid_vld_q;
	assign _st_rop_s         = st_rop_skid_vld_q   ? st_rop_skid_dat_q   : st_rop_dat_q;
	assign _st_rop_s_vld     = st_rop_vld_q        | st_rop_skid_vld_q;

	wire unused_ok = &{1'b0, ptd_shrl_vtx0[7:1], ptd_shrl_vtx1[7:1], ptd_shrl_vtx2[7:1]};

endmodule

`default_nettype wire
