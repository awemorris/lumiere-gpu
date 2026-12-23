/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_core: Shader Unit core (Stage 2 HR-refactored Base RTL, Verilog-2005).
 *
 * Boundary Struct Bit-Maps (MSB-first, matching su.x / gpu_types.x):
 *   _ctrl_r [51:0] (StatePipe):
 *     [51] we, [50:41] idx, [40:9] wdata, [8:1] ctrl, [0] core_rst_n
 *   _abort_r [0:0] (bool):
 *     [0] abort
 *   _cs_kick_r [253:0] (CsKick):
 *     [253:222] base_x, [221:190] base_y, [189:158] base_z,
 *     [157:126] count_x, [125:94] count_y, [93:62] count_z,
 *     [61:52] wg_size_x, [51:42] wg_size_y, [41:32] wg_size_z, [31:0] pc
 *   _vl_r [42:0] (VertexLoad):
 *     [42:41] warp_id, [40:33] vtx_slot, [32:1] data, [0] go
 *   _fl_r [92:0] (FragLaunch):
 *     [92:77] x, [76:61] y, [60:45] seq, [44] front, [43:32] layer, [31:0] prim_id
 *   _pt_req_r [14:0] (PtReadReq):
 *     [14:7] idx, [6:0] word
 *   _pt_rdata_s [31:0] (u32):
 *     [31:0] rdata
 *   _pt_done_s [7:0] (u8):
 *     [7:0] pt_done
 *   _fpu_req_s [67:0] (FpuReq):
 *     [67:64] op, [63:32] a, [31:0] b
 *   _fpu_rsp_r [31:0] (u32):
 *     [31:0] res
 *   _lds_req_s [40:0] (LdsReq):
 *     [40] write, [39:32] addr, [31:0] wdata
 *   _lds_rsp_r [31:0] (u32):
 *     [31:0] rdata
 *   _tex_req_s [438:0] (TexReq):
 *     [438:437] warp, [436:405] mask, [404:402] set_id, [401:389] idx, [388] vs,
 *     [387:260] u[4], [259:132] v[4], [131:4] lod[4], [3:0] op
 *   _tex_rsp_r [514:0] (TexRsp):
 *     [514:513] warp, [512:1] rgba[4], [0] fault
 *   _amb_d_req_s [619:0] (AmbReq):
 *     [619] write, [618:585] line, [584:521] be, [520:9] wdata, [8:1] tag, [0] nocache
 *   _amb_d_rsp_r [522:0] (AmbRsp):
 *     [522] write, [521:514] tag, [513:2] rdata, [1] error, [0] nocache
 *   _frag_s [379:0] (FragExport):
 *     [379:364] x, [363:348] y, [347:344] mask, [343:216] color, [215:184] depth,
 *     [183:168] seq, [167] front, [166:0] aux
 *   _fault_s [36:0] (SuFault):
 *     [36] valid, [35:32] kind, [31:0] pc
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [51:0]  _ctrl_r,
	input  wire         _ctrl_r_vld,
	output wire         _ctrl_r_rdy,
	input  wire         _abort_r,
	input  wire         _abort_r_vld,
	output wire         _abort_r_rdy,
	input  wire [253:0] _cs_kick_r,
	input  wire         _cs_kick_r_vld,
	output wire         _cs_kick_r_rdy,
	input  wire [42:0]  _vl_r,
	input  wire         _vl_r_vld,
	output wire         _vl_r_rdy,
	input  wire [92:0]  _fl_r,
	input  wire         _fl_r_vld,
	output wire         _fl_r_rdy,
	input  wire [14:0]  _pt_req_r,
	input  wire         _pt_req_r_vld,
	output wire         _pt_req_r_rdy,
	output wire [31:0]  _pt_rdata_s,
	output wire         _pt_rdata_s_vld,
	input  wire         _pt_rdata_s_rdy,
	output wire [7:0]   _pt_done_s,
	output wire         _pt_done_s_vld,
	input  wire         _pt_done_s_rdy,
	output wire [67:0]  _fpu_req_s,
	output wire         _fpu_req_s_vld,
	input  wire         _fpu_req_s_rdy,
	input  wire [31:0]  _fpu_rsp_r,
	input  wire         _fpu_rsp_r_vld,
	output wire         _fpu_rsp_r_rdy,
	output wire [40:0]  _lds_req_s,
	output wire         _lds_req_s_vld,
	input  wire         _lds_req_s_rdy,
	input  wire [31:0]  _lds_rsp_r,
	input  wire         _lds_rsp_r_vld,
	output wire         _lds_rsp_r_rdy,
	output wire [438:0] _tex_req_s,
	output wire         _tex_req_s_vld,
	input  wire         _tex_req_s_rdy,
	input  wire [514:0] _tex_rsp_r,
	input  wire         _tex_rsp_r_vld,
	output wire         _tex_rsp_r_rdy,
	output wire [619:0] _amb_d_req_s,
	output wire         _amb_d_req_s_vld,
	input  wire         _amb_d_req_s_rdy,
	input  wire [522:0] _amb_d_rsp_r,
	input  wire         _amb_d_rsp_r_vld,
	output wire         _amb_d_rsp_r_rdy,
	output wire [379:0] _frag_s,
	output wire         _frag_s_vld,
	input  wire         _frag_s_rdy,
	output wire [36:0]  _fault_s,
	output wire         _fault_s_vld,
	input  wire         _fault_s_rdy
);
	localparam [2:0] ST_IDLE        = 3'd0;
	localparam [2:0] ST_FPU_REQ     = 3'd1;
	localparam [2:0] ST_FPU_RSP     = 3'd2;
	localparam [2:0] ST_LDS_REQ     = 3'd3;
	localparam [2:0] ST_LDS_RSP     = 3'd4;
	localparam [2:0] ST_FRAG_EXP    = 3'd5;
	localparam [2:0] ST_ABORT_DRAIN = 3'd6;

	localparam [6:0] PT_WORD_LAYER  = 7'h44;
	localparam [3:0] FAULT_INVALID_OP = 4'd1;
	localparam [3:0] FAULT_AXI_ERROR  = 4'd5;

	/* --------------------------------------------------------------------
	 * Input skid buffers
	 * ------------------------------------------------------------------ */
	reg  [51:0]  ctrl_in_data_q,      ctrl_in_skid_data_q;
	reg          ctrl_in_vld_q,       ctrl_in_skid_vld_q;
	reg          abort_in_data_q,     abort_in_skid_data_q;
	reg          abort_in_vld_q,      abort_in_skid_vld_q;
	reg  [253:0] cs_kick_in_data_q,   cs_kick_in_skid_data_q;
	reg          cs_kick_in_vld_q,    cs_kick_in_skid_vld_q;
	reg  [42:0]  vl_in_data_q,        vl_in_skid_data_q;
	reg          vl_in_vld_q,         vl_in_skid_vld_q;
	reg  [92:0]  fl_in_data_q,        fl_in_skid_data_q;
	reg          fl_in_vld_q,         fl_in_skid_vld_q;
	reg  [14:0]  pt_req_in_data_q,    pt_req_in_skid_data_q;
	reg          pt_req_in_vld_q,     pt_req_in_skid_vld_q;
	reg  [31:0]  fpu_rsp_in_data_q,   fpu_rsp_in_skid_data_q;
	reg          fpu_rsp_in_vld_q,    fpu_rsp_in_skid_vld_q;
	reg  [31:0]  lds_rsp_in_data_q,   lds_rsp_in_skid_data_q;
	reg          lds_rsp_in_vld_q,    lds_rsp_in_skid_vld_q;
	reg  [514:0] tex_rsp_in_data_q,   tex_rsp_in_skid_data_q;
	reg          tex_rsp_in_vld_q,    tex_rsp_in_skid_vld_q;
	reg  [522:0] amb_d_rsp_in_data_q, amb_d_rsp_in_skid_data_q;
	reg          amb_d_rsp_in_vld_q,  amb_d_rsp_in_skid_vld_q;

	/* Receive-once-per-stage-activation latches */
	reg          ctrl_rx_open_q;
	reg          abort_rx_open_q;
	reg          pt_req_rx_open_q;
	reg          vl_rx_open_q;
	reg          fpu_rsp_rx_open_q;
	reg          lds_rsp_rx_open_q;
	reg          tex_rsp_rx_open_q;
	reg          amb_d_rsp_rx_open_q;
	reg          cs_kick_rx_open_q;
	reg          fl_rx_open_q;

	/* cs_kick 3-stage validation pipeline (A: X*Y, B: Z partials, C: Z sum + <65) */
	reg          cs_a_vld_q;
	reg  [31:0]  cs_a_pc_q;
	reg  [6:0]   cs_a_wg_xy_q;
	reg  [6:0]   cs_a_wg_z_q;
	reg          cs_a_bounds_ok_q;
	reg          cs_a_xy_hi_nz_q;
	reg          cs_b_vld_q;
	reg  [31:0]  cs_b_pc_q;
	reg  [7:0]   cs_b_s0123_hi_q;
	reg  [7:0]   cs_b_s456_q;
	reg          cs_b_s45_0_q;
	reg          cs_b_p4_0_q;
	reg  [3:0]   cs_b_lo_q;
	reg          cs_b_xy_ok_q;
	reg          cs_c_vld_q;
	reg  [31:0]  cs_c_pc_q;
	reg          cs_c_wg_valid_q;

	/* Stage 0 -> Stage 1 pipeline registers */
	reg          p1_inputs_valid_q;
	reg  [31:0]  p0_fpu_res_q;
	reg          p0_f_v_q;
	reg          p0_l_v_q;
	reg          p0_pamb_dec_en_q;
	reg          p0_do_abort_q;
	reg          p0_draining_q;
	reg          p0_rst_or_abort_q;
	reg          p0_tex_fault_q;
	reg          p0_amb_err_q;
	reg          p0_fsm_idle_q;
	reg  [3:0]   p0_pamb_inc_q;
	reg          p0_fsm_not_idle_q;
	reg  [3:0]   p0_pamb_dec_q;
	reg          p0_pamb_ge8_q;
	reg          p0_any_pending_q;
	reg          p0_do_reset_q;
	reg          p0_not_reset_q;
	reg          p0_not_abort_q;
	reg          p0_cs_kick_allow_q;
	reg          p0_next_pfpu_q;
	reg          p0_next_plds_q;
	reg          p0_pt_v_q;
	reg          p0_not_amb_err_q;
	reg          p0_pt_is_layer_q;
	reg          p0_cs_kick_en_q;
	reg  [2:0]   p0_fsm_q;
	reg          p0_no_pending_q;
	reg          p0_drain_done_q;

	/* Architectural FSM and datapath state */
	reg  [2:0]   fsm_q;
	reg  [7:0]   pt_done_q;
	reg  [11:0]  layer_reg_q;
	reg  [31:0]  pc_q;
	reg  [15:0]  cur_fl_x_q;
	reg  [15:0]  cur_fl_y_q;
	reg  [15:0]  cur_fl_seq_q;
	reg          cur_fl_front_q;
	reg  [11:0]  cur_fl_layer_q;
	reg  [31:0]  cur_fl_prim_id_q;
	reg  [31:0]  fpu_res_q;
	reg          pending_fpu_q;
	reg          pending_lds_q;
	reg  [3:0]   pending_amb_q;

	/* Output send completion trackers */
	reg          pt_done_s_done_q;
	reg          pt_rdata_s_done_q;
	reg          amb_d_req_s_done_q;
	reg          fault_s_done_q;
	reg          fpu_req_s_done_q;
	reg          lds_req_s_done_q;
	reg          frag_s_done_q;

	/* Output skid buffers */
	reg  [31:0]  pt_rdata_out_data_q,  pt_rdata_out_skid_data_q;
	reg          pt_rdata_out_vld_q,   pt_rdata_out_skid_vld_q;
	reg  [7:0]   pt_done_out_data_q,   pt_done_out_skid_data_q;
	reg          pt_done_out_vld_q,    pt_done_out_skid_vld_q;
	reg  [67:0]  fpu_req_out_data_q,   fpu_req_out_skid_data_q;
	reg          fpu_req_out_vld_q,    fpu_req_out_skid_vld_q;
	reg  [40:0]  lds_req_out_data_q,   lds_req_out_skid_data_q;
	reg          lds_req_out_vld_q,    lds_req_out_skid_vld_q;
	reg  [619:0] amb_d_req_out_data_q, amb_d_req_out_skid_data_q;
	reg          amb_d_req_out_vld_q,  amb_d_req_out_skid_vld_q;
	reg  [379:0] frag_out_data_q,      frag_out_skid_data_q;
	reg          frag_out_vld_q,       frag_out_skid_vld_q;
	reg  [36:0]  fault_out_data_q,     fault_out_skid_data_q;
	reg          fault_out_vld_q,      fault_out_skid_vld_q;

	/* --------------------------------------------------------------------
	 * Stage 0: Input selection, PT update, and response tracking
	 * ------------------------------------------------------------------ */
	wire         p1_stage_done;
	wire         stage0_rdy = ~p1_inputs_valid_q | p1_stage_done;

	wire         ctrl_in_vld_or      = ctrl_in_vld_q      | ctrl_in_skid_vld_q;
	wire         abort_in_vld_or     = abort_in_vld_q     | abort_in_skid_vld_q;
	wire         cs_kick_in_vld_or   = cs_kick_in_vld_q   | cs_kick_in_skid_vld_q;
	wire         vl_in_vld_or        = vl_in_vld_q        | vl_in_skid_vld_q;
	wire         fl_in_vld_or        = fl_in_vld_q        | fl_in_skid_vld_q;
	wire         pt_req_in_vld_or    = pt_req_in_vld_q    | pt_req_in_skid_vld_q;
	wire         fpu_rsp_in_vld_or   = fpu_rsp_in_vld_q   | fpu_rsp_in_skid_vld_q;
	wire         lds_rsp_in_vld_or   = lds_rsp_in_vld_q   | lds_rsp_in_skid_vld_q;
	wire         tex_rsp_in_vld_or   = tex_rsp_in_vld_q   | tex_rsp_in_skid_vld_q;
	wire         amb_d_rsp_in_vld_or = amb_d_rsp_in_vld_q | amb_d_rsp_in_skid_vld_q;

	wire [51:0]  ctrl_in_sel =
		ctrl_in_skid_vld_q ? ctrl_in_skid_data_q : ctrl_in_data_q;
	wire         abort_in_sel =
		abort_in_skid_vld_q ? abort_in_skid_data_q : abort_in_data_q;
	wire [253:0] cs_kick_in_sel =
		cs_kick_in_skid_vld_q ? cs_kick_in_skid_data_q : cs_kick_in_data_q;
	wire [42:0]  vl_in_sel =
		vl_in_skid_vld_q ? vl_in_skid_data_q : vl_in_data_q;
	wire [92:0]  fl_in_sel =
		fl_in_skid_vld_q ? fl_in_skid_data_q : fl_in_data_q;
	wire [14:0]  pt_req_in_sel =
		pt_req_in_skid_vld_q ? pt_req_in_skid_data_q : pt_req_in_data_q;
	wire [31:0]  fpu_rsp_in_sel =
		fpu_rsp_in_skid_vld_q ? fpu_rsp_in_skid_data_q : fpu_rsp_in_data_q;
	wire [31:0]  lds_rsp_in_sel =
		lds_rsp_in_skid_vld_q ? lds_rsp_in_skid_data_q : lds_rsp_in_data_q;
	wire [514:0] tex_rsp_in_sel =
		tex_rsp_in_skid_vld_q ? tex_rsp_in_skid_data_q : tex_rsp_in_data_q;
	wire [522:0] amb_d_rsp_in_sel =
		amb_d_rsp_in_skid_vld_q ? amb_d_rsp_in_skid_data_q : amb_d_rsp_in_data_q;

	wire         ctrl_v  = ctrl_in_vld_or  & ctrl_rx_open_q;
	wire         abort_v = abort_in_vld_or & abort_rx_open_q;
	wire [51:0]  ctrl_word = ctrl_v ? ctrl_in_sel : 52'd0;
	wire         abort_bit = abort_v ? abort_in_sel : 1'b0;
	wire         ctrl_core_rst_n = ctrl_word[0];

	wire         do_reset        = ctrl_v & ~ctrl_core_rst_n;
	wire         not_reset       = ~do_reset;
	wire         do_abort        = abort_v & abort_bit;
	wire         not_abort       = ~do_abort;
	wire         no_rst_no_abort = not_reset & not_abort;
	wire         draining        = (fsm_q == ST_ABORT_DRAIN);
	wire         not_draining    = ~draining;

	wire         pt_req_rx_en    = no_rst_no_abort & pt_req_rx_open_q;
	wire         pt_v            = pt_req_rx_en & pt_req_in_vld_or;
	wire [14:0]  pt_req_word_raw = pt_v ? pt_req_in_sel : 15'd0;
	wire [6:0]   pt_req_word     = pt_req_word_raw[6:0];
	wire         pt_is_layer     = (pt_req_word == PT_WORD_LAYER);

	wire         vl_rx_en        = no_rst_no_abort & not_draining & vl_rx_open_q;
	wire         vl_v            = vl_rx_en & vl_in_vld_or;
	wire [42:0]  vl_word         = vl_v ? vl_in_sel : 43'd0;
	wire         vl_go           = vl_word[0];
	wire [7:0]   vl_vtx_slot     = vl_word[40:33];
	wire         pt_upd          = no_rst_no_abort & not_draining & vl_v & vl_go;

	reg  [7:0]   pt_slot_mask;
	always @(*) begin
		case (vl_vtx_slot[7:5])
		3'd0: pt_slot_mask = 8'h01;
		3'd1: pt_slot_mask = 8'h02;
		3'd2: pt_slot_mask = 8'h04;
		3'd3: pt_slot_mask = 8'h08;
		3'd4: pt_slot_mask = 8'h10;
		3'd5: pt_slot_mask = 8'h20;
		3'd6: pt_slot_mask = 8'h40;
		3'd7: pt_slot_mask = 8'h80;
		endcase
	end
	wire [7:0]   next_pt_done = (pt_done_q | pt_slot_mask) & {8{no_rst_no_abort}};

	wire         f_v         = fpu_rsp_in_vld_or   & fpu_rsp_rx_open_q;
	wire [31:0]  fpu_res     = f_v ? fpu_rsp_in_sel : 32'd0;
	wire         l_v         = lds_rsp_in_vld_or   & lds_rsp_rx_open_q;
	wire         trsp_v      = tex_rsp_in_vld_or   & tex_rsp_rx_open_q;
	wire [514:0] trsp_word   = trsp_v ? tex_rsp_in_sel : 515'd0;
	wire         trsp_fault  = trsp_word[0];
	wire         arsp_v      = amb_d_rsp_in_vld_or & amb_d_rsp_rx_open_q;
	wire [522:0] arsp_word   = arsp_v ? amb_d_rsp_in_sel : 523'd0;
	wire         arsp_error  = arsp_word[1];

	wire         next_pfpu   = pending_fpu_q & ~f_v;
	wire         next_plds   = pending_lds_q & ~l_v;
	wire         pamb_dec_en = arsp_v & (pending_amb_q != 4'd0);
	wire [3:0]   pamb_dec;
	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(4)) u_pamb_dec_add (
		.a(pending_amb_q), .b(4'hF), .ci(1'b0), .s(pamb_dec), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */
	wire [3:0]   pamb_after_rsp = pamb_dec_en ? pamb_dec : pending_amb_q;
	wire [3:0]   pamb_inc;
	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(4)) u_pamb_inc_add (
		.a(pamb_after_rsp), .b(4'h1), .ci(1'b0), .s(pamb_inc), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */
	wire         any_pending    = next_pfpu | next_plds | (pamb_after_rsp != 4'd0);
	wire         fsm_idle       = (fsm_q == ST_IDLE);
	wire         pamb_ge8       = pamb_after_rsp[3];
	wire         cs_kick_allow  = fsm_idle & ~pamb_ge8;
	wire         cs_kick_en_s0  = no_rst_no_abort & cs_kick_allow;
	wire         drain_done_s0  = no_rst_no_abort & draining & ~any_pending;

	wire         pt_done_s_req_s0  = do_reset | do_abort | pt_upd;
	wire         pt_done_s_flop_rdy = ~pt_done_out_skid_vld_q | ~pt_done_out_vld_q;
	wire         pt_done_s_vld_buf =
		~p1_inputs_valid_q & pt_done_s_req_s0 & ~pt_done_s_done_q;
	wire         pt_done_s_load_en = pt_done_s_vld_buf & pt_done_s_flop_rdy;

	wire         active_outputs_ready_0 =
		pt_done_s_flop_rdy | pt_done_s_done_q | ~pt_done_s_req_s0;
	wire         p0_stage_done =
		~p1_inputs_valid_q & stage0_rdy & active_outputs_ready_0;
	wire         pt_done_s_stage_done = pt_done_s_req_s0 & p0_stage_done;

	reg  [7:0]   pt_done_d;
	reg          pt_done_en;
	always @(*) begin
		pt_done_d  = pt_done_q;
		pt_done_en = 1'b0;
		if (do_reset | do_abort) begin
			pt_done_d  = 8'h00;
			pt_done_en = p0_stage_done;
		end else if (pt_upd) begin
			pt_done_d  = next_pt_done;
			pt_done_en = p0_stage_done;
		end else if (drain_done_s0) begin
			pt_done_d  = 8'h00;
			pt_done_en = p0_stage_done;
		end
	end

	/* --------------------------------------------------------------------
	 * cs_kick pre-validation pipeline (A: X*Y, B: Z partials, C: Z sum + <65)
	 * ------------------------------------------------------------------ */
	wire         cs_c_rdy = ~cs_c_vld_q;
	wire         cs_b_rdy = ~cs_b_vld_q | cs_c_rdy;
	wire         cs_a_rdy = ~cs_a_vld_q | cs_b_rdy;

	wire [31:0]  cs_a_pc_in = cs_kick_in_sel[31:0];
	wire [9:0]   cs_a_wg_x  = cs_kick_in_sel[61:52];
	wire [9:0]   cs_a_wg_y  = cs_kick_in_sel[51:42];
	wire [9:0]   cs_a_wg_z  = cs_kick_in_sel[41:32];

	/* 0-umul 7x7 -> 14b shift-add product for X * Y */
	wire [6:0]   xy_p0 = cs_a_wg_x[6:0] & {7{cs_a_wg_y[0]}};
	wire [6:0]   xy_p1 = cs_a_wg_x[6:0] & {7{cs_a_wg_y[1]}};
	wire [6:0]   xy_p2 = cs_a_wg_x[6:0] & {7{cs_a_wg_y[2]}};
	wire [6:0]   xy_p3 = cs_a_wg_x[6:0] & {7{cs_a_wg_y[3]}};
	wire [6:0]   xy_p4 = cs_a_wg_x[6:0] & {7{cs_a_wg_y[4]}};
	wire [6:0]   xy_p5 = cs_a_wg_x[6:0] & {7{cs_a_wg_y[5]}};
	wire [6:0]   xy_p6 = cs_a_wg_x[6:0] & {7{cs_a_wg_y[6]}};
	wire [7:0]   xy_s01, xy_s23, xy_s45, xy_s456;
	wire [9:0]   xy_s0123, xy_sall;
	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(8)) u_xy_01 (
		.a({2'h0, xy_p0[6:1]}), .b({1'b0, xy_p1}), .ci(1'b0), .s(xy_s01), .co()
	);
	hw_add #(.W(8)) u_xy_23 (
		.a({2'h0, xy_p2[6:1]}), .b({1'b0, xy_p3}), .ci(1'b0), .s(xy_s23), .co()
	);
	hw_add #(.W(8)) u_xy_45 (
		.a({2'h0, xy_p4[6:1]}), .b({1'b0, xy_p5}), .ci(1'b0), .s(xy_s45), .co()
	);
	hw_add #(.W(10)) u_xy_0123 (
		.a({3'h0, xy_s01[7:1]}), .b({1'b0, xy_s23, xy_p2[0]}), .ci(1'b0),
		.s(xy_s0123), .co()
	);
	hw_add #(.W(8)) u_xy_456 (
		.a({1'b0, xy_s45[7:1]}), .b({1'b0, xy_p6}), .ci(1'b0), .s(xy_s456), .co()
	);
	hw_add #(.W(10)) u_xy_all (
		.a({2'h0, xy_s0123[9:2]}), .b({xy_s456, xy_s45[0], xy_p4[0]}), .ci(1'b0),
		.s(xy_sall), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */
	wire [13:0]  wg_xy = {xy_sall, xy_s0123[1:0], xy_s01[0], xy_p0[0]};
	wire         cs_a_bounds_ok =
		(cs_a_wg_x != 10'd0) & (cs_a_wg_x < 10'd65) &
		(cs_a_wg_y != 10'd0) & (cs_a_wg_y < 10'd65) &
		(cs_a_wg_z != 10'd0) & (cs_a_wg_z < 10'd65);
	wire         cs_a_xy_hi_nz = |wg_xy[13:7];

	/* 0-umul 7x7 -> 14b shift-add product for (X * Y) * Z */
	wire [6:0]   xyz_p0 = cs_a_wg_xy_q & {7{cs_a_wg_z_q[0]}};
	wire [6:0]   xyz_p1 = cs_a_wg_xy_q & {7{cs_a_wg_z_q[1]}};
	wire [6:0]   xyz_p2 = cs_a_wg_xy_q & {7{cs_a_wg_z_q[2]}};
	wire [6:0]   xyz_p3 = cs_a_wg_xy_q & {7{cs_a_wg_z_q[3]}};
	wire [6:0]   xyz_p4 = cs_a_wg_xy_q & {7{cs_a_wg_z_q[4]}};
	wire [6:0]   xyz_p5 = cs_a_wg_xy_q & {7{cs_a_wg_z_q[5]}};
	wire [6:0]   xyz_p6 = cs_a_wg_xy_q & {7{cs_a_wg_z_q[6]}};
	wire [7:0]   xyz_s01, xyz_s23, xyz_s45, xyz_s456;
	wire [9:0]   xyz_s0123, xyz_sall;
	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(8)) u_xyz_01 (
		.a({2'h0, xyz_p0[6:1]}), .b({1'b0, xyz_p1}), .ci(1'b0), .s(xyz_s01), .co()
	);
	hw_add #(.W(8)) u_xyz_23 (
		.a({2'h0, xyz_p2[6:1]}), .b({1'b0, xyz_p3}), .ci(1'b0), .s(xyz_s23), .co()
	);
	hw_add #(.W(8)) u_xyz_45 (
		.a({2'h0, xyz_p4[6:1]}), .b({1'b0, xyz_p5}), .ci(1'b0), .s(xyz_s45), .co()
	);
	hw_add #(.W(10)) u_xyz_0123 (
		.a({3'h0, xyz_s01[7:1]}), .b({1'b0, xyz_s23, xyz_p2[0]}), .ci(1'b0),
		.s(xyz_s0123), .co()
	);
	hw_add #(.W(8)) u_xyz_456 (
		.a({1'b0, xyz_s45[7:1]}), .b({1'b0, xyz_p6}), .ci(1'b0), .s(xyz_s456), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */
	wire         cs_b_xy_lt65 = ~cs_a_xy_hi_nz_q & ~(cs_a_wg_xy_q[6] & (|cs_a_wg_xy_q[5:0]));
	wire         cs_b_xy_ok   = cs_a_bounds_ok_q & cs_b_xy_lt65;

	/* Stage C: final adder + < 65 check */
	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(10)) u_xyz_all (
		.a({2'h0, cs_b_s0123_hi_q}), .b({cs_b_s456_q, cs_b_s45_0_q, cs_b_p4_0_q}),
		.ci(1'b0), .s(xyz_sall), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */
	wire [13:0]  wg_xyz = {xyz_sall, cs_b_lo_q};
	wire         cs_c_wg_valid = cs_b_xy_ok_q & (wg_xyz < 14'd65);

	/* --------------------------------------------------------------------
	 * Stage 1: Workgroup execution & FSM
	 * ------------------------------------------------------------------ */
	wire         cs_kick_rx_en = p0_cs_kick_en_q & cs_kick_rx_open_q;
	wire         cs_v          = cs_kick_rx_en & cs_c_vld_q;
	wire [31:0]  cs_pc         = cs_v ? cs_c_pc_q : 32'd0;
	wire         cs_fault      = cs_v & ~cs_c_wg_valid_q;

	wire         fl_rx_en =
		p0_not_reset_q & p0_not_abort_q & p0_fsm_idle_q & ~cs_v & fl_rx_open_q;
	wire         fl_v     = fl_rx_en & fl_in_vld_or;
	wire [92:0]  fl_word  = fl_v ? fl_in_sel : 93'd0;

	reg  [2:0]   fsm_d;
	reg          fsm_en;
	reg  [31:0]  pc_d;
	reg          pc_en;
	reg  [11:0]  layer_reg_d;
	reg          fl_latch_en;
	reg  [15:0]  cur_fl_x_d;
	reg  [15:0]  cur_fl_y_d;
	reg  [15:0]  cur_fl_seq_d;
	reg          cur_fl_front_d;
	reg  [11:0]  cur_fl_layer_d;
	reg  [31:0]  cur_fl_prim_id_d;
	reg          cur_fl_en;
	reg  [31:0]  fpu_res_d;
	reg          fpu_res_en;
	reg          pending_fpu_d;
	reg          pending_lds_d;
	reg  [3:0]   pending_amb_d;
	reg          pending_amb_en;

	reg          amb_d_req_s_req;
	reg          fault_s_req;
	reg          fpu_req_s_req;
	reg          lds_req_s_req;
	reg          frag_s_req;
	wire         pt_rdata_s_req = p0_pt_v_q;

	always @(*) begin
		fsm_d            = fsm_q;
		fsm_en           = 1'b0;
		pc_d             = pc_q;
		pc_en            = 1'b0;
		layer_reg_d      = layer_reg_q;
		fl_latch_en      = 1'b0;
		cur_fl_x_d       = cur_fl_x_q;
		cur_fl_y_d       = cur_fl_y_q;
		cur_fl_seq_d     = cur_fl_seq_q;
		cur_fl_front_d   = cur_fl_front_q;
		cur_fl_layer_d   = cur_fl_layer_q;
		cur_fl_prim_id_d = cur_fl_prim_id_q;
		cur_fl_en        = 1'b0;
		fpu_res_d        = fpu_res_q;
		fpu_res_en       = 1'b0;
		pending_fpu_d    = pending_fpu_q;
		pending_lds_d    = pending_lds_q;
		pending_amb_d    = pending_amb_q;
		pending_amb_en   = 1'b0;

		amb_d_req_s_req  = 1'b0;
		fault_s_req      = 1'b0;
		fpu_req_s_req    = 1'b0;
		lds_req_s_req    = 1'b0;
		frag_s_req       = 1'b0;

		if (p0_do_reset_q) begin
			fsm_d            = ST_IDLE;
			fsm_en           = 1'b1;
			pc_d             = 32'd0;
			pc_en            = 1'b1;
			layer_reg_d      = 12'd0;
			fl_latch_en      = 1'b1;
			cur_fl_x_d       = 16'd0;
			cur_fl_y_d       = 16'd0;
			cur_fl_seq_d     = 16'd0;
			cur_fl_front_d   = 1'b0;
			cur_fl_layer_d   = 12'd0;
			cur_fl_prim_id_d = 32'd0;
			cur_fl_en        = 1'b1;
			fpu_res_d        = 32'd0;
			fpu_res_en       = 1'b1;
			pending_fpu_d    = 1'b0;
			pending_lds_d    = 1'b0;
			pending_amb_d    = 4'd0;
			pending_amb_en   = 1'b1;
		end else if (p0_do_abort_q | p0_draining_q) begin
			pending_fpu_d = p0_next_pfpu_q;
			pending_lds_d = p0_next_plds_q;
			if (p0_pamb_dec_en_q) begin
				pending_amb_d  = p0_pamb_dec_q;
				pending_amb_en = 1'b1;
			end
			if (p0_any_pending_q) begin
				fsm_d  = ST_ABORT_DRAIN;
				fsm_en = 1'b1;
			end else begin
				fsm_d  = ST_IDLE;
				fsm_en = 1'b1;
			end
			if (p0_rst_or_abort_q | p0_drain_done_q) begin
				pc_d             = 32'd0;
				pc_en            = 1'b1;
				layer_reg_d      = 12'd0;
				fl_latch_en      = 1'b1;
				cur_fl_x_d       = 16'd0;
				cur_fl_y_d       = 16'd0;
				cur_fl_seq_d     = 16'd0;
				cur_fl_front_d   = 1'b0;
				cur_fl_layer_d   = 12'd0;
				cur_fl_prim_id_d = 32'd0;
				cur_fl_en        = 1'b1;
				fpu_res_d        = 32'd0;
				fpu_res_en       = 1'b1;
			end
		end else begin
			if (cs_fault | p0_tex_fault_q | p0_amb_err_q) begin
				fault_s_req = 1'b1;
			end
			if (p0_pamb_dec_en_q) begin
				pending_amb_d  = p0_pamb_dec_q;
				pending_amb_en = 1'b1;
			end
			case (p0_fsm_q)
			ST_IDLE: begin
				if (cs_v) begin
					pc_d  = cs_pc;
					pc_en = 1'b1;
					if (!cs_fault) begin
						amb_d_req_s_req = 1'b1;
						pending_amb_d   = p0_pamb_inc_q;
						pending_amb_en  = 1'b1;
					end
				end else if (fl_v) begin
					fsm_d            = ST_FPU_REQ;
					fsm_en           = 1'b1;
					layer_reg_d      = fl_word[43:32];
					fl_latch_en      = 1'b1;
					cur_fl_x_d       = fl_word[92:77];
					cur_fl_y_d       = fl_word[76:61];
					cur_fl_seq_d     = fl_word[60:45];
					cur_fl_front_d   = fl_word[44];
					cur_fl_layer_d   = fl_word[43:32];
					cur_fl_prim_id_d = fl_word[31:0];
					cur_fl_en        = 1'b1;
				end
			end
			ST_FPU_REQ: begin
				fpu_req_s_req = 1'b1;
				fsm_d         = ST_FPU_RSP;
				fsm_en        = 1'b1;
				pending_fpu_d = 1'b1;
			end
			ST_FPU_RSP: begin
				pending_fpu_d = p0_next_pfpu_q;
				if (p0_f_v_q) begin
					fsm_d      = ST_LDS_REQ;
					fsm_en     = 1'b1;
					fpu_res_d  = p0_fpu_res_q;
					fpu_res_en = 1'b1;
				end
			end
			ST_LDS_REQ: begin
				lds_req_s_req = 1'b1;
				fsm_d         = ST_LDS_RSP;
				fsm_en        = 1'b1;
				pending_lds_d = 1'b1;
			end
			ST_LDS_RSP: begin
				pending_lds_d = p0_next_plds_q;
				if (p0_l_v_q) begin
					fsm_d  = ST_FRAG_EXP;
					fsm_en = 1'b1;
				end
			end
			default: begin
				/* ST_FRAG_EXP */
				frag_s_req = 1'b1;
				fsm_d      = ST_IDLE;
				fsm_en     = 1'b1;
			end
			endcase
		end
	end

	/* --------------------------------------------------------------------
	 * Output handshaking & skid control
	 * ------------------------------------------------------------------ */
	wire pt_rdata_s_flop_rdy  = ~pt_rdata_out_skid_vld_q  | ~pt_rdata_out_vld_q;
	wire amb_d_req_s_flop_rdy = ~amb_d_req_out_skid_vld_q | ~amb_d_req_out_vld_q;
	wire fault_s_flop_rdy     = ~fault_out_skid_vld_q     | ~fault_out_vld_q;
	wire fpu_req_s_flop_rdy   = ~fpu_req_out_skid_vld_q   | ~fpu_req_out_vld_q;
	wire lds_req_s_flop_rdy   = ~lds_req_out_skid_vld_q   | ~lds_req_out_vld_q;
	wire frag_s_flop_rdy      = ~frag_out_skid_vld_q      | ~frag_out_vld_q;

	wire active_outputs_ready_1 =
		(amb_d_req_s_flop_rdy | amb_d_req_s_done_q | ~amb_d_req_s_req) &
		(fault_s_flop_rdy     | fault_s_done_q     | ~fault_s_req)     &
		(fpu_req_s_flop_rdy   | fpu_req_s_done_q   | ~fpu_req_s_req)   &
		(frag_s_flop_rdy      | frag_s_done_q      | ~frag_s_req)      &
		(lds_req_s_flop_rdy   | lds_req_s_done_q   | ~lds_req_s_req)   &
		(pt_rdata_s_flop_rdy  | pt_rdata_s_done_q  | ~pt_rdata_s_req);

	assign p1_stage_done = p1_inputs_valid_q & active_outputs_ready_1;

	wire pt_rdata_s_vld_buf  = p1_inputs_valid_q & pt_rdata_s_req  & ~pt_rdata_s_done_q;
	wire amb_d_req_s_vld_buf = p1_inputs_valid_q & amb_d_req_s_req & ~amb_d_req_s_done_q;
	wire fault_s_vld_buf     = p1_inputs_valid_q & fault_s_req     & ~fault_s_done_q;
	wire fpu_req_s_vld_buf   = p1_inputs_valid_q & fpu_req_s_req   & ~fpu_req_s_done_q;
	wire lds_req_s_vld_buf   = p1_inputs_valid_q & lds_req_s_req   & ~lds_req_s_done_q;
	wire frag_s_vld_buf      = p1_inputs_valid_q & frag_s_req      & ~frag_s_done_q;

	wire pt_rdata_s_load_en  = pt_rdata_s_vld_buf  & pt_rdata_s_flop_rdy;
	wire amb_d_req_s_load_en = amb_d_req_s_vld_buf & amb_d_req_s_flop_rdy;
	wire fault_s_load_en     = fault_s_vld_buf     & fault_s_flop_rdy;
	wire fpu_req_s_load_en   = fpu_req_s_vld_buf   & fpu_req_s_flop_rdy;
	wire lds_req_s_load_en   = lds_req_s_vld_buf   & lds_req_s_flop_rdy;
	wire frag_s_load_en      = frag_s_vld_buf      & frag_s_flop_rdy;

	wire pt_rdata_s_stage_done  = pt_rdata_s_req  & p1_stage_done;
	wire amb_d_req_s_stage_done = amb_d_req_s_req & p1_stage_done;
	wire fault_s_stage_done     = fault_s_req     & p1_stage_done;
	wire fpu_req_s_stage_done   = fpu_req_s_req   & p1_stage_done;
	wire lds_req_s_stage_done   = lds_req_s_req   & p1_stage_done;
	wire frag_s_stage_done      = frag_s_req      & p1_stage_done;

	/* Boundary struct pack */
	wire [31:0] pt_rdata_s_buf = {20'd0, p0_pt_is_layer_q ? layer_reg_q : 12'd0};
	wire [619:0] amb_d_req_s_buf = {
		1'b0, {8'h00, cs_pc[31:6]}, 64'd0, 512'd0, 8'd0, 1'b0
	};
	wire [3:0] fault_kind_sel =
		(~cs_fault & p0_amb_err_q) ? FAULT_AXI_ERROR : FAULT_INVALID_OP;
	wire [36:0] fault_s_buf = {
		1'b1, fault_kind_sel, cs_fault ? cs_pc : pc_q
	};
	wire [67:0]  fpu_req_s_buf = {4'h0, cur_fl_prim_id_q, 32'd0};
	wire [40:0]  lds_req_s_buf = 41'd0;
	wire [166:0] frag_aux      = {cur_fl_layer_q, 155'd0};
	wire [379:0] frag_s_buf    = {
		cur_fl_x_q, cur_fl_y_q, 4'hF, {96'd0, fpu_res_q},
		32'h0010_0000, cur_fl_seq_q, cur_fl_front_q, frag_aux
	};

	/* Input skid ready / load_en */
	wire ctrl_in_flop_rdy      = ~ctrl_in_skid_vld_q      | ~ctrl_in_vld_q;
	wire abort_in_flop_rdy     = ~abort_in_skid_vld_q     | ~abort_in_vld_q;
	wire cs_kick_in_flop_rdy   = ~cs_kick_in_skid_vld_q   | ~cs_kick_in_vld_q;
	wire vl_in_flop_rdy        = ~vl_in_skid_vld_q        | ~vl_in_vld_q;
	wire fl_in_flop_rdy        = ~fl_in_skid_vld_q        | ~fl_in_vld_q;
	wire pt_req_in_flop_rdy    = ~pt_req_in_skid_vld_q    | ~pt_req_in_vld_q;
	wire fpu_rsp_in_flop_rdy   = ~fpu_rsp_in_skid_vld_q   | ~fpu_rsp_in_vld_q;
	wire lds_rsp_in_flop_rdy   = ~lds_rsp_in_skid_vld_q   | ~lds_rsp_in_vld_q;
	wire tex_rsp_in_flop_rdy   = ~tex_rsp_in_skid_vld_q   | ~tex_rsp_in_vld_q;
	wire amb_d_rsp_in_flop_rdy = ~amb_d_rsp_in_skid_vld_q | ~amb_d_rsp_in_vld_q;

	wire ctrl_rx_done      = p0_stage_done & ctrl_rx_open_q;
	wire abort_rx_done     = p0_stage_done & abort_rx_open_q;
	wire pt_req_rx_done    = p0_stage_done & pt_req_rx_en;
	wire vl_rx_done        = p0_stage_done & vl_rx_en;
	wire fpu_rsp_rx_done   = p0_stage_done & fpu_rsp_rx_open_q;
	wire lds_rsp_rx_done   = p0_stage_done & lds_rsp_rx_open_q;
	wire tex_rsp_rx_done   = p0_stage_done & tex_rsp_rx_open_q;
	wire amb_d_rsp_rx_done = p0_stage_done & amb_d_rsp_rx_open_q;
	wire cs_kick_in_rx_done = cs_kick_in_vld_or & cs_a_rdy;
	wire cs_kick_rx_done   = p1_stage_done & cs_kick_rx_en;
	wire fl_rx_done        = p1_stage_done & fl_rx_en;

	/* --------------------------------------------------------------------
	 * Sequential registers
	 * ------------------------------------------------------------------ */
	always @(posedge clk) begin
		if (!rst_n) begin
			p1_inputs_valid_q    <= 1'b0;
			p0_fpu_res_q         <= 32'd0;
			p0_f_v_q             <= 1'b0;
			p0_l_v_q             <= 1'b0;
			p0_pamb_dec_en_q     <= 1'b0;
			p0_do_abort_q        <= 1'b0;
			p0_draining_q        <= 1'b0;
			p0_rst_or_abort_q    <= 1'b0;
			p0_tex_fault_q       <= 1'b0;
			p0_amb_err_q         <= 1'b0;
			p0_fsm_idle_q        <= 1'b0;
			p0_pamb_inc_q        <= 4'd0;
			p0_fsm_not_idle_q    <= 1'b0;
			p0_pamb_dec_q        <= 4'd0;
			p0_pamb_ge8_q        <= 1'b0;
			p0_any_pending_q     <= 1'b0;
			p0_do_reset_q        <= 1'b0;
			p0_not_reset_q       <= 1'b0;
			p0_not_abort_q       <= 1'b0;
			p0_cs_kick_allow_q   <= 1'b0;
			p0_next_pfpu_q       <= 1'b0;
			p0_next_plds_q       <= 1'b0;
			p0_pt_v_q            <= 1'b0;
			p0_not_amb_err_q     <= 1'b0;
			p0_pt_is_layer_q     <= 1'b0;
			p0_cs_kick_en_q      <= 1'b0;
			p0_fsm_q             <= ST_IDLE;
			p0_no_pending_q      <= 1'b0;
			p0_drain_done_q      <= 1'b0;

			fsm_q                <= ST_IDLE;
			pt_done_q            <= 8'h00;
			layer_reg_q          <= 12'd0;
			pc_q                 <= 32'd0;
			cur_fl_x_q           <= 16'd0;
			cur_fl_y_q           <= 16'd0;
			cur_fl_seq_q         <= 16'd0;
			cur_fl_front_q       <= 1'b0;
			cur_fl_layer_q       <= 12'd0;
			cur_fl_prim_id_q     <= 32'd0;
			fpu_res_q            <= 32'd0;
			pending_fpu_q        <= 1'b0;
			pending_lds_q        <= 1'b0;
			pending_amb_q        <= 4'd0;

			pt_done_s_done_q     <= 1'b0;
			pt_rdata_s_done_q    <= 1'b0;
			amb_d_req_s_done_q   <= 1'b0;
			fault_s_done_q       <= 1'b0;
			fpu_req_s_done_q     <= 1'b0;
			lds_req_s_done_q     <= 1'b0;
			frag_s_done_q        <= 1'b0;

			ctrl_rx_open_q       <= 1'b1;
			abort_rx_open_q      <= 1'b1;
			pt_req_rx_open_q     <= 1'b1;
			vl_rx_open_q         <= 1'b1;
			fpu_rsp_rx_open_q    <= 1'b1;
			lds_rsp_rx_open_q    <= 1'b1;
			tex_rsp_rx_open_q    <= 1'b1;
			amb_d_rsp_rx_open_q  <= 1'b1;
			cs_kick_rx_open_q    <= 1'b1;
			fl_rx_open_q         <= 1'b1;

			cs_a_vld_q           <= 1'b0;
			cs_a_pc_q            <= 32'd0;
			cs_a_wg_xy_q         <= 7'd0;
			cs_a_wg_z_q          <= 7'd0;
			cs_a_bounds_ok_q     <= 1'b0;
			cs_a_xy_hi_nz_q      <= 1'b0;
			cs_b_vld_q           <= 1'b0;
			cs_b_pc_q            <= 32'd0;
			cs_b_s0123_hi_q      <= 8'd0;
			cs_b_s456_q          <= 8'd0;
			cs_b_s45_0_q         <= 1'b0;
			cs_b_p4_0_q          <= 1'b0;
			cs_b_lo_q            <= 4'd0;
			cs_b_xy_ok_q         <= 1'b0;
			cs_c_vld_q           <= 1'b0;
			cs_c_pc_q            <= 32'd0;
			cs_c_wg_valid_q      <= 1'b0;

			ctrl_in_vld_q        <= 1'b0;
			ctrl_in_skid_vld_q   <= 1'b0;
			abort_in_vld_q       <= 1'b0;
			abort_in_skid_vld_q  <= 1'b0;
			cs_kick_in_vld_q     <= 1'b0;
			cs_kick_in_skid_vld_q <= 1'b0;
			vl_in_vld_q          <= 1'b0;
			vl_in_skid_vld_q     <= 1'b0;
			fl_in_vld_q          <= 1'b0;
			fl_in_skid_vld_q     <= 1'b0;
			pt_req_in_vld_q      <= 1'b0;
			pt_req_in_skid_vld_q <= 1'b0;
			fpu_rsp_in_vld_q     <= 1'b0;
			fpu_rsp_in_skid_vld_q <= 1'b0;
			lds_rsp_in_vld_q     <= 1'b0;
			lds_rsp_in_skid_vld_q <= 1'b0;
			tex_rsp_in_vld_q     <= 1'b0;
			tex_rsp_in_skid_vld_q <= 1'b0;
			amb_d_rsp_in_vld_q   <= 1'b0;
			amb_d_rsp_in_skid_vld_q <= 1'b0;

			pt_rdata_out_vld_q      <= 1'b0;
			pt_rdata_out_skid_vld_q <= 1'b0;
			pt_done_out_vld_q       <= 1'b0;
			pt_done_out_skid_vld_q  <= 1'b0;
			fpu_req_out_vld_q       <= 1'b0;
			fpu_req_out_skid_vld_q  <= 1'b0;
			lds_req_out_vld_q       <= 1'b0;
			lds_req_out_skid_vld_q  <= 1'b0;
			amb_d_req_out_vld_q     <= 1'b0;
			amb_d_req_out_skid_vld_q <= 1'b0;
			frag_out_vld_q          <= 1'b0;
			frag_out_skid_vld_q     <= 1'b0;
			fault_out_vld_q         <= 1'b0;
			fault_out_skid_vld_q    <= 1'b0;
		end else begin
			/* Stage 0 -> Stage 1 pipeline latch */
			if (p0_stage_done | p1_stage_done) begin
				p1_inputs_valid_q <= p0_stage_done;
			end
			if (p0_stage_done) begin
				p0_fpu_res_q         <= fpu_res;
				p0_f_v_q             <= f_v;
				p0_l_v_q             <= l_v;
				p0_pamb_dec_en_q     <= pamb_dec_en;
				p0_do_abort_q        <= do_abort;
				p0_draining_q        <= draining;
				p0_rst_or_abort_q    <= do_reset | do_abort;
				p0_tex_fault_q       <= trsp_v & trsp_fault;
				p0_amb_err_q         <= arsp_v & arsp_error;
				p0_fsm_idle_q        <= fsm_idle;
				p0_pamb_inc_q        <= pamb_inc;
				p0_fsm_not_idle_q    <= ~fsm_idle;
				p0_pamb_dec_q        <= pamb_dec;
				p0_pamb_ge8_q        <= pamb_ge8;
				p0_any_pending_q     <= any_pending;
				p0_do_reset_q        <= do_reset;
				p0_not_reset_q       <= not_reset;
				p0_not_abort_q       <= not_abort;
				p0_cs_kick_allow_q   <= cs_kick_allow;
				p0_next_pfpu_q       <= next_pfpu;
				p0_next_plds_q       <= next_plds;
				p0_pt_v_q            <= pt_v;
				p0_not_amb_err_q     <= ~(arsp_v & arsp_error);
				p0_pt_is_layer_q     <= pt_is_layer;
				p0_cs_kick_en_q      <= cs_kick_en_s0;
				p0_fsm_q             <= fsm_q;
				p0_no_pending_q      <= ~any_pending;
				p0_drain_done_q      <= drain_done_s0;
			end

			/* Architectural state */
			if (pt_done_en) begin
				pt_done_q <= pt_done_d;
			end
			if (p1_stage_done) begin
				if (fsm_en)         fsm_q            <= fsm_d;
				if (pc_en)          pc_q             <= pc_d;
				if (fl_latch_en)    layer_reg_q      <= layer_reg_d;
				if (cur_fl_en) begin
					cur_fl_x_q       <= cur_fl_x_d;
					cur_fl_y_q       <= cur_fl_y_d;
					cur_fl_seq_q     <= cur_fl_seq_d;
					cur_fl_front_q   <= cur_fl_front_d;
					cur_fl_layer_q   <= cur_fl_layer_d;
					cur_fl_prim_id_q <= cur_fl_prim_id_d;
				end
				if (fpu_res_en)     fpu_res_q        <= fpu_res_d;
				pending_fpu_q <= pending_fpu_d;
				pending_lds_q <= pending_lds_d;
				if (pending_amb_en) pending_amb_q    <= pending_amb_d;
			end

			/* Output completion trackers */
			if (pt_done_s_load_en | pt_done_s_stage_done) begin
				pt_done_s_done_q <= pt_done_s_load_en & ~pt_done_s_stage_done;
			end
			if (pt_rdata_s_load_en | pt_rdata_s_stage_done) begin
				pt_rdata_s_done_q <= pt_rdata_s_load_en & ~pt_rdata_s_stage_done;
			end
			if (amb_d_req_s_load_en | amb_d_req_s_stage_done) begin
				amb_d_req_s_done_q <= amb_d_req_s_load_en & ~amb_d_req_s_stage_done;
			end
			if (fault_s_load_en | fault_s_stage_done) begin
				fault_s_done_q <= fault_s_load_en & ~fault_s_stage_done;
			end
			if (fpu_req_s_load_en | fpu_req_s_stage_done) begin
				fpu_req_s_done_q <= fpu_req_s_load_en & ~fpu_req_s_stage_done;
			end
			if (lds_req_s_load_en | lds_req_s_stage_done) begin
				lds_req_s_done_q <= lds_req_s_load_en & ~lds_req_s_stage_done;
			end
			if (frag_s_load_en | frag_s_stage_done) begin
				frag_s_done_q <= frag_s_load_en & ~frag_s_stage_done;
			end

			/* Receive-once-per-stage-activation latches */
			if ((~p1_inputs_valid_q & ~ctrl_in_vld_or) | p0_stage_done) begin
				ctrl_rx_open_q <= p0_stage_done;
			end
			if ((~p1_inputs_valid_q & ~abort_in_vld_or) | p0_stage_done) begin
				abort_rx_open_q <= p0_stage_done;
			end
			if ((~p1_inputs_valid_q & ~pt_req_in_vld_or & no_rst_no_abort) | p0_stage_done) begin
				pt_req_rx_open_q <= p0_stage_done;
			end
			if ((~p1_inputs_valid_q & ~vl_in_vld_or & no_rst_no_abort & not_draining) |
			    p0_stage_done) begin
				vl_rx_open_q <= p0_stage_done;
			end
			if ((~p1_inputs_valid_q & ~fpu_rsp_in_vld_or) | p0_stage_done) begin
				fpu_rsp_rx_open_q <= p0_stage_done;
			end
			if ((~p1_inputs_valid_q & ~lds_rsp_in_vld_or) | p0_stage_done) begin
				lds_rsp_rx_open_q <= p0_stage_done;
			end
			if ((~p1_inputs_valid_q & ~tex_rsp_in_vld_or) | p0_stage_done) begin
				tex_rsp_rx_open_q <= p0_stage_done;
			end
			if ((~p1_inputs_valid_q & ~amb_d_rsp_in_vld_or) | p0_stage_done) begin
				amb_d_rsp_rx_open_q <= p0_stage_done;
			end
			if ((p1_inputs_valid_q & ~cs_c_vld_q & p0_cs_kick_en_q) | p1_stage_done) begin
				cs_kick_rx_open_q <= p1_stage_done;
			end
			if ((p1_inputs_valid_q & ~fl_in_vld_or & p0_not_reset_q & p0_not_abort_q &
			     p0_fsm_idle_q & ~cs_v) | p1_stage_done) begin
				fl_rx_open_q <= p1_stage_done;
			end

			/* Input skid buffers */
			if (ctrl_in_vld_q & ~ctrl_in_skid_vld_q & ~ctrl_rx_done) begin
				ctrl_in_skid_data_q <= ctrl_in_data_q;
				ctrl_in_skid_vld_q  <= 1'b1;
			end else if (ctrl_in_skid_vld_q & ctrl_rx_done) begin
				ctrl_in_skid_vld_q  <= 1'b0;
			end
			if (ctrl_in_flop_rdy) begin
				ctrl_in_data_q <= _ctrl_r;
				ctrl_in_vld_q  <= _ctrl_r_vld;
			end

			if (abort_in_vld_q & ~abort_in_skid_vld_q & ~abort_rx_done) begin
				abort_in_skid_data_q <= abort_in_data_q;
				abort_in_skid_vld_q  <= 1'b1;
			end else if (abort_in_skid_vld_q & abort_rx_done) begin
				abort_in_skid_vld_q  <= 1'b0;
			end
			if (abort_in_flop_rdy) begin
				abort_in_data_q <= _abort_r;
				abort_in_vld_q  <= _abort_r_vld;
			end

			/* cs_kick 3-stage validation pipeline */
			if (cs_a_rdy) begin
				cs_a_vld_q <= cs_kick_in_vld_or;
				if (cs_kick_in_vld_or) begin
					cs_a_pc_q        <= cs_a_pc_in;
					cs_a_wg_xy_q     <= wg_xy[6:0];
					cs_a_wg_z_q      <= cs_a_wg_z[6:0];
					cs_a_bounds_ok_q <= cs_a_bounds_ok;
					cs_a_xy_hi_nz_q  <= cs_a_xy_hi_nz;
				end
			end
			if (cs_b_rdy) begin
				cs_b_vld_q <= cs_a_vld_q;
				if (cs_a_vld_q) begin
					cs_b_pc_q       <= cs_a_pc_q;
					cs_b_s0123_hi_q <= xyz_s0123[9:2];
					cs_b_s456_q     <= xyz_s456;
					cs_b_s45_0_q    <= xyz_s45[0];
					cs_b_p4_0_q     <= xyz_p4[0];
					cs_b_lo_q       <= {xyz_s0123[1:0], xyz_s01[0], xyz_p0[0]};
					cs_b_xy_ok_q    <= cs_b_xy_ok;
				end
			end
			if (cs_c_vld_q) begin
				if (cs_kick_rx_done) begin
					cs_c_vld_q <= 1'b0;
				end
			end else if (cs_b_vld_q) begin
				cs_c_vld_q      <= 1'b1;
				cs_c_pc_q       <= cs_b_pc_q;
				cs_c_wg_valid_q <= cs_c_wg_valid;
			end

			if (cs_kick_in_vld_q & ~cs_kick_in_skid_vld_q & ~cs_kick_in_rx_done) begin
				cs_kick_in_skid_data_q <= cs_kick_in_data_q;
				cs_kick_in_skid_vld_q  <= 1'b1;
			end else if (cs_kick_in_skid_vld_q & cs_kick_in_rx_done) begin
				cs_kick_in_skid_vld_q  <= 1'b0;
			end
			if (cs_kick_in_flop_rdy) begin
				cs_kick_in_data_q <= _cs_kick_r;
				cs_kick_in_vld_q  <= _cs_kick_r_vld;
			end

			if (vl_in_vld_q & ~vl_in_skid_vld_q & ~vl_rx_done) begin
				vl_in_skid_data_q <= vl_in_data_q;
				vl_in_skid_vld_q  <= 1'b1;
			end else if (vl_in_skid_vld_q & vl_rx_done) begin
				vl_in_skid_vld_q  <= 1'b0;
			end
			if (vl_in_flop_rdy) begin
				vl_in_data_q <= _vl_r;
				vl_in_vld_q  <= _vl_r_vld;
			end

			if (fl_in_vld_q & ~fl_in_skid_vld_q & ~fl_rx_done) begin
				fl_in_skid_data_q <= fl_in_data_q;
				fl_in_skid_vld_q  <= 1'b1;
			end else if (fl_in_skid_vld_q & fl_rx_done) begin
				fl_in_skid_vld_q  <= 1'b0;
			end
			if (fl_in_flop_rdy) begin
				fl_in_data_q <= _fl_r;
				fl_in_vld_q  <= _fl_r_vld;
			end

			if (pt_req_in_vld_q & ~pt_req_in_skid_vld_q & ~pt_req_rx_done) begin
				pt_req_in_skid_data_q <= pt_req_in_data_q;
				pt_req_in_skid_vld_q  <= 1'b1;
			end else if (pt_req_in_skid_vld_q & pt_req_rx_done) begin
				pt_req_in_skid_vld_q  <= 1'b0;
			end
			if (pt_req_in_flop_rdy) begin
				pt_req_in_data_q <= _pt_req_r;
				pt_req_in_vld_q  <= _pt_req_r_vld;
			end

			if (fpu_rsp_in_vld_q & ~fpu_rsp_in_skid_vld_q & ~fpu_rsp_rx_done) begin
				fpu_rsp_in_skid_data_q <= fpu_rsp_in_data_q;
				fpu_rsp_in_skid_vld_q  <= 1'b1;
			end else if (fpu_rsp_in_skid_vld_q & fpu_rsp_rx_done) begin
				fpu_rsp_in_skid_vld_q  <= 1'b0;
			end
			if (fpu_rsp_in_flop_rdy) begin
				fpu_rsp_in_data_q <= _fpu_rsp_r;
				fpu_rsp_in_vld_q  <= _fpu_rsp_r_vld;
			end

			if (lds_rsp_in_vld_q & ~lds_rsp_in_skid_vld_q & ~lds_rsp_rx_done) begin
				lds_rsp_in_skid_data_q <= lds_rsp_in_data_q;
				lds_rsp_in_skid_vld_q  <= 1'b1;
			end else if (lds_rsp_in_skid_vld_q & lds_rsp_rx_done) begin
				lds_rsp_in_skid_vld_q  <= 1'b0;
			end
			if (lds_rsp_in_flop_rdy) begin
				lds_rsp_in_data_q <= _lds_rsp_r;
				lds_rsp_in_vld_q  <= _lds_rsp_r_vld;
			end

			if (tex_rsp_in_vld_q & ~tex_rsp_in_skid_vld_q & ~tex_rsp_rx_done) begin
				tex_rsp_in_skid_data_q <= tex_rsp_in_data_q;
				tex_rsp_in_skid_vld_q  <= 1'b1;
			end else if (tex_rsp_in_skid_vld_q & tex_rsp_rx_done) begin
				tex_rsp_in_skid_vld_q  <= 1'b0;
			end
			if (tex_rsp_in_flop_rdy) begin
				tex_rsp_in_data_q <= _tex_rsp_r;
				tex_rsp_in_vld_q  <= _tex_rsp_r_vld;
			end

			if (amb_d_rsp_in_vld_q & ~amb_d_rsp_in_skid_vld_q & ~amb_d_rsp_rx_done) begin
				amb_d_rsp_in_skid_data_q <= amb_d_rsp_in_data_q;
				amb_d_rsp_in_skid_vld_q  <= 1'b1;
			end else if (amb_d_rsp_in_skid_vld_q & amb_d_rsp_rx_done) begin
				amb_d_rsp_in_skid_vld_q  <= 1'b0;
			end
			if (amb_d_rsp_in_flop_rdy) begin
				amb_d_rsp_in_data_q <= _amb_d_rsp_r;
				amb_d_rsp_in_vld_q  <= _amb_d_rsp_r_vld;
			end

			/* Output skid buffers */
			if (pt_rdata_out_vld_q & ~pt_rdata_out_skid_vld_q & ~_pt_rdata_s_rdy) begin
				pt_rdata_out_skid_data_q <= pt_rdata_out_data_q;
				pt_rdata_out_skid_vld_q  <= 1'b1;
			end else if (pt_rdata_out_skid_vld_q & _pt_rdata_s_rdy) begin
				pt_rdata_out_skid_vld_q  <= 1'b0;
			end
			if (pt_rdata_s_flop_rdy) begin
				pt_rdata_out_data_q <= pt_rdata_s_buf;
				pt_rdata_out_vld_q  <= pt_rdata_s_vld_buf;
			end

			if (pt_done_out_vld_q & ~pt_done_out_skid_vld_q & ~_pt_done_s_rdy) begin
				pt_done_out_skid_data_q <= pt_done_out_data_q;
				pt_done_out_skid_vld_q  <= 1'b1;
			end else if (pt_done_out_skid_vld_q & _pt_done_s_rdy) begin
				pt_done_out_skid_vld_q  <= 1'b0;
			end
			if (pt_done_s_flop_rdy) begin
				pt_done_out_data_q <= next_pt_done;
				pt_done_out_vld_q  <= pt_done_s_vld_buf;
			end

			if (fpu_req_out_vld_q & ~fpu_req_out_skid_vld_q & ~_fpu_req_s_rdy) begin
				fpu_req_out_skid_data_q <= fpu_req_out_data_q;
				fpu_req_out_skid_vld_q  <= 1'b1;
			end else if (fpu_req_out_skid_vld_q & _fpu_req_s_rdy) begin
				fpu_req_out_skid_vld_q  <= 1'b0;
			end
			if (fpu_req_s_flop_rdy) begin
				fpu_req_out_data_q <= fpu_req_s_buf;
				fpu_req_out_vld_q  <= fpu_req_s_vld_buf;
			end

			if (lds_req_out_vld_q & ~lds_req_out_skid_vld_q & ~_lds_req_s_rdy) begin
				lds_req_out_skid_data_q <= lds_req_out_data_q;
				lds_req_out_skid_vld_q  <= 1'b1;
			end else if (lds_req_out_skid_vld_q & _lds_req_s_rdy) begin
				lds_req_out_skid_vld_q  <= 1'b0;
			end
			if (lds_req_s_flop_rdy) begin
				lds_req_out_data_q <= lds_req_s_buf;
				lds_req_out_vld_q  <= lds_req_s_vld_buf;
			end

			if (amb_d_req_out_vld_q & ~amb_d_req_out_skid_vld_q & ~_amb_d_req_s_rdy) begin
				amb_d_req_out_skid_data_q <= amb_d_req_out_data_q;
				amb_d_req_out_skid_vld_q  <= 1'b1;
			end else if (amb_d_req_out_skid_vld_q & _amb_d_req_s_rdy) begin
				amb_d_req_out_skid_vld_q  <= 1'b0;
			end
			if (amb_d_req_s_flop_rdy) begin
				amb_d_req_out_data_q <= amb_d_req_s_buf;
				amb_d_req_out_vld_q  <= amb_d_req_s_vld_buf;
			end

			if (frag_out_vld_q & ~frag_out_skid_vld_q & ~_frag_s_rdy) begin
				frag_out_skid_data_q <= frag_out_data_q;
				frag_out_skid_vld_q  <= 1'b1;
			end else if (frag_out_skid_vld_q & _frag_s_rdy) begin
				frag_out_skid_vld_q  <= 1'b0;
			end
			if (frag_s_flop_rdy) begin
				frag_out_data_q <= frag_s_buf;
				frag_out_vld_q  <= frag_s_vld_buf;
			end

			if (fault_out_vld_q & ~fault_out_skid_vld_q & ~_fault_s_rdy) begin
				fault_out_skid_data_q <= fault_out_data_q;
				fault_out_skid_vld_q  <= 1'b1;
			end else if (fault_out_skid_vld_q & _fault_s_rdy) begin
				fault_out_skid_vld_q  <= 1'b0;
			end
			if (fault_s_flop_rdy) begin
				fault_out_data_q <= fault_s_buf;
				fault_out_vld_q  <= fault_s_vld_buf;
			end
		end
	end

	/* --------------------------------------------------------------------
	 * Output assignments
	 * ------------------------------------------------------------------ */
	assign _ctrl_r_rdy      = ctrl_in_flop_rdy;
	assign _abort_r_rdy     = abort_in_flop_rdy;
	assign _cs_kick_r_rdy   = cs_kick_in_flop_rdy;
	assign _vl_r_rdy        = vl_in_flop_rdy;
	assign _fl_r_rdy        = fl_in_flop_rdy;
	assign _pt_req_r_rdy    = pt_req_in_flop_rdy;
	assign _fpu_rsp_r_rdy   = fpu_rsp_in_flop_rdy;
	assign _lds_rsp_r_rdy   = lds_rsp_in_flop_rdy;
	assign _tex_rsp_r_rdy   = tex_rsp_in_flop_rdy;
	assign _amb_d_rsp_r_rdy = amb_d_rsp_in_flop_rdy;

	assign _pt_rdata_s =
		pt_rdata_out_skid_vld_q ? pt_rdata_out_skid_data_q : pt_rdata_out_data_q;
	assign _pt_rdata_s_vld = pt_rdata_out_vld_q | pt_rdata_out_skid_vld_q;

	assign _pt_done_s =
		pt_done_out_skid_vld_q ? pt_done_out_skid_data_q : pt_done_out_data_q;
	assign _pt_done_s_vld = pt_done_out_vld_q | pt_done_out_skid_vld_q;

	assign _fpu_req_s =
		fpu_req_out_skid_vld_q ? fpu_req_out_skid_data_q : fpu_req_out_data_q;
	assign _fpu_req_s_vld = fpu_req_out_vld_q | fpu_req_out_skid_vld_q;

	assign _lds_req_s =
		lds_req_out_skid_vld_q ? lds_req_out_skid_data_q : lds_req_out_data_q;
	assign _lds_req_s_vld = lds_req_out_vld_q | lds_req_out_skid_vld_q;

	assign _tex_req_s     = 439'd0;
	assign _tex_req_s_vld = 1'b1;

	assign _amb_d_req_s =
		amb_d_req_out_skid_vld_q ? amb_d_req_out_skid_data_q : amb_d_req_out_data_q;
	assign _amb_d_req_s_vld = amb_d_req_out_vld_q | amb_d_req_out_skid_vld_q;

	assign _frag_s =
		frag_out_skid_vld_q ? frag_out_skid_data_q : frag_out_data_q;
	assign _frag_s_vld = frag_out_vld_q | frag_out_skid_vld_q;

	assign _fault_s =
		fault_out_skid_vld_q ? fault_out_skid_data_q : fault_out_data_q;
	assign _fault_s_vld = fault_out_vld_q | fault_out_skid_vld_q;

	wire unused_ok = &{
		1'b0,
		_tex_req_s_rdy,
		lds_rsp_in_sel,
		vl_vtx_slot[4:0],
		p0_fsm_not_idle_q,
		p0_pamb_ge8_q,
		p0_cs_kick_allow_q,
		p0_not_amb_err_q,
		p0_no_pending_q,
		ctrl_word[51:1],
		vl_word[42:41],
		vl_word[32:1],
		pt_req_word_raw[14:7],
		trsp_word[514:1],
		arsp_word[522:2],
		arsp_word[0],
		cs_kick_in_sel[253:62],
		cs_a_wg_x[9:7],
		cs_a_wg_y[9:7],
		cs_a_wg_z[9:7],
		wg_xyz[13:7]
	};
endmodule

`default_nettype wire
