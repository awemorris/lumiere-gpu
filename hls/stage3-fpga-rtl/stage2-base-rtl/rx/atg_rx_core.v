/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_core: Rasterizer core (Stage 2 HR-refactored Base RTL, Verilog-2005).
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
 *   mul_req_s [63:0] (RxMulReq):
 *     [63:32] a (s32), [31:0] b (s32)
 *   mul_rsp_r [63:0] (s64):
 *     [63:0] product (s64)
 *   ord_s [23:0] (OrdAlloc):
 *     [23:8] seq, [7:0] draw_id
 *   fl_s [92:0] (FragLaunch):
 *     [92:77] x, [76:61] y, [60:45] seq, [44] front, [43:32] layer, [31:0] prim_id
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_core (
	input  wire        clk,
	input  wire        rst_n,
	input  wire [51:0] ctrl_r,
	input  wire        ctrl_r_vld,
	output wire        ctrl_r_rdy,
	input  wire [26:0] prim_r,
	input  wire        prim_r_vld,
	output wire        prim_r_rdy,
	input  wire        abort_r,
	input  wire        abort_r_vld,
	output wire        abort_r_rdy,
	output wire [14:0] pt_req_s,
	output wire        pt_req_s_vld,
	input  wire        pt_req_s_rdy,
	input  wire [31:0] pt_rdata_r,
	input  wire        pt_rdata_r_vld,
	output wire        pt_rdata_r_rdy,
	output wire [63:0] mul_req_s,
	output wire        mul_req_s_vld,
	input  wire        mul_req_s_rdy,
	input  wire [63:0] mul_rsp_r,
	input  wire        mul_rsp_r_vld,
	output wire        mul_rsp_r_rdy,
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
	localparam [2:0] ST_IDLE        = 3'd0;
	localparam [2:0] ST_PT_REQ      = 3'd1;
	localparam [2:0] ST_PT_RSP      = 3'd2;
	localparam [2:0] ST_MUL_REQ     = 3'd3;
	localparam [2:0] ST_MUL_RSP     = 3'd4;
	localparam [2:0] ST_ABORT_DRAIN = 3'd5;

	localparam signed [15:0] GB_MIN = -16'sd2048;
	localparam signed [15:0] GB_MAX =  16'sd2047;

	/* --------------------------------------------------------------------
	 * Input skid buffers (ctrl_r, prim_r, abort_r, pt_rdata_r, mul_rsp_r)
	 * ------------------------------------------------------------------ */
	reg  [51:0] ctrl_in_data_q,     ctrl_in_skid_data_q;
	reg         ctrl_in_vld_q,      ctrl_in_skid_vld_q;
	reg  [26:0] prim_in_data_q,     prim_in_skid_data_q;
	reg         prim_in_vld_q,      prim_in_skid_vld_q;
	reg         abort_in_data_q,    abort_in_skid_data_q;
	reg         abort_in_vld_q,     abort_in_skid_vld_q;
	reg  [31:0] pt_rdata_in_data_q, pt_rdata_in_skid_data_q;
	reg         pt_rdata_in_vld_q,  pt_rdata_in_skid_vld_q;
	reg  [63:0] mul_rsp_in_data_q,  mul_rsp_in_skid_data_q;
	reg         mul_rsp_in_vld_q,   mul_rsp_in_skid_vld_q;

	/* Receive-once-per-stage-activation latches */
	reg         ctrl_rx_open_q;
	reg         abort_rx_open_q;
	reg         pt_rdata_rx_open_q;
	reg         prim_rx_open_q;
	reg         mul_rsp_rx_open_q;

	/* Stage 0 -> Stage 1 pipeline registers */
	reg         p1_inputs_valid_q;
	reg         p0_ctrl_v_q;
	reg         p0_pt_r_v_q;
	reg         p0_ctrl_core_rst_n_q;
	reg         p0_abort_active_q;
	reg  [15:0] p0_qy_q;
	reg  [15:0] p0_qx_q;
	reg         p0_abort_inactive_n_q;

	/* Architectural FSM and datapath state */
	reg  [2:0]  fsm_q;
	reg  [7:0]  prim_vtx0_q;
	reg         prim_last_q;
	reg  [15:0] qx_q;
	reg  [15:0] qy_q;
	reg  [15:0] seq_cnt_q;
	reg  [31:0] prim_id_q;
	reg         pending_pt_q;
	reg         pending_mul_q;

	/* Output send completion trackers */
	reg         busy_s_done_q;
	reg         fl_s_done_q;
	reg         mul_req_s_done_q;
	reg         ord_s_done_q;
	reg         pt_req_s_done_q;

	/* Output skid buffers (pt_req_s, mul_req_s, ord_s, fl_s, busy_s) */
	reg  [14:0] pt_req_out_data_q,  pt_req_out_skid_data_q;
	reg         pt_req_out_vld_q,   pt_req_out_skid_vld_q;
	reg  [63:0] mul_req_out_data_q, mul_req_out_skid_data_q;
	reg         mul_req_out_vld_q,  mul_req_out_skid_vld_q;
	reg  [23:0] ord_out_data_q,     ord_out_skid_data_q;
	reg         ord_out_vld_q,      ord_out_skid_vld_q;
	reg  [92:0] fl_out_data_q,      fl_out_skid_data_q;
	reg         fl_out_vld_q,       fl_out_skid_vld_q;
	reg         busy_out_data_q,    busy_out_skid_data_q;
	reg         busy_out_vld_q,     busy_out_skid_vld_q;

	/* --------------------------------------------------------------------
	 * Stage 0: Input selection & boundary struct unpack
	 * ------------------------------------------------------------------ */
	wire        p1_stage_done;
	wire        stage0_rdy = ~p1_inputs_valid_q | p1_stage_done;

	wire        ctrl_in_vld_or     = ctrl_in_vld_q     | ctrl_in_skid_vld_q;
	wire        abort_in_vld_or    = abort_in_vld_q    | abort_in_skid_vld_q;
	wire        pt_rdata_in_vld_or = pt_rdata_in_vld_q | pt_rdata_in_skid_vld_q;
	wire        prim_in_vld_or     = prim_in_vld_q     | prim_in_skid_vld_q;
	wire        mul_rsp_in_vld_or  = mul_rsp_in_vld_q  | mul_rsp_in_skid_vld_q;

	wire [51:0] ctrl_in_sel =
		ctrl_in_skid_vld_q ? ctrl_in_skid_data_q : ctrl_in_data_q;
	wire        abort_in_sel =
		abort_in_skid_vld_q ? abort_in_skid_data_q : abort_in_data_q;
	wire [31:0] pt_rdata_in_sel =
		pt_rdata_in_skid_vld_q ? pt_rdata_in_skid_data_q : pt_rdata_in_data_q;
	wire [26:0] prim_in_sel =
		prim_in_skid_vld_q ? prim_in_skid_data_q : prim_in_data_q;
	wire [63:0] mul_rsp_in_sel  = mul_rsp_in_skid_vld_q  ? mul_rsp_in_skid_data_q  : mul_rsp_in_data_q;

	wire        ctrl_v      = ctrl_in_vld_or     & ctrl_rx_open_q;
	wire        abort_v     = abort_in_vld_or    & abort_rx_open_q;
	wire        pt_r_v      = pt_rdata_in_vld_or & pt_rdata_rx_open_q;

	wire [51:0] ctrl_word   = ctrl_v  ? ctrl_in_sel     : 52'd0;
	wire        abort_bit   = abort_v ? abort_in_sel    : 1'b0;
	wire [31:0] pt_raw      = pt_r_v  ? pt_rdata_in_sel : 32'd0;

	/* Boundary struct unpack */
	wire        ctrl_core_rst_n  = ctrl_word[0];
	wire        abort_active     = abort_v & abort_bit;
	wire [15:0] pt_qy            = pt_raw[31:16];
	wire [15:0] pt_qx            = pt_raw[15:0];
	wire        abort_inactive_n = ~abort_active;

	/* --------------------------------------------------------------------
	 * Stage 1: Combinational FSM & datapath
	 * ------------------------------------------------------------------ */
	wire        sw_rst_req     = p0_ctrl_v_q & ~p0_ctrl_core_rst_n_q;
	wire        no_sw_rst      = ~sw_rst_req;
	wire        abort_or_drain = p0_abort_active_q | (fsm_q == ST_ABORT_DRAIN);

	wire        m_v            = mul_rsp_in_vld_or & mul_rsp_rx_open_q;
	wire        next_ppt       = pending_pt_q  & ~p0_pt_r_v_q;
	wire        next_pmul      = pending_mul_q & ~m_v;
	wire        any_pending    = next_ppt | next_pmul;

	wire        idle_prim_en   = no_sw_rst & p0_abort_inactive_n_q & (fsm_q == ST_IDLE);
	wire        prim_rx_gate   = idle_prim_en & prim_rx_open_q;
	wire        prim_v         = prim_in_vld_or & prim_rx_gate;
	wire [26:0] prim_word      = prim_v ? prim_in_sel : 27'd0;
	wire [7:0]  prim_vtx0      = prim_word[26:19];
	wire        prim_last      = prim_word[0];

	wire in_guard_band =
		($signed(p0_qx_q) >= GB_MIN) && ($signed(p0_qx_q) <= GB_MAX) &&
		($signed(p0_qy_q) >= GB_MIN) && ($signed(p0_qy_q) <= GB_MAX);

	/* Arithmetic via hw_add (arith-lint = 0) */
	wire [15:0] seq_cnt_inc;
	wire [31:0] prim_id_inc;
	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(16)) u_seq_cnt_add (
		.a(seq_cnt_q), .b(16'h0001), .ci(1'b0), .s(seq_cnt_inc), .co()
	);
	hw_add #(.W(32)) u_prim_id_add (
		.a(prim_id_q), .b(32'h0000_0001), .ci(1'b0), .s(prim_id_inc), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	reg  [2:0]  fsm_d;
	reg         fsm_en;
	reg  [7:0]  prim_vtx0_d;
	reg         prim_vtx0_en;
	reg         prim_last_d;
	reg  [15:0] qx_d;
	reg  [15:0] qy_d;
	reg         qxy_en;
	reg  [15:0] seq_cnt_d;
	reg         seq_cnt_en;
	reg  [31:0] prim_id_d;
	reg         prim_id_en;
	reg         pending_pt_d;
	reg         pending_mul_d;

	reg         busy_s_req;
	reg         busy_s_val;
	reg         pt_req_s_req;
	reg         mul_req_s_req;
	reg         ord_s_req;
	reg         fl_s_req;

	always @(*) begin
		fsm_d         = fsm_q;
		fsm_en        = 1'b0;
		prim_vtx0_d   = prim_vtx0_q;
		prim_vtx0_en  = 1'b0;
		prim_last_d   = prim_last_q;
		qx_d          = qx_q;
		qy_d          = qy_q;
		qxy_en        = 1'b0;
		seq_cnt_d     = seq_cnt_q;
		seq_cnt_en    = 1'b0;
		prim_id_d     = prim_id_q;
		prim_id_en    = 1'b0;
		pending_pt_d  = pending_pt_q;
		pending_mul_d = pending_mul_q;

		busy_s_req    = 1'b0;
		busy_s_val    = 1'b0;
		pt_req_s_req  = 1'b0;
		mul_req_s_req = 1'b0;
		ord_s_req     = 1'b0;
		fl_s_req      = 1'b0;

		if (sw_rst_req) begin
			if (fsm_q != ST_IDLE) begin
				busy_s_req = 1'b1;
				busy_s_val = 1'b0;
			end
			fsm_d         = ST_IDLE;
			fsm_en        = 1'b1;
			prim_vtx0_d   = 8'h00;
			prim_vtx0_en  = 1'b1;
			prim_last_d   = 1'b0;
			qx_d          = 16'h0000;
			qy_d          = 16'h0000;
			qxy_en        = 1'b1;
			seq_cnt_d     = 16'h0000;
			seq_cnt_en    = 1'b1;
			prim_id_d     = 32'h0000_0000;
			prim_id_en    = 1'b1;
			pending_pt_d  = 1'b0;
			pending_mul_d = 1'b0;
		end else if (abort_or_drain) begin
			pending_pt_d  = next_ppt;
			pending_mul_d = next_pmul;
			if (!any_pending) begin
				if (fsm_q != ST_IDLE) begin
					busy_s_req = 1'b1;
					busy_s_val = 1'b0;
				end
				fsm_d        = ST_IDLE;
				fsm_en       = 1'b1;
				prim_vtx0_d  = 8'h00;
				prim_vtx0_en = 1'b1;
				prim_last_d  = 1'b0;
				qx_d         = 16'h0000;
				qy_d         = 16'h0000;
				qxy_en       = 1'b1;
				seq_cnt_d    = 16'h0000;
				seq_cnt_en   = 1'b1;
				prim_id_d    = 32'h0000_0000;
				prim_id_en   = 1'b1;
			end else begin
				fsm_d  = ST_ABORT_DRAIN;
				fsm_en = 1'b1;
			end
		end else begin
			case (fsm_q)
			ST_IDLE: begin
				if (prim_v) begin
					busy_s_req   = 1'b1;
					busy_s_val   = 1'b1;
					fsm_d        = ST_PT_REQ;
					fsm_en       = 1'b1;
					prim_vtx0_d  = prim_vtx0;
					prim_vtx0_en = 1'b1;
					prim_last_d  = prim_last;
				end
			end
			ST_PT_REQ: begin
				pt_req_s_req = 1'b1;
				fsm_d        = ST_PT_RSP;
				fsm_en       = 1'b1;
				pending_pt_d = 1'b1;
			end
			ST_PT_RSP: begin
				if (p0_pt_r_v_q) begin
					pending_pt_d = 1'b0;
					if (in_guard_band) begin
						fsm_d  = ST_MUL_REQ;
						fsm_en = 1'b1;
						qx_d   = p0_qx_q;
						qy_d   = p0_qy_q;
						qxy_en = 1'b1;
					end else begin
						busy_s_req = 1'b1;
						busy_s_val = 1'b0;
						fsm_d      = ST_IDLE;
						fsm_en     = 1'b1;
						prim_id_d  = prim_last_q ? 32'h0000_0000 : prim_id_inc;
						prim_id_en = 1'b1;
					end
				end
			end
			ST_MUL_REQ: begin
				mul_req_s_req = 1'b1;
				fsm_d         = ST_MUL_RSP;
				fsm_en        = 1'b1;
				pending_mul_d = 1'b1;
			end
			ST_MUL_RSP: begin
				if (m_v) begin
					pending_mul_d = 1'b0;
					ord_s_req     = 1'b1;
					fl_s_req      = 1'b1;
					busy_s_req    = 1'b1;
					busy_s_val    = 1'b0;
					fsm_d         = ST_IDLE;
					fsm_en        = 1'b1;
					seq_cnt_d     = seq_cnt_inc;
					seq_cnt_en    = 1'b1;
					prim_id_d     = prim_last_q ? 32'h0000_0000 : prim_id_inc;
					prim_id_en    = 1'b1;
				end
			end
			default: ;
			endcase
		end
	end

	/* --------------------------------------------------------------------
	 * Output handshaking & skid control
	 * ------------------------------------------------------------------ */
	wire busy_s_flop_rdy    = ~busy_out_skid_vld_q    | ~busy_out_vld_q;
	wire fl_s_flop_rdy      = ~fl_out_skid_vld_q      | ~fl_out_vld_q;
	wire mul_req_s_flop_rdy = ~mul_req_out_skid_vld_q | ~mul_req_out_vld_q;
	wire ord_s_flop_rdy     = ~ord_out_skid_vld_q     | ~ord_out_vld_q;
	wire pt_req_s_flop_rdy  = ~pt_req_out_skid_vld_q  | ~pt_req_out_vld_q;

	wire active_outputs_ready =
		(busy_s_flop_rdy    | busy_s_done_q    | ~busy_s_req)    &
		(fl_s_flop_rdy      | fl_s_done_q      | ~fl_s_req)      &
		(mul_req_s_flop_rdy | mul_req_s_done_q | ~mul_req_s_req) &
		(ord_s_flop_rdy     | ord_s_done_q     | ~ord_s_req)     &
		(pt_req_s_flop_rdy  | pt_req_s_done_q  | ~pt_req_s_req);

	assign p1_stage_done = p1_inputs_valid_q & active_outputs_ready;

	wire busy_s_vld_buf    = p1_inputs_valid_q & busy_s_req    & ~busy_s_done_q;
	wire fl_s_vld_buf      = p1_inputs_valid_q & fl_s_req      & ~fl_s_done_q;
	wire mul_req_s_vld_buf = p1_inputs_valid_q & mul_req_s_req & ~mul_req_s_done_q;
	wire ord_s_vld_buf     = p1_inputs_valid_q & ord_s_req     & ~ord_s_done_q;
	wire pt_req_s_vld_buf  = p1_inputs_valid_q & pt_req_s_req  & ~pt_req_s_done_q;

	wire busy_s_load_en    = busy_s_vld_buf    & busy_s_flop_rdy;
	wire fl_s_load_en      = fl_s_vld_buf      & fl_s_flop_rdy;
	wire mul_req_s_load_en = mul_req_s_vld_buf & mul_req_s_flop_rdy;
	wire ord_s_load_en     = ord_s_vld_buf     & ord_s_flop_rdy;
	wire pt_req_s_load_en  = pt_req_s_vld_buf  & pt_req_s_flop_rdy;

	wire busy_s_stage_done    = busy_s_req    & p1_stage_done;
	wire fl_s_stage_done      = fl_s_req      & p1_stage_done;
	wire mul_req_s_stage_done = mul_req_s_req & p1_stage_done;
	wire ord_s_stage_done     = ord_s_req     & p1_stage_done;
	wire pt_req_s_stage_done  = pt_req_s_req  & p1_stage_done;

	/* Boundary struct pack */
	wire [14:0] pt_req_s_buf  = {prim_vtx0_q, 7'h00};
	wire [63:0] mul_req_s_buf = {{{16{qx_q[15]}}, qx_q}, {{16{qy_q[15]}}, qy_q}};
	wire [23:0] ord_s_buf     = {seq_cnt_q, 8'h00};
	wire [92:0] fl_s_buf      = {qx_q, qy_q, seq_cnt_q, 1'b1, 12'h000, prim_id_q};

	/* Input consumption strobes */
	wire abort_consumed    = stage0_rdy    & abort_rx_open_q;
	wire ctrl_consumed     = stage0_rdy    & ctrl_rx_open_q;
	wire pt_rdata_consumed = stage0_rdy    & pt_rdata_rx_open_q;
	wire prim_consumed     = p1_stage_done & prim_rx_gate;
	wire mul_rsp_consumed  = p1_stage_done & mul_rsp_rx_open_q;

	/* Input skid control */
	wire abort_flop_rdy    = ~abort_in_skid_vld_q    | ~abort_in_vld_q;
	wire ctrl_flop_rdy     = ~ctrl_in_skid_vld_q     | ~ctrl_in_vld_q;
	wire pt_rdata_flop_rdy = ~pt_rdata_in_skid_vld_q | ~pt_rdata_in_vld_q;
	wire prim_flop_rdy     = ~prim_in_skid_vld_q     | ~prim_in_vld_q;
	wire mul_rsp_flop_rdy  = ~mul_rsp_in_skid_vld_q  | ~mul_rsp_in_vld_q;

	wire abort_load_en     = abort_r_vld    & abort_flop_rdy;
	wire ctrl_load_en      = ctrl_r_vld     & ctrl_flop_rdy;
	wire pt_rdata_load_en  = pt_rdata_r_vld & pt_rdata_flop_rdy;
	wire prim_load_en      = prim_r_vld     & prim_flop_rdy;
	wire mul_rsp_load_en   = mul_rsp_r_vld  & mul_rsp_flop_rdy;

	wire abort_skid_data_en    = abort_in_vld_q    & ~abort_in_skid_vld_q    & ~abort_consumed;
	wire ctrl_skid_data_en     = ctrl_in_vld_q     & ~ctrl_in_skid_vld_q     & ~ctrl_consumed;
	wire pt_rdata_skid_data_en = pt_rdata_in_vld_q & ~pt_rdata_in_skid_vld_q & ~pt_rdata_consumed;
	wire prim_skid_data_en     = prim_in_vld_q     & ~prim_in_skid_vld_q     & ~prim_consumed;
	wire mul_rsp_skid_data_en  = mul_rsp_in_vld_q  & ~mul_rsp_in_skid_vld_q  & ~mul_rsp_consumed;

	wire abort_skid_vld_en    = abort_skid_data_en    | (abort_in_skid_vld_q    & abort_consumed);
	wire ctrl_skid_vld_en     = ctrl_skid_data_en     | (ctrl_in_skid_vld_q     & ctrl_consumed);
	wire pt_rdata_skid_vld_en =
		pt_rdata_skid_data_en | (pt_rdata_in_skid_vld_q & pt_rdata_consumed);
	wire prim_skid_vld_en     = prim_skid_data_en     | (prim_in_skid_vld_q     & prim_consumed);
	wire mul_rsp_skid_vld_en  = mul_rsp_skid_data_en  | (mul_rsp_in_skid_vld_q  & mul_rsp_consumed);

	/* Output skid control */
	wire busy_skid_data_en    = busy_out_vld_q    & ~busy_out_skid_vld_q    & ~busy_s_rdy;
	wire fl_skid_data_en      = fl_out_vld_q      & ~fl_out_skid_vld_q      & ~fl_s_rdy;
	wire mul_req_skid_data_en = mul_req_out_vld_q & ~mul_req_out_skid_vld_q & ~mul_req_s_rdy;
	wire ord_skid_data_en     = ord_out_vld_q     & ~ord_out_skid_vld_q     & ~ord_s_rdy;
	wire pt_req_skid_data_en  = pt_req_out_vld_q  & ~pt_req_out_skid_vld_q  & ~pt_req_s_rdy;

	wire busy_skid_vld_en    = busy_skid_data_en    | (busy_out_skid_vld_q    & busy_s_rdy);
	wire fl_skid_vld_en      = fl_skid_data_en      | (fl_out_skid_vld_q      & fl_s_rdy);
	wire mul_req_skid_vld_en = mul_req_skid_data_en | (mul_req_out_skid_vld_q & mul_req_s_rdy);
	wire ord_skid_vld_en     = ord_skid_data_en     | (ord_out_skid_vld_q     & ord_s_rdy);
	wire pt_req_skid_vld_en  = pt_req_skid_data_en  | (pt_req_out_skid_vld_q  & pt_req_s_rdy);

	/* --------------------------------------------------------------------
	 * Sequential registers (non-reset data paths)
	 * ------------------------------------------------------------------ */
	always @(posedge clk) begin
		if (stage0_rdy) begin
			p0_ctrl_v_q           <= ctrl_v;
			p0_pt_r_v_q           <= pt_r_v;
			p0_ctrl_core_rst_n_q  <= ctrl_core_rst_n;
			p0_abort_active_q     <= abort_active;
			p0_qy_q               <= pt_qy;
			p0_qx_q               <= pt_qx;
			p0_abort_inactive_n_q <= abort_inactive_n;
		end
		if (abort_skid_data_en)    abort_in_skid_data_q    <= abort_in_data_q;
		if (abort_load_en)         abort_in_data_q         <= abort_r;
		if (ctrl_skid_data_en)     ctrl_in_skid_data_q     <= ctrl_in_data_q;
		if (ctrl_load_en)          ctrl_in_data_q          <= ctrl_r;
		if (pt_rdata_skid_data_en) pt_rdata_in_skid_data_q <= pt_rdata_in_data_q;
		if (pt_rdata_load_en)      pt_rdata_in_data_q      <= pt_rdata_r;
		if (prim_skid_data_en)     prim_in_skid_data_q     <= prim_in_data_q;
		if (prim_load_en)          prim_in_data_q          <= prim_r;
		if (mul_rsp_skid_data_en)  mul_rsp_in_skid_data_q  <= mul_rsp_in_data_q;
		if (mul_rsp_load_en)       mul_rsp_in_data_q       <= mul_rsp_r;

		if (busy_skid_data_en)     busy_out_skid_data_q    <= busy_out_data_q;
		if (busy_s_load_en)        busy_out_data_q         <= busy_s_val;
		if (fl_skid_data_en)       fl_out_skid_data_q      <= fl_out_data_q;
		if (fl_s_load_en)          fl_out_data_q           <= fl_s_buf;
		if (mul_req_skid_data_en)  mul_req_out_skid_data_q <= mul_req_out_data_q;
		if (mul_req_s_load_en)     mul_req_out_data_q      <= mul_req_s_buf;
		if (ord_skid_data_en)      ord_out_skid_data_q     <= ord_out_data_q;
		if (ord_s_load_en)         ord_out_data_q          <= ord_s_buf;
		if (pt_req_skid_data_en)   pt_req_out_skid_data_q  <= pt_req_out_data_q;
		if (pt_req_s_load_en)      pt_req_out_data_q       <= pt_req_s_buf;
	end

	/* --------------------------------------------------------------------
	 * Sequential registers (reset control & architectural state)
	 * ------------------------------------------------------------------ */
	always @(posedge clk) begin
		if (!rst_n) begin
			fsm_q                  <= ST_IDLE;
			prim_vtx0_q            <= 8'h00;
			prim_last_q            <= 1'b0;
			qx_q                   <= 16'h0000;
			qy_q                   <= 16'h0000;
			seq_cnt_q              <= 16'h0000;
			prim_id_q              <= 32'h0000_0000;
			pending_pt_q           <= 1'b0;
			pending_mul_q          <= 1'b0;
			busy_s_done_q          <= 1'b0;
			fl_s_done_q            <= 1'b0;
			mul_req_s_done_q       <= 1'b0;
			ord_s_done_q           <= 1'b0;
			pt_req_s_done_q        <= 1'b0;
			abort_rx_open_q        <= 1'b1;
			ctrl_rx_open_q         <= 1'b1;
			mul_rsp_rx_open_q      <= 1'b1;
			prim_rx_open_q         <= 1'b1;
			pt_rdata_rx_open_q     <= 1'b1;
			abort_in_skid_vld_q    <= 1'b0;
			abort_in_vld_q         <= 1'b0;
			ctrl_in_skid_vld_q     <= 1'b0;
			ctrl_in_vld_q          <= 1'b0;
			pt_rdata_in_skid_vld_q <= 1'b0;
			pt_rdata_in_vld_q      <= 1'b0;
			prim_in_skid_vld_q     <= 1'b0;
			prim_in_vld_q          <= 1'b0;
			mul_rsp_in_skid_vld_q  <= 1'b0;
			mul_rsp_in_vld_q       <= 1'b0;
			busy_out_skid_vld_q    <= 1'b0;
			busy_out_vld_q         <= 1'b0;
			fl_out_skid_vld_q      <= 1'b0;
			fl_out_vld_q           <= 1'b0;
			mul_req_out_skid_vld_q <= 1'b0;
			mul_req_out_vld_q      <= 1'b0;
			ord_out_skid_vld_q     <= 1'b0;
			ord_out_vld_q          <= 1'b0;
			pt_req_out_skid_vld_q  <= 1'b0;
			pt_req_out_vld_q       <= 1'b0;
			p1_inputs_valid_q      <= 1'b0;
		end else begin
			if (p1_stage_done) begin
				if (fsm_en)       fsm_q       <= fsm_d;
				if (prim_vtx0_en) prim_vtx0_q <= prim_vtx0_d;
				prim_last_q   <= prim_last_d;
				if (qxy_en) begin
					qx_q <= qx_d;
					qy_q <= qy_d;
				end
				if (seq_cnt_en)   seq_cnt_q   <= seq_cnt_d;
				if (prim_id_en)   prim_id_q   <= prim_id_d;
				pending_pt_q  <= pending_pt_d;
				pending_mul_q <= pending_mul_d;
			end

			if (busy_s_load_en    | busy_s_stage_done)
				busy_s_done_q    <= busy_s_load_en    & ~busy_s_stage_done;
			if (fl_s_load_en      | fl_s_stage_done)
				fl_s_done_q      <= fl_s_load_en      & ~fl_s_stage_done;
			if (mul_req_s_load_en | mul_req_s_stage_done)
				mul_req_s_done_q <= mul_req_s_load_en & ~mul_req_s_stage_done;
			if (ord_s_load_en     | ord_s_stage_done)
				ord_s_done_q     <= ord_s_load_en     & ~ord_s_stage_done;
			if (pt_req_s_load_en  | pt_req_s_stage_done)
				pt_req_s_done_q  <= pt_req_s_load_en  & ~pt_req_s_stage_done;

			if (~abort_in_vld_or    | stage0_rdy)    abort_rx_open_q    <= stage0_rdy;
			if (~ctrl_in_vld_or     | stage0_rdy)    ctrl_rx_open_q     <= stage0_rdy;
			if (~pt_rdata_in_vld_or | stage0_rdy)    pt_rdata_rx_open_q <= stage0_rdy;
			if ((p1_inputs_valid_q & ~mul_rsp_in_vld_or) | p1_stage_done)
				mul_rsp_rx_open_q <= p1_stage_done;
			if ((p1_inputs_valid_q & ~prim_in_vld_or & idle_prim_en) | p1_stage_done)
				prim_rx_open_q <= p1_stage_done;

			if (abort_skid_vld_en)    abort_in_skid_vld_q    <= ~abort_in_skid_vld_q;
			if (abort_flop_rdy)       abort_in_vld_q         <= abort_r_vld;
			if (ctrl_skid_vld_en)     ctrl_in_skid_vld_q     <= ~ctrl_in_skid_vld_q;
			if (ctrl_flop_rdy)        ctrl_in_vld_q          <= ctrl_r_vld;
			if (pt_rdata_skid_vld_en) pt_rdata_in_skid_vld_q <= ~pt_rdata_in_skid_vld_q;
			if (pt_rdata_flop_rdy)    pt_rdata_in_vld_q      <= pt_rdata_r_vld;
			if (prim_skid_vld_en)     prim_in_skid_vld_q     <= ~prim_in_skid_vld_q;
			if (prim_flop_rdy)        prim_in_vld_q          <= prim_r_vld;
			if (mul_rsp_skid_vld_en)  mul_rsp_in_skid_vld_q  <= ~mul_rsp_in_skid_vld_q;
			if (mul_rsp_flop_rdy)     mul_rsp_in_vld_q       <= mul_rsp_r_vld;

			if (busy_skid_vld_en)     busy_out_skid_vld_q    <= ~busy_out_skid_vld_q;
			if (busy_s_flop_rdy)      busy_out_vld_q         <= busy_s_vld_buf;
			if (fl_skid_vld_en)       fl_out_skid_vld_q      <= ~fl_out_skid_vld_q;
			if (fl_s_flop_rdy)        fl_out_vld_q           <= fl_s_vld_buf;
			if (mul_req_skid_vld_en)  mul_req_out_skid_vld_q <= ~mul_req_out_skid_vld_q;
			if (mul_req_s_flop_rdy)   mul_req_out_vld_q      <= mul_req_s_vld_buf;
			if (ord_skid_vld_en)      ord_out_skid_vld_q     <= ~ord_out_skid_vld_q;
			if (ord_s_flop_rdy)       ord_out_vld_q          <= ord_s_vld_buf;
			if (pt_req_skid_vld_en)   pt_req_out_skid_vld_q  <= ~pt_req_out_skid_vld_q;
			if (pt_req_s_flop_rdy)    pt_req_out_vld_q       <= pt_req_s_vld_buf;

			if (stage0_rdy | p1_stage_done) p1_inputs_valid_q <= stage0_rdy;
		end
	end

	/* --------------------------------------------------------------------
	 * Output assignments
	 * ------------------------------------------------------------------ */
	assign ctrl_r_rdy     = ctrl_flop_rdy;
	assign prim_r_rdy     = prim_flop_rdy;
	assign abort_r_rdy    = abort_flop_rdy;
	assign pt_rdata_r_rdy = pt_rdata_flop_rdy;
	assign mul_rsp_r_rdy  = mul_rsp_flop_rdy;

	assign pt_req_s       = pt_req_out_skid_vld_q  ? pt_req_out_skid_data_q  : pt_req_out_data_q;
	assign pt_req_s_vld   = pt_req_out_vld_q       | pt_req_out_skid_vld_q;
	assign mul_req_s      = mul_req_out_skid_vld_q ? mul_req_out_skid_data_q : mul_req_out_data_q;
	assign mul_req_s_vld  = mul_req_out_vld_q      | mul_req_out_skid_vld_q;
	assign ord_s          = ord_out_skid_vld_q     ? ord_out_skid_data_q     : ord_out_data_q;
	assign ord_s_vld      = ord_out_vld_q          | ord_out_skid_vld_q;
	assign fl_s           = fl_out_skid_vld_q      ? fl_out_skid_data_q      : fl_out_data_q;
	assign fl_s_vld       = fl_out_vld_q           | fl_out_skid_vld_q;
	assign busy_s         = busy_out_skid_vld_q    ? busy_out_skid_data_q    : busy_out_data_q;
	assign busy_s_vld     = busy_out_vld_q         | busy_out_skid_vld_q;

	wire unused_ok = &{1'b0, mul_rsp_in_sel, ctrl_word[51:1], prim_word[18:1]};
endmodule

`default_nettype wire
