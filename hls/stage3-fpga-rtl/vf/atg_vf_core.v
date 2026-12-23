/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_core: Vertex Fetcher core (Stage 2 Base RTL, human-readable Verilog-2005).
 *   - Interface Contract: Class E (elastic valid/ready on all channels, 1-stage pipeline
 *     with 2-entry input/output skid buffers).
 *   - Reset Policy: rst_n resets control/FSM/skid-valid registers; datapath pipeline and
 *     buffer payload registers are reset-free.
 *   - Boundary Struct Bit-Maps (XLS MSB-first struct packing):
 *     * _ctrl_r   [51:0]  StatePipe : [51]=we, [50:41]=idx, [40:9]=wdata,
 *                                     [8:1]=ctrl, [0]=core_rst_n
 *     * _kick_r   [164:0] DrawKick  : [164:133]=index_count, [132:101]=instance_count,
 *                                     [100:69]=first_index, [68:37]=vertex_offset,
 *                                     [36:5]=first_instance, [4]=indexed, [3:0]=topology
 *     * _amb_req_s[619:0] AmbReq    : [619]=write, [618:585]=line, [584:521]=be,
 *                                     [520:9]=wdata, [8:1]=tag, [0]=nocache
 *     * _amb_rsp_r[522:0] AmbRsp    : [522]=write, [521:514]=tag, [513:2]=rdata,
 *                                     [1]=error, [0]=nocache
 *     * _vl_s     [42:0]  VertexLoad: [42:41]=warp_id, [40:33]=vtx_slot, [32:1]=data, [0]=go
 *     * _prim_s   [26:0]  PrimCmd   : [26:19]=vtx0, [18:11]=vtx1, [10:3]=vtx2,
 *                                     [2:1]=kind, [0]=last
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [51:0]  _ctrl_r,
	input  wire         _ctrl_r_vld,
	output wire         _ctrl_r_rdy,
	input  wire [164:0] _kick_r,
	input  wire         _kick_r_vld,
	output wire         _kick_r_rdy,
	input  wire         _abort_r,
	input  wire         _abort_r_vld,
	output wire         _abort_r_rdy,
	output wire [619:0] _amb_req_s,
	output wire         _amb_req_s_vld,
	input  wire         _amb_req_s_rdy,
	input  wire [522:0] _amb_rsp_r,
	input  wire         _amb_rsp_r_vld,
	output wire         _amb_rsp_r_rdy,
	output wire [42:0]  _vl_s,
	output wire         _vl_s_vld,
	input  wire         _vl_s_rdy,
	output wire [26:0]  _prim_s,
	output wire         _prim_s_vld,
	input  wire         _prim_s_rdy,
	output wire         _busy_s,
	output wire         _busy_s_vld,
	input  wire         _busy_s_rdy
);
	/* FSM states (matches vf.x ST_*) */
	localparam [2:0] ST_IDLE        = 3'd0;
	localparam [2:0] ST_FETCH_REQ   = 3'd1;
	localparam [2:0] ST_FETCH_RSP   = 3'd2;
	localparam [2:0] ST_EMIT        = 3'd3;
	localparam [2:0] ST_ABORT_DRAIN = 3'd4;

	/* GHCI primitive topologies (matches vf.x TOPO_*) */
	localparam [3:0] TOPO_LINE_STRIP = 4'd2;
	localparam [3:0] TOPO_TRI_STRIP  = 4'd4;
	localparam [3:0] TOPO_TRI_FAN    = 4'd5;

	/* =========================================================================
	 * 1. Input Skid Buffers (ctrl_r, kick_r, abort_r, amb_rsp_r)
	 * ========================================================================= */
	reg  [51:0]  ctrl_buf_q, ctrl_skid_q;
	reg          ctrl_buf_vld_q, ctrl_skid_vld_q, ctrl_not_empty_q;
	reg  [164:0] kick_buf_q, kick_skid_q;
	reg          kick_buf_ok_q, kick_skid_ok_q;
	reg          kick_buf_vld_q, kick_skid_vld_q, kick_not_empty_q;
	reg          abort_buf_q, abort_skid_q;
	reg          abort_buf_vld_q, abort_skid_vld_q, abort_not_empty_q;
	reg  [522:0] rsp_buf_q, rsp_skid_q;
	reg          rsp_buf_vld_q, rsp_skid_vld_q, rsp_not_empty_q;

	wire stage0_rdy;
	wire p1_stage_done;
	reg  p1_vld_q;

	wire ctrl_vld_any  = ctrl_buf_vld_q  | ctrl_skid_vld_q;
	wire kick_vld_any  = kick_buf_vld_q  | kick_skid_vld_q;
	wire abort_vld_any = abort_buf_vld_q | abort_skid_vld_q;
	wire rsp_vld_any   = rsp_buf_vld_q   | rsp_skid_vld_q;

	wire ctrl_flop_rdy  = ~ctrl_skid_vld_q  | ~ctrl_buf_vld_q;
	wire kick_flop_rdy  = ~kick_skid_vld_q  | ~kick_buf_vld_q;
	wire abort_flop_rdy = ~abort_skid_vld_q | ~abort_buf_vld_q;
	wire rsp_flop_rdy   = ~rsp_skid_vld_q   | ~rsp_buf_vld_q;

	assign _ctrl_r_rdy    = ctrl_flop_rdy;
	assign _kick_r_rdy    = kick_flop_rdy;
	assign _abort_r_rdy   = abort_flop_rdy;
	assign _amb_rsp_r_rdy = rsp_flop_rdy;

	wire ctrl_consume  = stage0_rdy    & ctrl_not_empty_q;
	wire abort_consume = stage0_rdy    & abort_not_empty_q;
	wire rsp_consume   = p1_stage_done & rsp_not_empty_q;
	wire kick_can_recv;
	wire kick_consume  = p1_stage_done & kick_can_recv;

	wire ctrl_load_en      = _ctrl_r_vld & ctrl_flop_rdy;
	wire ctrl_skid_data_en = ctrl_buf_vld_q & ~ctrl_skid_vld_q & ~ctrl_consume;
	wire ctrl_skid_clr_en  = ctrl_skid_vld_q & ctrl_consume;
	wire ctrl_skid_vld_en  = ctrl_skid_data_en | ctrl_skid_clr_en;

	wire kick_load_en      = _kick_r_vld & kick_flop_rdy;
	wire kick_skid_data_en = kick_buf_vld_q & ~kick_skid_vld_q & ~kick_consume;
	wire kick_skid_clr_en  = kick_skid_vld_q & kick_consume;
	wire kick_skid_vld_en  = kick_skid_data_en | kick_skid_clr_en;

	wire abort_load_en      = _abort_r_vld & abort_flop_rdy;
	wire abort_skid_data_en = abort_buf_vld_q & ~abort_skid_vld_q & ~abort_consume;
	wire abort_skid_clr_en  = abort_skid_vld_q & abort_consume;
	wire abort_skid_vld_en  = abort_skid_data_en | abort_skid_clr_en;

	wire rsp_load_en      = _amb_rsp_r_vld & rsp_flop_rdy;
	wire rsp_skid_data_en = rsp_buf_vld_q & ~rsp_skid_vld_q & ~rsp_consume;
	wire rsp_skid_clr_en  = rsp_skid_vld_q & rsp_consume;
	wire rsp_skid_vld_en  = rsp_skid_data_en | rsp_skid_clr_en;

	/* Boundary struct unpack: ctrl_r, abort_r (Stage 0) */
	wire        ctrl_v       = ctrl_vld_any & ctrl_not_empty_q;
	wire [51:0] ctrl_raw     = ctrl_skid_vld_q ? ctrl_skid_q : ctrl_buf_q;
	wire [51:0] ctrl_msg     = ctrl_v ? ctrl_raw : 52'd0;
	wire        ctrl_we      = ctrl_msg[51];
	wire [9:0]  ctrl_idx     = ctrl_msg[50:41];
	wire [31:0] ctrl_wdata   = ctrl_msg[40:9];
	wire        ctrl_core_rst_n = ctrl_msg[0];
	wire [7:0]  unused_ctrl_bits = ctrl_msg[8:1];

	wire abort_v   = abort_vld_any & abort_not_empty_q;
	wire abort_raw = abort_skid_vld_q ? abort_skid_q : abort_buf_q;
	wire abort_msg = abort_v ? abort_raw : 1'b0;

	/* =========================================================================
	 * 2. Stage 0 -> Stage 1 Pipeline Registers
	 * ========================================================================= */
	reg        p0_ctrl_v_q;
	reg        p0_ctrl_we_q;
	reg        p0_ctrl_idx_vb_q;
	reg [31:0] p0_ctrl_wdata_q;
	reg        p0_ctrl_core_rst_n_q;
	reg        p0_abort_active_q;

	assign stage0_rdy = ~p1_vld_q | p1_stage_done;

	/* =========================================================================
	 * 3. Stage 1 State Registers & Boundary Unpack (kick_r, amb_rsp_r)
	 * ========================================================================= */
	reg [2:0]  fsm_q;
	reg [31:0] kick_index_count_q;
	reg [31:0] kick_first_index_q;
	reg [31:0] kick_vertex_offset_q;
	reg [3:0]  kick_topology_q;
	reg [31:0] vb_base_q;
	reg [31:0] vtx_idx_q;
	reg [1:0]  sub_vtx_q;
	reg [5:0]  pt_slot_q;
	reg [7:0]  vtx_slots_0_q, vtx_slots_1_q, vtx_slots_2_q;
	reg [5:0]  fan_v0_slot_q;
	reg [31:0] prim_cnt_q;
	reg        pending_rsp_q;
	reg [27:0] draw_vtx_off_q;
	reg [31:0] next_vtx_q;
	reg [31:0] next_vtx_end_q;
	reg        is_last_q;

	wire p0_sw_rst       = p0_ctrl_v_q & ~p0_ctrl_core_rst_n_q;
	wire p0_abort_n      = ~p0_abort_active_q;
	wire idle_kick_ready = ~p0_sw_rst & p0_abort_n & (fsm_q == ST_IDLE);

	assign kick_can_recv = idle_kick_ready & kick_not_empty_q;

	wire         kick_v    = kick_vld_any & kick_can_recv;
	wire [164:0] kick_raw  = kick_skid_vld_q ? kick_skid_q : kick_buf_q;
	wire [31:0]  kick_index_count   = kick_raw[164:133];
	wire [31:0]  kick_first_index   = kick_raw[100:69];
	wire [31:0]  kick_vertex_offset = kick_raw[68:37];
	wire [3:0]   kick_topology      = kick_raw[3:0];
	wire [64:0]  unused_kick_fields = {kick_raw[132:101], kick_raw[36:4]};

	wire         rsp_v     = rsp_vld_any & rsp_not_empty_q;
	wire [522:0] rsp_raw   = rsp_skid_vld_q ? rsp_skid_q : rsp_buf_q;
	wire [522:0] rsp_msg   = rsp_v ? rsp_raw : 523'd0;
	wire [511:0] rsp_rdata = rsp_msg[513:2];
	wire         rsp_error = rsp_msg[1];
	wire [9:0]   unused_rsp_fields = {rsp_msg[522:514], rsp_msg[0]};

	/* =========================================================================
	 * 4. Stage 1 Combinational Datapath & Arithmetic Instances
	 * ========================================================================= */
	wire [1:0] fsm_prim_verts  = prim_verts_lut(kick_topology_q);
	wire [1:0] fsm_prim_adv    = prim_advance_lut(kick_topology_q);
	wire [2:0] fsm_prim_adv_plus_verts = prim_adv_plus_verts_lut(kick_topology_q);
	wire [1:0] fsm_prim_kind   = prim_kind_lut(kick_topology_q);

	wire [1:0]  kick_in_prim_verts = prim_verts_lut(_kick_r[3:0]);
	wire        kick_in_ok = (_kick_r[3:0] < 4'd6)
	                       & (|_kick_r[132:101])
	                       & (_kick_r[164:133] >= {30'd0, kick_in_prim_verts});
	wire        kick_raw_ok = kick_skid_vld_q ? kick_skid_ok_q : kick_buf_ok_q;
	wire        kick_ok     = kick_v & kick_raw_ok;

	wire is_strip_or_fan = (kick_topology_q == TOPO_LINE_STRIP)
	                     | (kick_topology_q == TOPO_TRI_STRIP)
	                     | (kick_topology_q == TOPO_TRI_FAN);
	wire strip_fan_cont  = is_strip_or_fan & (|prim_cnt_q);

	wire [27:0] kick_base_v;
	wire [27:0] draw_vtx_off_p1;
	wire [1:0]  byte_off_hi;
	wire [27:0] line_word_addr;
	wire [8:0]  rdata_shift = {byte_off_hi, vb_base_q[3:0], 3'b000};
	wire [511:0] rdata_shifted;
	wire [31:0] vl_data = rdata_shifted[31:0];

	wire [2:0]  sub_vtx_plus1;
	wire        need_more = ~strip_fan_cont & (sub_vtx_plus1 < {1'b0, fsm_prim_verts});

	wire [31:0] next_vtx;
	wire [31:0] next_vtx_end;
	wire        is_last = is_last_q;
	wire        is_last_cmp = (next_vtx_end_q > kick_index_count_q);

	wire [5:0]  pt_slot_inc;
	wire [31:0] prim_cnt_inc;

	wire [7:0] slot_u8     = {2'b00, pt_slot_q};
	wire [7:0] fan_v0_slot = {2'b00, fan_v0_slot_q};
	wire       odd_tri_strip = (kick_topology_q == TOPO_TRI_STRIP) & prim_cnt_q[0];

	reg [7:0] prim_vtx0;
	reg [7:0] prim_vtx1;
	reg [7:0] prim_vtx2;
	always @(*) begin
		if (kick_topology_q == TOPO_TRI_FAN) begin
			/* TRIANGLE_FAN: tri i = (v[i+1], v[i+2], v[0]), provoking v[i+1] */
			prim_vtx0 = vtx_slots_1_q;
			prim_vtx1 = vtx_slots_2_q;
			prim_vtx2 = fan_v0_slot;
		end else if (odd_tri_strip) begin
			/* Odd TRIANGLE_STRIP triangle swaps v1/v2, preserving provoking vtx0 */
			prim_vtx0 = vtx_slots_0_q;
			prim_vtx1 = vtx_slots_2_q;
			prim_vtx2 = vtx_slots_1_q;
		end else begin
			prim_vtx0 = vtx_slots_0_q;
			prim_vtx1 = vtx_slots_1_q;
			prim_vtx2 = vtx_slots_2_q;
		end
	end

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(32)) u_add_next_vtx (
		.a  (vtx_idx_q),
		.b  ({30'd0, fsm_prim_adv}),
		.ci (1'b0),
		.s  (next_vtx),
		.co ()
	);
	hw_add #(.W(32)) u_add_next_end (
		.a  (vtx_idx_q),
		.b  ({29'd0, fsm_prim_adv_plus_verts}),
		.ci (1'b0),
		.s  (next_vtx_end),
		.co ()
	);
	hw_add #(.W(3)) u_add_sub_vtx_p1 (
		.a  ({1'b0, sub_vtx_q}),
		.b  (3'd1),
		.ci (1'b0),
		.s  (sub_vtx_plus1),
		.co ()
	);
	hw_add #(.W(28)) u_add_kick_base_v (
		.a  (kick_vertex_offset[27:0]),
		.b  (kick_first_index[27:0]),
		.ci (1'b0),
		.s  (kick_base_v),
		.co ()
	);
	hw_add #(.W(28)) u_add_draw_vtx_off_p1 (
		.a  (draw_vtx_off_q),
		.b  (28'd1),
		.ci (1'b0),
		.s  (draw_vtx_off_p1),
		.co ()
	);
	hw_add #(.W(2)) u_add_byte_off_hi (
		.a  (vb_base_q[5:4]),
		.b  (draw_vtx_off_q[1:0]),
		.ci (1'b0),
		.s  (byte_off_hi),
		.co ()
	);
	hw_add #(.W(28)) u_add_line_addr (
		.a  (vb_base_q[31:4]),
		.b  (draw_vtx_off_q),
		.ci (1'b0),
		.s  (line_word_addr),
		.co ()
	);
	hw_add #(.W(6)) u_add_pt_slot_inc (
		.a  (pt_slot_q),
		.b  (6'd1),
		.ci (1'b0),
		.s  (pt_slot_inc),
		.co ()
	);
	hw_add #(.W(32)) u_add_prim_cnt_inc (
		.a  (prim_cnt_q),
		.b  (32'd1),
		.ci (1'b0),
		.s  (prim_cnt_inc),
		.co ()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	hw_shift #(.W(512), .SW(9), .DIR(1)) u_shr_rdata (
		.a     (rsp_rdata),
		.amt   (rdata_shift),
		.left  (1'b0),
		.arith (1'b0),
		.y     (rdata_shifted)
	);

	/* =========================================================================
	 * 5. Stage 1 FSM Next-State & Output Send Logic
	 * ========================================================================= */
	reg        amb_req_send;
	reg        vl_send;
	reg        prim_send;
	reg        busy_send;
	reg        busy_val;

	reg [2:0]  fsm_d;
	reg        kick_latch_en;
	reg        draw_zero_en;
	reg        vtx_idx_en;
	reg [31:0] vtx_idx_d;
	reg        sub_vtx_en;
	reg [1:0]  sub_vtx_d;
	reg        pt_slot_en;
	reg [5:0]  pt_slot_d;
	reg        vtx_slots_en;
	reg [7:0]  vtx_slots_0_d, vtx_slots_1_d, vtx_slots_2_d;
	reg        prim_cnt_en;
	reg [31:0] prim_cnt_d;
	reg        pending_rsp_d;
	reg        draw_vtx_off_en;
	reg [27:0] draw_vtx_off_d;
	reg        next_vtx_latch_en;
	reg        is_last_latch_en;

	wire p0_vb_we = ~p0_sw_rst & p0_ctrl_v_q & p0_ctrl_we_q & p0_ctrl_idx_vb_q;
	wire        vb_base_en = p1_stage_done & (p0_sw_rst | p0_vb_we);
	wire [31:0] vb_base_d  = p0_sw_rst ? 32'd0 : p0_ctrl_wdata_q;

	always @(*) begin
		amb_req_send  = 1'b0;
		vl_send       = 1'b0;
		prim_send     = 1'b0;
		busy_send     = 1'b0;
		busy_val      = 1'b0;

		fsm_d         = fsm_q;
		kick_latch_en = 1'b0;
		draw_zero_en  = 1'b0;
		vtx_idx_en    = 1'b0;
		vtx_idx_d     = 32'd0;
		sub_vtx_en    = 1'b0;
		sub_vtx_d     = 2'd0;
		pt_slot_en    = 1'b0;
		pt_slot_d     = 6'd0;
		vtx_slots_en  = 1'b0;
		vtx_slots_0_d = 8'd0;
		vtx_slots_1_d = 8'd0;
		vtx_slots_2_d = 8'd0;
		prim_cnt_en       = 1'b0;
		prim_cnt_d        = 32'd0;
		pending_rsp_d     = pending_rsp_q;
		draw_vtx_off_en   = 1'b0;
		draw_vtx_off_d    = 28'd0;
		next_vtx_latch_en = 1'b0;
		is_last_latch_en  = 1'b0;

		if (p0_sw_rst) begin
			busy_send     = (fsm_q != ST_IDLE);
			busy_val      = 1'b0;
			fsm_d         = ST_IDLE;
			draw_zero_en  = 1'b1;
			pt_slot_en    = 1'b1;
			pt_slot_d     = 6'd0;
			pending_rsp_d = 1'b0;
		end else if (p0_abort_active_q) begin
			if (pending_rsp_q & ~rsp_v) begin
				fsm_d         = ST_ABORT_DRAIN;
				pending_rsp_d = 1'b1;
			end else begin
				busy_send     = (fsm_q != ST_IDLE);
				busy_val      = 1'b0;
				fsm_d         = ST_IDLE;
				draw_zero_en  = 1'b1;
				pt_slot_en    = 1'b1;
				pt_slot_d     = 6'd0;
				pending_rsp_d = 1'b0;
			end
		end else begin
			case (fsm_q)
			ST_ABORT_DRAIN: begin
				if (rsp_v) begin
					busy_send     = 1'b1;
					busy_val      = 1'b0;
					fsm_d         = ST_IDLE;
					draw_zero_en  = 1'b1;
					pt_slot_en    = 1'b1;
					pt_slot_d     = 6'd0;
					pending_rsp_d = 1'b0;
				end else begin
					pending_rsp_d = pending_rsp_q & ~rsp_v;
				end
			end
			ST_IDLE: begin
				if (kick_ok) begin
					busy_send     = 1'b1;
					busy_val      = 1'b1;
					fsm_d         = ST_FETCH_REQ;
					kick_latch_en = 1'b1;
					vtx_idx_en    = 1'b1;
					vtx_idx_d     = 32'd0;
					sub_vtx_en    = 1'b1;
					sub_vtx_d     = 2'd0;
					vtx_slots_en  = 1'b1;
					prim_cnt_en     = 1'b1;
					prim_cnt_d      = 32'd0;
					pending_rsp_d   = 1'b0;
					draw_vtx_off_en = 1'b1;
					draw_vtx_off_d  = kick_base_v;
				end
			end
			ST_FETCH_REQ: begin
				amb_req_send      = 1'b1;
				fsm_d             = ST_FETCH_RSP;
				pending_rsp_d     = 1'b1;
				next_vtx_latch_en = 1'b1;
			end
			ST_FETCH_RSP: begin
				is_last_latch_en = 1'b1;
				if (rsp_v) begin
					if (rsp_error) begin
						busy_send     = 1'b1;
						busy_val      = 1'b0;
						fsm_d         = ST_IDLE;
						draw_zero_en  = 1'b1;
						pt_slot_en    = 1'b1;
						pt_slot_d     = 6'd0;
						pending_rsp_d = 1'b0;
					end else begin
						vl_send       = 1'b1;
						pt_slot_en    = 1'b1;
						pt_slot_d     = pt_slot_inc;
						pending_rsp_d = 1'b0;
						vtx_slots_en  = 1'b1;
						if (strip_fan_cont) begin
							vtx_slots_0_d = vtx_slots_1_q;
							vtx_slots_1_d = (kick_topology_q == TOPO_LINE_STRIP)
							              ? slot_u8 : vtx_slots_2_q;
							vtx_slots_2_d = (kick_topology_q == TOPO_LINE_STRIP)
							              ? 8'd0 : slot_u8;
						end else begin
							vtx_slots_0_d = (sub_vtx_q == 2'd0) ? slot_u8 : vtx_slots_0_q;
							vtx_slots_1_d = (sub_vtx_q == 2'd1) ? slot_u8 : vtx_slots_1_q;
							vtx_slots_2_d = (sub_vtx_q == 2'd2) ? slot_u8 : vtx_slots_2_q;
						end
						if (need_more) begin
							fsm_d           = ST_FETCH_REQ;
							sub_vtx_en      = 1'b1;
							sub_vtx_d       = sub_vtx_plus1[1:0];
							draw_vtx_off_en = 1'b1;
							draw_vtx_off_d  = draw_vtx_off_p1;
						end else begin
							fsm_d      = ST_EMIT;
							sub_vtx_en = 1'b1;
							sub_vtx_d  = 2'd0;
						end
					end
				end
			end
			default: begin
				/* ST_EMIT */
				prim_send = 1'b1;
				if (is_last) begin
					busy_send     = 1'b1;
					busy_val      = 1'b0;
					fsm_d         = ST_IDLE;
					draw_zero_en  = 1'b1;
					pending_rsp_d = 1'b0;
				end else begin
					fsm_d           = ST_FETCH_REQ;
					vtx_idx_en      = 1'b1;
					vtx_idx_d       = next_vtx_q;
					prim_cnt_en     = 1'b1;
					prim_cnt_d      = prim_cnt_inc;
					pending_rsp_d   = 1'b0;
					draw_vtx_off_en = 1'b1;
					draw_vtx_off_d  = draw_vtx_off_p1;
				end
			end
			endcase
		end
	end

	/* =========================================================================
	 * 6. Output Struct Packing & Output Skid Buffers (amb_req_s, vl_s, prim_s, busy_s)
	 * ========================================================================= */
	reg  [619:0] amb_req_buf_q, amb_req_skid_q;
	reg          amb_req_buf_vld_q, amb_req_skid_vld_q, amb_req_already_done_q;
	reg  [42:0]  vl_buf_q, vl_skid_q;
	reg          vl_buf_vld_q, vl_skid_vld_q, vl_already_done_q;
	reg  [26:0]  prim_buf_q, prim_skid_q;
	reg          prim_buf_vld_q, prim_skid_vld_q, prim_already_done_q;
	reg          busy_buf_q, busy_skid_q;
	reg          busy_buf_vld_q, busy_skid_vld_q, busy_already_done_q;

	wire amb_req_flop_rdy = ~amb_req_skid_vld_q | ~amb_req_buf_vld_q;
	wire vl_flop_rdy      = ~vl_skid_vld_q      | ~vl_buf_vld_q;
	wire prim_flop_rdy    = ~prim_skid_vld_q    | ~prim_buf_vld_q;
	wire busy_flop_rdy    = ~busy_skid_vld_q    | ~busy_buf_vld_q;

	wire outputs_ready = (amb_req_flop_rdy | amb_req_already_done_q | ~amb_req_send)
	                   & (busy_flop_rdy    | busy_already_done_q    | ~busy_send)
	                   & (prim_flop_rdy    | prim_already_done_q    | ~prim_send)
	                   & (vl_flop_rdy      | vl_already_done_q      | ~vl_send);

	assign p1_stage_done = p1_vld_q & outputs_ready;

	wire [33:0]  pa_line     = {8'h00, line_word_addr[27:2]};
	wire [619:0] amb_req_msg = {1'b0, pa_line, 64'd0, 512'd0, slot_u8, 1'b0};
	wire [42:0]  vl_msg      = {2'b00, slot_u8, vl_data, ~need_more};
	wire [26:0]  prim_msg    = {prim_vtx0, prim_vtx1, prim_vtx2, fsm_prim_kind, is_last};
	wire [1:0]   unused_line_addr_lo = line_word_addr[1:0];

	wire amb_req_vld_buf = p1_vld_q & amb_req_send & ~amb_req_already_done_q;
	wire vl_vld_buf      = p1_vld_q & vl_send      & ~vl_already_done_q;
	wire prim_vld_buf    = p1_vld_q & prim_send    & ~prim_already_done_q;
	wire busy_vld_buf    = p1_vld_q & busy_send    & ~busy_already_done_q;

	wire amb_req_load_en      = amb_req_vld_buf & amb_req_flop_rdy;
	wire amb_req_done_cycle   = amb_req_send & p1_stage_done;
	wire amb_req_skid_data_en = amb_req_buf_vld_q & ~amb_req_skid_vld_q & ~_amb_req_s_rdy;
	wire amb_req_skid_clr_en  = amb_req_skid_vld_q & _amb_req_s_rdy;
	wire amb_req_skid_vld_en  = amb_req_skid_data_en | amb_req_skid_clr_en;

	wire vl_load_en      = vl_vld_buf & vl_flop_rdy;
	wire vl_done_cycle   = vl_send & p1_stage_done;
	wire vl_skid_data_en = vl_buf_vld_q & ~vl_skid_vld_q & ~_vl_s_rdy;
	wire vl_skid_clr_en  = vl_skid_vld_q & _vl_s_rdy;
	wire vl_skid_vld_en  = vl_skid_data_en | vl_skid_clr_en;

	wire prim_load_en      = prim_vld_buf & prim_flop_rdy;
	wire prim_done_cycle   = prim_send & p1_stage_done;
	wire prim_skid_data_en = prim_buf_vld_q & ~prim_skid_vld_q & ~_prim_s_rdy;
	wire prim_skid_clr_en  = prim_skid_vld_q & _prim_s_rdy;
	wire prim_skid_vld_en  = prim_skid_data_en | prim_skid_clr_en;

	wire busy_load_en      = busy_vld_buf & busy_flop_rdy;
	wire busy_done_cycle   = busy_send & p1_stage_done;
	wire busy_skid_data_en = busy_buf_vld_q & ~busy_skid_vld_q & ~_busy_s_rdy;
	wire busy_skid_clr_en  = busy_skid_vld_q & _busy_s_rdy;
	wire busy_skid_vld_en  = busy_skid_data_en | busy_skid_clr_en;

	assign _amb_req_s     = amb_req_skid_vld_q ? amb_req_skid_q : amb_req_buf_q;
	assign _amb_req_s_vld = amb_req_buf_vld_q  | amb_req_skid_vld_q;
	assign _vl_s          = vl_skid_vld_q      ? vl_skid_q      : vl_buf_q;
	assign _vl_s_vld      = vl_buf_vld_q       | vl_skid_vld_q;
	assign _prim_s        = prim_skid_vld_q    ? prim_skid_q    : prim_buf_q;
	assign _prim_s_vld    = prim_buf_vld_q     | prim_skid_vld_q;
	assign _busy_s        = busy_skid_vld_q    ? busy_skid_q    : busy_buf_q;
	assign _busy_s_vld    = busy_buf_vld_q     | busy_skid_vld_q;

	/* =========================================================================
	 * 7. Sequential Blocks (Reset-Free Datapath vs rst_n Control)
	 * ========================================================================= */
	/* Reset-free pipeline & skid payload registers */
	always @(posedge clk) begin
		if (stage0_rdy) begin
			p0_ctrl_v_q          <= ctrl_v;
			p0_ctrl_we_q         <= ctrl_we;
			p0_ctrl_idx_vb_q     <= (ctrl_idx == 10'h010);
			p0_ctrl_wdata_q      <= ctrl_wdata;
			p0_ctrl_core_rst_n_q <= ctrl_core_rst_n;
			p0_abort_active_q    <= abort_v & abort_msg;
		end
		if (ctrl_skid_data_en)    ctrl_skid_q    <= ctrl_buf_q;
		if (ctrl_load_en)         ctrl_buf_q     <= _ctrl_r;
		if (kick_skid_data_en) begin
			kick_skid_q    <= kick_buf_q;
			kick_skid_ok_q <= kick_buf_ok_q;
		end
		if (kick_load_en) begin
			kick_buf_q     <= _kick_r;
			kick_buf_ok_q  <= kick_in_ok;
		end
		if (abort_skid_data_en)   abort_skid_q   <= abort_buf_q;
		if (abort_load_en)        abort_buf_q    <= _abort_r;
		if (rsp_skid_data_en)     rsp_skid_q     <= rsp_buf_q;
		if (rsp_load_en)          rsp_buf_q      <= _amb_rsp_r;
		if (amb_req_skid_data_en) amb_req_skid_q <= amb_req_buf_q;
		if (amb_req_load_en)      amb_req_buf_q  <= amb_req_msg;
		if (vl_skid_data_en)      vl_skid_q      <= vl_buf_q;
		if (vl_load_en)           vl_buf_q       <= vl_msg;
		if (prim_skid_data_en)    prim_skid_q    <= prim_buf_q;
		if (prim_load_en)         prim_buf_q     <= prim_msg;
		if (busy_skid_data_en)    busy_skid_q    <= busy_buf_q;
		if (busy_load_en)         busy_buf_q     <= busy_val;
	end

	/* Control, FSM, and skid-valid registers */
	always @(posedge clk) begin
		if (!rst_n) begin
			fsm_q                  <= ST_IDLE;
			kick_index_count_q     <= 32'd0;
			kick_first_index_q     <= 32'd0;
			kick_vertex_offset_q   <= 32'd0;
			kick_topology_q        <= 4'd0;
			vb_base_q              <= 32'd0;
			vtx_idx_q              <= 32'd0;
			sub_vtx_q              <= 2'd0;
			pt_slot_q              <= 6'd0;
			vtx_slots_0_q          <= 8'd0;
			vtx_slots_1_q          <= 8'd0;
			vtx_slots_2_q          <= 8'd0;
			fan_v0_slot_q          <= 6'd0;
			prim_cnt_q             <= 32'd0;
			pending_rsp_q          <= 1'b0;
			draw_vtx_off_q         <= 28'd0;
			next_vtx_q             <= 32'd0;
			next_vtx_end_q         <= 32'd0;
			is_last_q              <= 1'b0;
			p1_vld_q               <= 1'b0;
			ctrl_buf_vld_q         <= 1'b0;
			ctrl_skid_vld_q        <= 1'b0;
			ctrl_not_empty_q       <= 1'b1;
			kick_buf_vld_q         <= 1'b0;
			kick_skid_vld_q        <= 1'b0;
			kick_not_empty_q       <= 1'b1;
			abort_buf_vld_q        <= 1'b0;
			abort_skid_vld_q       <= 1'b0;
			abort_not_empty_q      <= 1'b1;
			rsp_buf_vld_q          <= 1'b0;
			rsp_skid_vld_q         <= 1'b0;
			rsp_not_empty_q        <= 1'b1;
			amb_req_buf_vld_q      <= 1'b0;
			amb_req_skid_vld_q     <= 1'b0;
			amb_req_already_done_q <= 1'b0;
			vl_buf_vld_q           <= 1'b0;
			vl_skid_vld_q          <= 1'b0;
			vl_already_done_q      <= 1'b0;
			prim_buf_vld_q         <= 1'b0;
			prim_skid_vld_q        <= 1'b0;
			prim_already_done_q    <= 1'b0;
			busy_buf_vld_q         <= 1'b0;
			busy_skid_vld_q        <= 1'b0;
			busy_already_done_q    <= 1'b0;
		end else begin
			if (p1_stage_done) begin
				fsm_q         <= fsm_d;
				pending_rsp_q <= ~p0_sw_rst & pending_rsp_d;
				if (kick_latch_en) begin
					kick_index_count_q   <= kick_index_count;
					kick_first_index_q   <= kick_first_index;
					kick_vertex_offset_q <= kick_vertex_offset;
					kick_topology_q      <= kick_topology;
					fan_v0_slot_q        <= pt_slot_q;
				end else if (draw_zero_en) begin
					kick_index_count_q   <= 32'd0;
					kick_first_index_q   <= 32'd0;
					kick_vertex_offset_q <= 32'd0;
					kick_topology_q      <= 4'd0;
					fan_v0_slot_q        <= 6'd0;
				end
				if (vtx_idx_en || draw_zero_en)     vtx_idx_q     <= vtx_idx_d;
				if (sub_vtx_en || draw_zero_en)     sub_vtx_q     <= sub_vtx_d;
				if (pt_slot_en)                     pt_slot_q     <= pt_slot_d;
				if (vtx_slots_en || draw_zero_en) begin
					vtx_slots_0_q <= vtx_slots_0_d;
					vtx_slots_1_q <= vtx_slots_1_d;
					vtx_slots_2_q <= vtx_slots_2_d;
				end
				if (prim_cnt_en || draw_zero_en)    prim_cnt_q    <= prim_cnt_d;
				if (draw_vtx_off_en || draw_zero_en) draw_vtx_off_q <= draw_vtx_off_d;
				if (next_vtx_latch_en) begin
					next_vtx_q     <= next_vtx;
					next_vtx_end_q <= next_vtx_end;
				end
				if (is_last_latch_en) is_last_q <= is_last_cmp;
			end
			if (vb_base_en) vb_base_q <= vb_base_d;

			if (stage0_rdy | p1_stage_done) p1_vld_q <= stage0_rdy;

			if (ctrl_skid_vld_en)
				ctrl_skid_vld_q <= ctrl_skid_data_en;
			if (ctrl_flop_rdy)
				ctrl_buf_vld_q <= _ctrl_r_vld;
			if (~ctrl_vld_any | stage0_rdy)
				ctrl_not_empty_q <= stage0_rdy;

			if (kick_skid_vld_en)
				kick_skid_vld_q <= kick_skid_data_en;
			if (kick_flop_rdy)
				kick_buf_vld_q <= _kick_r_vld;
			if ((p1_vld_q & ~kick_vld_any & idle_kick_ready) | p1_stage_done)
				kick_not_empty_q <= p1_stage_done;

			if (abort_skid_vld_en)
				abort_skid_vld_q <= abort_skid_data_en;
			if (abort_flop_rdy)
				abort_buf_vld_q <= _abort_r_vld;
			if (~abort_vld_any | stage0_rdy)
				abort_not_empty_q <= stage0_rdy;

			if (rsp_skid_vld_en)
				rsp_skid_vld_q <= rsp_skid_data_en;
			if (rsp_flop_rdy)
				rsp_buf_vld_q <= _amb_rsp_r_vld;
			if ((p1_vld_q & ~rsp_vld_any) | p1_stage_done)
				rsp_not_empty_q <= p1_stage_done;

			if (amb_req_skid_vld_en)
				amb_req_skid_vld_q <= amb_req_skid_data_en;
			if (amb_req_flop_rdy)
				amb_req_buf_vld_q <= amb_req_vld_buf;
			if (amb_req_load_en | amb_req_done_cycle)
				amb_req_already_done_q <= amb_req_load_en & ~amb_req_done_cycle;

			if (vl_skid_vld_en)
				vl_skid_vld_q <= vl_skid_data_en;
			if (vl_flop_rdy)
				vl_buf_vld_q <= vl_vld_buf;
			if (vl_load_en | vl_done_cycle)
				vl_already_done_q <= vl_load_en & ~vl_done_cycle;

			if (prim_skid_vld_en)
				prim_skid_vld_q <= prim_skid_data_en;
			if (prim_flop_rdy)
				prim_buf_vld_q <= prim_vld_buf;
			if (prim_load_en | prim_done_cycle)
				prim_already_done_q <= prim_load_en & ~prim_done_cycle;

			if (busy_skid_vld_en)
				busy_skid_vld_q <= busy_skid_data_en;
			if (busy_flop_rdy)
				busy_buf_vld_q <= busy_vld_buf;
			if (busy_load_en | busy_done_cycle)
				busy_already_done_q <= busy_load_en & ~busy_done_cycle;
		end
	end

	wire unused_ok = &{1'b0, unused_ctrl_bits, unused_kick_fields,
	                   unused_rsp_fields, unused_line_addr_lo,
	                   kick_first_index_q[31:28], kick_vertex_offset_q[31:28],
	                   rdata_shifted[511:32], sub_vtx_plus1[2]};

	/* =========================================================================
	 * 8. Pure Combinational Topology Lookup Functions
	 * ========================================================================= */
	function [1:0] prim_verts_lut;
		input [3:0] topo;
		begin
			case (topo)
			4'd0:    prim_verts_lut = 2'd1;
			4'd1,
			4'd2:    prim_verts_lut = 2'd2;
			default: prim_verts_lut = 2'd3;
			endcase
		end
	endfunction

	function [1:0] prim_kind_lut;
		input [3:0] topo;
		begin
			case (topo)
			4'd0:    prim_kind_lut = 2'd0;
			4'd1,
			4'd2:    prim_kind_lut = 2'd1;
			default: prim_kind_lut = 2'd2;
			endcase
		end
	endfunction

	function [1:0] prim_advance_lut;
		input [3:0] topo;
		begin
			case (topo)
			4'd0,
			4'd2,
			4'd4,
			4'd5:    prim_advance_lut = 2'd1;
			4'd1:    prim_advance_lut = 2'd2;
			default: prim_advance_lut = 2'd3;
			endcase
		end
	endfunction
	function [2:0] prim_adv_plus_verts_lut;
		input [3:0] topo;
		begin
			case (topo)
			4'd0:    prim_adv_plus_verts_lut = 3'd2;
			4'd2:    prim_adv_plus_verts_lut = 3'd3;
			4'd1,
			4'd4,
			4'd5:    prim_adv_plus_verts_lut = 3'd4;
			default: prim_adv_plus_verts_lut = 3'd6;
			endcase
		end
	endfunction
endmodule

`default_nettype wire
