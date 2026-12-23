/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_core: Render Output core (Stage 2 HR-refactored Base RTL, Verilog-2005).
 *   - 2-stage Class E pipeline (Stage 0: ctrl/abort/cfg/mul_rsp, Stage 1: ord/frag/amb_rsp)
 *   - 100% cycle-exact to XLS-generated Base RTL, arith-lint = 0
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
 *   mul_req_s [31:0] (RopMulReq):
 *     [31:16] a (frag.y), [15:0] b (cfg.pitch_bytes)
 *   mul_rsp_r [31:0] (u32):
 *     [31:0] row_off (y * pitch_bytes)
 *   amb_req_s [619:0] (AmbReq):
 *     [619] write, [618:585] line, [584:521] be, [520:9] wdata, [8:1] tag, [0] nocache
 *   amb_rsp_r [522:0] (AmbRsp):
 *     [522] write, [521:514] tag, [513:2] rdata, [1] error, [0] nocache
 *   occ_s [39:0] (u40):
 *     [39:0] occ_count
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [51:0]  ctrl_r,
	input  wire         ctrl_r_vld,
	output wire         ctrl_r_rdy,
	input  wire         abort_r,
	input  wire         abort_r_vld,
	output wire         abort_r_rdy,
	input  wire [101:0] cfg_r,
	input  wire         cfg_r_vld,
	output wire         cfg_r_rdy,
	input  wire [23:0]  ord_r,
	input  wire         ord_r_vld,
	output wire         ord_r_rdy,
	input  wire [379:0] frag_r,
	input  wire         frag_r_vld,
	output wire         frag_r_rdy,
	output wire [31:0]  mul_req_s,
	output wire         mul_req_s_vld,
	input  wire         mul_req_s_rdy,
	input  wire [31:0]  mul_rsp_r,
	input  wire         mul_rsp_r_vld,
	output wire         mul_rsp_r_rdy,
	output wire [619:0] amb_req_s,
	output wire         amb_req_s_vld,
	input  wire         amb_req_s_rdy,
	input  wire [522:0] amb_rsp_r,
	input  wire         amb_rsp_r_vld,
	output wire         amb_rsp_r_rdy,
	output wire [39:0]  occ_s,
	output wire         occ_s_vld,
	input  wire         occ_s_rdy
);
	localparam [2:0] ST_IDLE        = 3'd0;
	localparam [2:0] ST_MUL_REQ     = 3'd1;
	localparam [2:0] ST_MUL_RSP     = 3'd2;
	localparam [2:0] ST_WB_REQ      = 3'd3;
	localparam [2:0] ST_WB_RSP      = 3'd4;
	localparam [2:0] ST_ABORT_DRAIN = 3'd5;

	localparam [2:0] CMP_LESS   = 3'd1;
	localparam [2:0] CMP_EQUAL  = 3'd2;
	localparam [2:0] CMP_LEQUAL = 3'd3;
	localparam [2:0] CMP_NEQUAL = 3'd5;
	localparam [2:0] CMP_GEQUAL = 3'd6;
	localparam [2:0] CMP_ALWAYS = 3'd7;

	/* --------------------------------------------------------------------
	 * Input skid buffers
	 * ------------------------------------------------------------------ */
	reg  [51:0]  ctrl_in_data_q,    ctrl_in_skid_data_q;
	reg          ctrl_in_vld_q,     ctrl_in_skid_vld_q;
	reg          abort_in_data_q,   abort_in_skid_data_q;
	reg          abort_in_vld_q,    abort_in_skid_vld_q;
	reg  [101:0] cfg_in_data_q,     cfg_in_skid_data_q;
	reg          cfg_in_vld_q,      cfg_in_skid_vld_q;
	reg  [23:0]  ord_in_data_q,     ord_in_skid_data_q;
	reg          ord_in_vld_q,      ord_in_skid_vld_q;
	reg  [379:0] frag_in_data_q,    frag_in_skid_data_q;
	reg          frag_in_vld_q,     frag_in_skid_vld_q;
	reg  [31:0]  mul_rsp_in_data_q, mul_rsp_in_skid_data_q;
	reg          mul_rsp_in_vld_q,  mul_rsp_in_skid_vld_q;
	reg  [522:0] amb_rsp_in_data_q, amb_rsp_in_skid_data_q;
	reg          amb_rsp_in_vld_q,  amb_rsp_in_skid_vld_q;

	/* Receive-once-per-stage-activation latches */
	reg          ctrl_rx_open_q;
	reg          abort_rx_open_q;
	reg          cfg_rx_open_q;
	reg          ord_rx_open_q;
	reg          frag_rx_open_q;
	reg          mul_rsp_rx_open_q;
	reg          amb_rsp_rx_open_q;

	/* Stage 0 -> Stage 1 pipeline registers */
	reg          p1_inputs_valid_q;
	reg          p0_m_v_q;
	reg          p0_abort_active_q;
	reg          p0_sw_rst_req_q;
	reg          p0_no_sw_rst_q;
	reg          p0_abort_inactive_n_q;
	reg          p0_depth_test_off_q;
	reg  [15:0]  p0_pitch_bytes_q;
	reg  [39:0]  p0_color_plus_row_q;
	reg  [2:0]   p0_cmp_predec_q;

	/* Architectural configuration, FSM, and datapath state */
	reg  [2:0]   fsm_q;
	reg  [39:0]  color_base_q;
	reg  [15:0]  pitch_bytes_q;
	reg          depth_test_en_q;
	reg  [2:0]   depth_func_q;
	reg  [15:0]  frag_x_q;
	reg  [15:0]  frag_y_q;
	reg  [3:0]   frag_mask_q;
	reg  [127:0] frag_color_q;
	reg  [31:0]  frag_depth_q;
	reg  [15:0]  ord_seq_q;
	reg          has_ord_q;
	reg          has_frag_q;
	reg  [39:0]  wb_pa_q;
	reg  [39:0]  occ_count_q;
	reg          pending_mul_q;
	reg          pending_amb_q;

	/* Output skid buffers */
	reg  [31:0]  mul_req_out_data_q, mul_req_out_skid_data_q;
	reg          mul_req_out_vld_q,  mul_req_out_skid_vld_q;
	reg  [619:0] amb_req_out_data_q, amb_req_out_skid_data_q;
	reg          amb_req_out_vld_q,  amb_req_out_skid_vld_q;
	reg  [39:0]  occ_out_data_q,     occ_out_skid_data_q;
	reg          occ_out_vld_q,      occ_out_skid_vld_q;

	/* --------------------------------------------------------------------
	 * Stage 0: Input selection, boundary struct unpack & row_off add
	 * ------------------------------------------------------------------ */
	wire         p1_stage_done;
	wire         stage0_rdy = ~p1_inputs_valid_q | p1_stage_done;

	wire         ctrl_in_vld_or    = ctrl_in_vld_q    | ctrl_in_skid_vld_q;
	wire         abort_in_vld_or   = abort_in_vld_q   | abort_in_skid_vld_q;
	wire         cfg_in_vld_or     = cfg_in_vld_q     | cfg_in_skid_vld_q;
	wire         ord_in_vld_or     = ord_in_vld_q     | ord_in_skid_vld_q;
	wire         frag_in_vld_or    = frag_in_vld_q    | frag_in_skid_vld_q;
	wire         mul_rsp_in_vld_or = mul_rsp_in_vld_q | mul_rsp_in_skid_vld_q;
	wire         amb_rsp_in_vld_or = amb_rsp_in_vld_q | amb_rsp_in_skid_vld_q;

	wire [51:0]  ctrl_in_sel =
		ctrl_in_skid_vld_q    ? ctrl_in_skid_data_q    : ctrl_in_data_q;
	wire         abort_in_sel =
		abort_in_skid_vld_q   ? abort_in_skid_data_q   : abort_in_data_q;
	wire [101:0] cfg_in_sel =
		cfg_in_skid_vld_q     ? cfg_in_skid_data_q     : cfg_in_data_q;
	wire [23:0]  ord_in_sel =
		ord_in_skid_vld_q     ? ord_in_skid_data_q     : ord_in_data_q;
	wire [379:0] frag_in_sel =
		frag_in_skid_vld_q    ? frag_in_skid_data_q    : frag_in_data_q;
	wire [31:0]  mul_rsp_in_sel =
		mul_rsp_in_skid_vld_q ? mul_rsp_in_skid_data_q : mul_rsp_in_data_q;
	wire [522:0] amb_rsp_in_sel =
		amb_rsp_in_skid_vld_q ? amb_rsp_in_skid_data_q : amb_rsp_in_data_q;

	wire         ctrl_v  = ctrl_in_vld_or    & ctrl_rx_open_q;
	wire         abort_v = abort_in_vld_or   & abort_rx_open_q;
	wire         cfg_v   = cfg_in_vld_or     & cfg_rx_open_q;
	wire         m_v     = mul_rsp_in_vld_or & mul_rsp_rx_open_q;

	wire [51:0]  ctrl_word    = ctrl_v  ? ctrl_in_sel    : 52'd0;
	wire         abort_bit    = abort_v ? abort_in_sel   : 1'b0;
	wire [101:0] cfg_word     = cfg_v   ? cfg_in_sel     : 102'd0;
	wire [31:0]  mul_row_off  = m_v     ? mul_rsp_in_sel : 32'd0;

	/* Stage 0 boundary struct unpack */
	wire         ctrl_core_rst_n    = ctrl_word[0];
	wire         sw_rst_req         = ctrl_v & ~ctrl_core_rst_n;
	wire         abort_active       = abort_v & abort_bit;

	wire [39:0]  cfg_in_color_base  = cfg_word[101:62];
	wire [15:0]  cfg_in_pitch_bytes = cfg_word[21:6];
	wire         cfg_in_depth_en    = cfg_word[5];
	wire [2:0]   cfg_in_depth_func  = cfg_word[3:1];

	wire [39:0]  eff_color_base     = cfg_v ? cfg_in_color_base  : color_base_q;
	wire [15:0]  eff_pitch_bytes    = cfg_v ? cfg_in_pitch_bytes : pitch_bytes_q;
	wire         eff_depth_test_en  = cfg_v ? cfg_in_depth_en    : depth_test_en_q;
	wire [2:0]   eff_depth_func     = cfg_v ? cfg_in_depth_func  : depth_func_q;

	wire [39:0]  color_plus_row;
	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(40)) u_row_off_add (
		.a(eff_color_base), .b({8'h00, mul_row_off}), .ci(1'b0),
		.s(color_plus_row), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	wire [2:0] cmp_predec = {
		(eff_depth_func == CMP_EQUAL)  | (eff_depth_func == CMP_GEQUAL),
		(eff_depth_func == CMP_LESS)   | (eff_depth_func == CMP_NEQUAL),
		(eff_depth_func == CMP_ALWAYS) | (eff_depth_func == CMP_LEQUAL)
	};

	/* --------------------------------------------------------------------
	 * Stage 1: Combinational FSM & datapath
	 * ------------------------------------------------------------------ */
	wire         abort_or_drain = p0_abort_active_q | (fsm_q == ST_ABORT_DRAIN);
	wire         idle_rx_en     = p0_no_sw_rst_q & p0_abort_inactive_n_q & (fsm_q == ST_IDLE);

	wire         ord_rx_en      = idle_rx_en & ~has_ord_q;
	wire         frag_rx_en     = idle_rx_en & ~has_frag_q;
	wire         ord_rx_gate    = ord_rx_en  & ord_rx_open_q;
	wire         frag_rx_gate   = frag_rx_en & frag_rx_open_q;

	wire         ord_v          = ord_in_vld_or     & ord_rx_gate;
	wire         frag_v         = frag_in_vld_or    & frag_rx_gate;
	wire         rsp_v          = amb_rsp_in_vld_or & amb_rsp_rx_open_q;

	wire [23:0]  ord_word       = ord_v  ? ord_in_sel     : 24'd0;
	wire [379:0] frag_word      = frag_v ? frag_in_sel    : 380'd0;
	wire [522:0] rsp_word       = rsp_v  ? amb_rsp_in_sel : 523'd0;

	/* Stage 1 boundary struct unpack */
	wire [15:0]  ord_in_seq     = ord_word[23:8];
	wire [15:0]  frag_in_x      = frag_word[379:364];
	wire [15:0]  frag_in_y      = frag_word[363:348];
	wire [3:0]   frag_in_mask   = frag_word[347:344];
	wire [127:0] frag_in_color  = frag_word[343:216];
	wire [31:0]  frag_in_depth  = frag_word[215:184];
	wire         rsp_error      = rsp_word[1];

	wire         next_pmul      = pending_mul_q & ~p0_m_v_q;
	wire         next_pamb      = pending_amb_q & ~rsp_v;
	wire         any_pending    = next_pmul | next_pamb;

	wire         ord_ok         = has_ord_q  | ord_v;
	wire         frag_ok        = has_frag_q | frag_v;
	wire [3:0]   eff_frag_mask  = (~has_frag_q & frag_v) ? frag_in_mask        : frag_mask_q;
	wire [23:0]  eff_frag_depth = (~has_frag_q & frag_v) ? frag_in_depth[23:0] : frag_depth_q[23:0];

	wire         depth_all_ones = &eff_frag_depth;
	wire         depth_pass     = p0_depth_test_off_q | p0_cmp_predec_q[0] |
	                              (~depth_all_ones & p0_cmp_predec_q[1]) |
	                              ( depth_all_ones & p0_cmp_predec_q[2]);
	wire         depth_fail     = ~depth_pass;
	wire         drop_frag      = (eff_frag_mask == 4'h0) | depth_fail;

	/* Arithmetic & shifters via library cells (arith-lint = 0) */
	wire [1:0]   pop_hi;
	wire [1:0]   pop_lo;
	wire [2:0]   pop_sum;
	wire [39:0]  occ_count_inc;
	wire [37:0]  wb_pa_hi;
	wire [63:0]  wb_be_shifted;
	wire [511:0] wb_wdata_shifted;
	wire [5:0]   wb_off   = wb_pa_q[5:0];
	wire [8:0]   wb_shift = {wb_off, 3'b000};

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(2)) u_pop_hi (
		.a({1'b0, frag_mask_q[3]}), .b({1'b0, frag_mask_q[2]}), .ci(1'b0),
		.s(pop_hi), .co()
	);
	hw_add #(.W(2)) u_pop_lo (
		.a({1'b0, frag_mask_q[1]}), .b({1'b0, frag_mask_q[0]}), .ci(1'b0),
		.s(pop_lo), .co()
	);
	hw_add #(.W(3)) u_pop_sum (
		.a({1'b0, pop_hi}), .b({1'b0, pop_lo}), .ci(1'b0),
		.s(pop_sum), .co()
	);
	hw_add #(.W(40)) u_occ_add (
		.a(occ_count_q), .b({37'd0, pop_sum}), .ci(1'b0),
		.s(occ_count_inc), .co()
	);
	hw_add #(.W(38)) u_wb_pa_add (
		.a(p0_color_plus_row_q[39:2]), .b({22'd0, frag_x_q}), .ci(1'b0),
		.s(wb_pa_hi), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	hw_shift #(.W(64), .SW(6), .DIR(2)) u_wb_be_shl (
		.a(64'h0000_0000_0000_000f), .amt(wb_off), .left(1'b1), .arith(1'b0),
		.y(wb_be_shifted)
	);
	hw_shift #(.W(512), .SW(9), .DIR(2)) u_wb_wdata_shl (
		.a({480'd0, frag_color_q[31:0]}), .amt(wb_shift), .left(1'b1), .arith(1'b0),
		.y(wb_wdata_shifted)
	);

	wire [39:0]  wb_pa_next = {wb_pa_hi, p0_color_plus_row_q[1:0]};
	wire [39:0]  wb_next_occ = rsp_error ? occ_count_q : occ_count_inc;

	reg  [2:0]   fsm_d;
	reg          fsm_en;
	reg  [15:0]  frag_x_d;
	reg  [15:0]  frag_y_d;
	reg  [3:0]   frag_mask_d;
	reg  [127:0] frag_color_d;
	reg  [31:0]  frag_depth_d;
	reg          frag_en;
	reg  [15:0]  ord_seq_d;
	reg          ord_seq_en;
	reg          has_ord_d;
	reg          has_frag_d;
	reg  [39:0]  wb_pa_d;
	reg          wb_pa_en;
	reg  [39:0]  occ_count_d;
	reg          occ_count_en;
	reg          pending_mul_d;
	reg          pending_amb_d;

	reg          mul_req_s_req;
	reg          amb_req_s_req;
	reg          occ_s_req;
	reg  [39:0]  occ_s_val;

	always @(*) begin
		fsm_d         = fsm_q;
		fsm_en        = 1'b0;
		frag_x_d      = frag_x_q;
		frag_y_d      = frag_y_q;
		frag_mask_d   = frag_mask_q;
		frag_color_d  = frag_color_q;
		frag_depth_d  = frag_depth_q;
		frag_en       = 1'b0;
		ord_seq_d     = ord_seq_q;
		ord_seq_en    = 1'b0;
		has_ord_d     = has_ord_q;
		has_frag_d    = has_frag_q;
		wb_pa_d       = wb_pa_q;
		wb_pa_en      = 1'b0;
		occ_count_d   = occ_count_q;
		occ_count_en  = 1'b0;
		pending_mul_d = pending_mul_q;
		pending_amb_d = pending_amb_q;

		mul_req_s_req = 1'b0;
		amb_req_s_req = 1'b0;
		occ_s_req     = 1'b0;
		occ_s_val     = occ_count_q;

		if (p0_sw_rst_req_q) begin
			fsm_d         = ST_IDLE;
			fsm_en        = 1'b1;
			frag_x_d      = 16'd0;
			frag_y_d      = 16'd0;
			frag_mask_d   = 4'd0;
			frag_color_d  = 128'd0;
			frag_depth_d  = 32'd0;
			frag_en       = 1'b1;
			ord_seq_d     = 16'd0;
			ord_seq_en    = 1'b1;
			has_ord_d     = 1'b0;
			has_frag_d    = 1'b0;
			wb_pa_d       = 40'd0;
			wb_pa_en      = 1'b1;
			occ_count_d   = 40'd0;
			occ_count_en  = 1'b1;
			pending_mul_d = 1'b0;
			pending_amb_d = 1'b0;
		end else if (abort_or_drain) begin
			pending_mul_d = next_pmul;
			pending_amb_d = next_pamb;
			if (!any_pending) begin
				fsm_d        = ST_IDLE;
				fsm_en       = 1'b1;
				frag_x_d     = 16'd0;
				frag_y_d     = 16'd0;
				frag_mask_d  = 4'd0;
				frag_color_d = 128'd0;
				frag_depth_d = 32'd0;
				frag_en      = 1'b1;
				ord_seq_d    = 16'd0;
				ord_seq_en   = 1'b1;
				has_ord_d    = 1'b0;
				has_frag_d   = 1'b0;
				wb_pa_d      = 40'd0;
				wb_pa_en     = 1'b1;
			end else begin
				fsm_d        = ST_ABORT_DRAIN;
				fsm_en       = 1'b1;
				if (p0_abort_active_q) begin
					frag_x_d     = 16'd0;
					frag_y_d     = 16'd0;
					frag_mask_d  = 4'd0;
					frag_color_d = 128'd0;
					frag_depth_d = 32'd0;
					frag_en      = 1'b1;
					ord_seq_d    = 16'd0;
					ord_seq_en   = 1'b1;
					has_ord_d    = 1'b0;
					has_frag_d   = 1'b0;
					wb_pa_d      = 40'd0;
					wb_pa_en     = 1'b1;
				end
			end
		end else begin
			case (fsm_q)
			ST_IDLE: begin
				if (ord_ok && frag_ok) begin
					has_ord_d  = 1'b0;
					has_frag_d = 1'b0;
					if (drop_frag) begin
						occ_s_req = 1'b1;
						occ_s_val = occ_count_q;
						fsm_d     = ST_IDLE;
						fsm_en    = 1'b1;
					end else begin
						fsm_d  = ST_MUL_REQ;
						fsm_en = 1'b1;
						if (~has_frag_q && frag_v) begin
							frag_x_d     = frag_in_x;
							frag_y_d     = frag_in_y;
							frag_mask_d  = frag_in_mask;
							frag_color_d = frag_in_color;
							frag_depth_d = frag_in_depth;
							frag_en      = 1'b1;
						end
						if (~has_ord_q && ord_v) begin
							ord_seq_d  = ord_in_seq;
							ord_seq_en = 1'b1;
						end
					end
				end else begin
					has_ord_d  = ord_ok;
					has_frag_d = frag_ok;
					if (~has_frag_q && frag_v) begin
						frag_x_d     = frag_in_x;
						frag_y_d     = frag_in_y;
						frag_mask_d  = frag_in_mask;
						frag_color_d = frag_in_color;
						frag_depth_d = frag_in_depth;
						frag_en      = 1'b1;
					end
					if (~has_ord_q && ord_v) begin
						ord_seq_d  = ord_in_seq;
						ord_seq_en = 1'b1;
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
				if (p0_m_v_q) begin
					wb_pa_d       = wb_pa_next;
					wb_pa_en      = 1'b1;
					pending_mul_d = 1'b0;
					fsm_d         = ST_WB_REQ;
					fsm_en        = 1'b1;
				end
			end
			ST_WB_REQ: begin
				amb_req_s_req = 1'b1;
				fsm_d         = ST_WB_RSP;
				fsm_en        = 1'b1;
				pending_amb_d = 1'b1;
			end
			ST_WB_RSP: begin
				if (rsp_v) begin
					pending_amb_d = 1'b0;
					occ_s_req     = 1'b1;
					occ_s_val     = wb_next_occ;
					if (!rsp_error) begin
						occ_count_d  = occ_count_inc;
						occ_count_en = 1'b1;
					end
					fsm_d         = ST_IDLE;
					fsm_en        = 1'b1;
				end
			end
			default: begin
				fsm_d  = ST_IDLE;
				fsm_en = 1'b1;
			end
			endcase
		end
	end

	/* --------------------------------------------------------------------
	 * Output skid control & pipeline handshake
	 * ------------------------------------------------------------------ */
	wire mul_req_flop_rdy = ~mul_req_out_skid_vld_q | ~mul_req_out_vld_q;
	wire amb_req_flop_rdy = ~amb_req_out_skid_vld_q | ~amb_req_out_vld_q;
	wire occ_flop_rdy     = ~occ_out_skid_vld_q     | ~occ_out_vld_q;

	wire active_outputs_ready =
		(amb_req_flop_rdy | ~amb_req_s_req) &
		(mul_req_flop_rdy | ~mul_req_s_req) &
		(occ_flop_rdy     | ~occ_s_req);

	assign p1_stage_done = p1_inputs_valid_q & active_outputs_ready;

	wire [31:0]  mul_req_buf = {frag_y_q, p0_pitch_bytes_q};
	wire [619:0] amb_req_buf = {
		1'b1,
		wb_pa_q[39:6],
		wb_be_shifted,
		wb_wdata_shifted,
		ord_seq_q[7:0],
		1'b0
	};
	wire [39:0]  occ_buf     = occ_s_val;

	wire mul_req_vld_buf = p1_inputs_valid_q & mul_req_s_req;
	wire amb_req_vld_buf = p1_inputs_valid_q & amb_req_s_req;
	wire occ_vld_buf     = p1_inputs_valid_q & occ_s_req;

	/* Input skid handshake wires */
	wire ctrl_to_rdy    = stage0_rdy    & ctrl_rx_open_q;
	wire abort_to_rdy   = stage0_rdy    & abort_rx_open_q;
	wire cfg_to_rdy     = stage0_rdy    & cfg_rx_open_q;
	wire mul_rsp_to_rdy = stage0_rdy    & mul_rsp_rx_open_q;
	wire ord_to_rdy     = p1_stage_done & ord_rx_gate;
	wire frag_to_rdy    = p1_stage_done & frag_rx_gate;
	wire amb_rsp_to_rdy = p1_stage_done & amb_rsp_rx_open_q;

	wire ctrl_from_skid_rdy    = ~ctrl_in_skid_vld_q;
	wire abort_from_skid_rdy   = ~abort_in_skid_vld_q;
	wire cfg_from_skid_rdy     = ~cfg_in_skid_vld_q;
	wire ord_from_skid_rdy     = ~ord_in_skid_vld_q;
	wire frag_from_skid_rdy    = ~frag_in_skid_vld_q;
	wire mul_rsp_from_skid_rdy = ~mul_rsp_in_skid_vld_q;
	wire amb_rsp_from_skid_rdy = ~amb_rsp_in_skid_vld_q;

	wire ctrl_flop_rdy    = ctrl_from_skid_rdy    | ~ctrl_in_vld_q;
	wire abort_flop_rdy   = abort_from_skid_rdy   | ~abort_in_vld_q;
	wire cfg_flop_rdy     = cfg_from_skid_rdy     | ~cfg_in_vld_q;
	wire ord_flop_rdy     = ord_from_skid_rdy     | ~ord_in_vld_q;
	wire frag_flop_rdy    = frag_from_skid_rdy    | ~frag_in_vld_q;
	wire mul_rsp_flop_rdy = mul_rsp_from_skid_rdy | ~mul_rsp_in_vld_q;
	wire amb_rsp_flop_rdy = amb_rsp_from_skid_rdy | ~amb_rsp_in_vld_q;

	wire ctrl_skid_data_en    = ctrl_in_vld_q    & ctrl_from_skid_rdy    & ~ctrl_to_rdy;
	wire abort_skid_data_en   = abort_in_vld_q   & abort_from_skid_rdy   & ~abort_to_rdy;
	wire cfg_skid_data_en     = cfg_in_vld_q     & cfg_from_skid_rdy     & ~cfg_to_rdy;
	wire ord_skid_data_en     = ord_in_vld_q     & ord_from_skid_rdy     & ~ord_to_rdy;
	wire frag_skid_data_en    = frag_in_vld_q    & frag_from_skid_rdy    & ~frag_to_rdy;
	wire mul_rsp_skid_data_en = mul_rsp_in_vld_q & mul_rsp_from_skid_rdy & ~mul_rsp_to_rdy;
	wire amb_rsp_skid_data_en = amb_rsp_in_vld_q & amb_rsp_from_skid_rdy & ~amb_rsp_to_rdy;

	wire ctrl_skid_vld_en    = ctrl_skid_data_en    | (ctrl_in_skid_vld_q    & ctrl_to_rdy);
	wire abort_skid_vld_en   = abort_skid_data_en   | (abort_in_skid_vld_q   & abort_to_rdy);
	wire cfg_skid_vld_en     = cfg_skid_data_en     | (cfg_in_skid_vld_q     & cfg_to_rdy);
	wire ord_skid_vld_en     = ord_skid_data_en     | (ord_in_skid_vld_q     & ord_to_rdy);
	wire frag_skid_vld_en    = frag_skid_data_en    | (frag_in_skid_vld_q    & frag_to_rdy);
	wire mul_rsp_skid_vld_en = mul_rsp_skid_data_en | (mul_rsp_in_skid_vld_q & mul_rsp_to_rdy);
	wire amb_rsp_skid_vld_en = amb_rsp_skid_data_en | (amb_rsp_in_skid_vld_q & amb_rsp_to_rdy);

	/* Output skid handshake wires */
	wire mul_req_from_skid_rdy = ~mul_req_out_skid_vld_q;
	wire amb_req_from_skid_rdy = ~amb_req_out_skid_vld_q;
	wire occ_from_skid_rdy     = ~occ_out_skid_vld_q;

	wire mul_req_skid_data_en = mul_req_out_vld_q & mul_req_from_skid_rdy & ~mul_req_s_rdy;
	wire amb_req_skid_data_en = amb_req_out_vld_q & amb_req_from_skid_rdy & ~amb_req_s_rdy;
	wire occ_skid_data_en     = occ_out_vld_q     & occ_from_skid_rdy     & ~occ_s_rdy;

	wire mul_req_skid_vld_en = mul_req_skid_data_en | (mul_req_out_skid_vld_q & mul_req_s_rdy);
	wire amb_req_skid_vld_en = amb_req_skid_data_en | (amb_req_out_skid_vld_q & amb_req_s_rdy);
	wire occ_skid_vld_en     = occ_skid_data_en     | (occ_out_skid_vld_q     & occ_s_rdy);

	/* --------------------------------------------------------------------
	 * Sequential registers
	 * ------------------------------------------------------------------ */
	always @(posedge clk) begin
		if (stage0_rdy) begin
			p0_m_v_q              <= m_v;
			p0_abort_active_q     <= abort_active;
			p0_sw_rst_req_q       <= sw_rst_req;
			p0_no_sw_rst_q        <= ~sw_rst_req;
			p0_abort_inactive_n_q <= ~abort_active;
			p0_depth_test_off_q   <= ~eff_depth_test_en;
			p0_pitch_bytes_q      <= eff_pitch_bytes;
			p0_color_plus_row_q   <= color_plus_row;
			p0_cmp_predec_q       <= cmp_predec;
		end

		if (ctrl_skid_data_en)    ctrl_in_skid_data_q    <= ctrl_in_data_q;
		if (ctrl_r_vld & ctrl_flop_rdy)       ctrl_in_data_q <= ctrl_r;
		if (abort_skid_data_en)   abort_in_skid_data_q   <= abort_in_data_q;
		if (abort_r_vld & abort_flop_rdy)     abort_in_data_q <= abort_r;
		if (cfg_skid_data_en)     cfg_in_skid_data_q     <= cfg_in_data_q;
		if (cfg_r_vld & cfg_flop_rdy)         cfg_in_data_q <= cfg_r;
		if (ord_skid_data_en)     ord_in_skid_data_q     <= ord_in_data_q;
		if (ord_r_vld & ord_flop_rdy)         ord_in_data_q <= ord_r;
		if (frag_skid_data_en)    frag_in_skid_data_q    <= frag_in_data_q;
		if (frag_r_vld & frag_flop_rdy)       frag_in_data_q <= frag_r;
		if (mul_rsp_skid_data_en) mul_rsp_in_skid_data_q <= mul_rsp_in_data_q;
		if (mul_rsp_r_vld & mul_rsp_flop_rdy) mul_rsp_in_data_q <= mul_rsp_r;
		if (amb_rsp_skid_data_en) amb_rsp_in_skid_data_q <= amb_rsp_in_data_q;
		if (amb_rsp_r_vld & amb_rsp_flop_rdy) amb_rsp_in_data_q <= amb_rsp_r;

		if (mul_req_skid_data_en) mul_req_out_skid_data_q <= mul_req_out_data_q;
		if (mul_req_vld_buf & mul_req_flop_rdy) mul_req_out_data_q <= mul_req_buf;
		if (amb_req_skid_data_en) amb_req_out_skid_data_q <= amb_req_out_data_q;
		if (amb_req_vld_buf & amb_req_flop_rdy) amb_req_out_data_q <= amb_req_buf;
		if (occ_skid_data_en)     occ_out_skid_data_q     <= occ_out_data_q;
		if (occ_vld_buf & occ_flop_rdy)         occ_out_data_q <= occ_buf;
	end

	always @(posedge clk) begin
		if (!rst_n) begin
			fsm_q                  <= ST_IDLE;
			color_base_q           <= 40'd0;
			pitch_bytes_q          <= 16'd0;
			depth_test_en_q        <= 1'b0;
			depth_func_q           <= 3'd0;
			frag_x_q               <= 16'd0;
			frag_y_q               <= 16'd0;
			frag_mask_q            <= 4'd0;
			frag_color_q           <= 128'd0;
			frag_depth_q           <= 32'd0;
			ord_seq_q              <= 16'd0;
			has_ord_q              <= 1'b0;
			has_frag_q             <= 1'b0;
			wb_pa_q                <= 40'd0;
			occ_count_q            <= 40'd0;
			pending_mul_q          <= 1'b0;
			pending_amb_q          <= 1'b0;
			ctrl_rx_open_q         <= 1'b1;
			abort_rx_open_q        <= 1'b1;
			cfg_rx_open_q          <= 1'b1;
			ord_rx_open_q          <= 1'b1;
			frag_rx_open_q         <= 1'b1;
			mul_rsp_rx_open_q      <= 1'b1;
			amb_rsp_rx_open_q      <= 1'b1;
			ctrl_in_vld_q          <= 1'b0;
			ctrl_in_skid_vld_q     <= 1'b0;
			abort_in_vld_q         <= 1'b0;
			abort_in_skid_vld_q    <= 1'b0;
			cfg_in_vld_q           <= 1'b0;
			cfg_in_skid_vld_q      <= 1'b0;
			ord_in_vld_q           <= 1'b0;
			ord_in_skid_vld_q      <= 1'b0;
			frag_in_vld_q          <= 1'b0;
			frag_in_skid_vld_q     <= 1'b0;
			mul_rsp_in_vld_q       <= 1'b0;
			mul_rsp_in_skid_vld_q  <= 1'b0;
			amb_rsp_in_vld_q       <= 1'b0;
			amb_rsp_in_skid_vld_q  <= 1'b0;
			mul_req_out_vld_q      <= 1'b0;
			mul_req_out_skid_vld_q <= 1'b0;
			amb_req_out_vld_q      <= 1'b0;
			amb_req_out_skid_vld_q <= 1'b0;
			occ_out_vld_q          <= 1'b0;
			occ_out_skid_vld_q     <= 1'b0;
			p1_inputs_valid_q      <= 1'b0;
		end else begin
			if (stage0_rdy && cfg_v) begin
				color_base_q    <= cfg_in_color_base;
				pitch_bytes_q   <= cfg_in_pitch_bytes;
				depth_test_en_q <= cfg_in_depth_en;
				depth_func_q    <= cfg_in_depth_func;
			end

			if (p1_stage_done) begin
				if (fsm_en) fsm_q <= fsm_d;
				if (frag_en) begin
					frag_x_q     <= frag_x_d;
					frag_y_q     <= frag_y_d;
					frag_mask_q  <= frag_mask_d;
					frag_color_q <= frag_color_d;
					frag_depth_q <= frag_depth_d;
				end
				if (ord_seq_en)   ord_seq_q     <= ord_seq_d;
				has_ord_q     <= has_ord_d;
				has_frag_q    <= has_frag_d;
				if (wb_pa_en)     wb_pa_q       <= wb_pa_d;
				if (occ_count_en) occ_count_q   <= occ_count_d;
				pending_mul_q <= pending_mul_d;
				pending_amb_q <= pending_amb_d;
			end

			if (~ctrl_in_vld_or    | stage0_rdy) ctrl_rx_open_q    <= stage0_rdy;
			if (~abort_in_vld_or   | stage0_rdy) abort_rx_open_q   <= stage0_rdy;
			if (~cfg_in_vld_or     | stage0_rdy) cfg_rx_open_q     <= stage0_rdy;
			if (~mul_rsp_in_vld_or | stage0_rdy) mul_rsp_rx_open_q <= stage0_rdy;
			if ((p1_inputs_valid_q & ~ord_in_vld_or  & ord_rx_en)  | p1_stage_done)
				ord_rx_open_q  <= p1_stage_done;
			if ((p1_inputs_valid_q & ~frag_in_vld_or & frag_rx_en) | p1_stage_done)
				frag_rx_open_q <= p1_stage_done;
			if ((p1_inputs_valid_q & ~amb_rsp_in_vld_or) | p1_stage_done)
				amb_rsp_rx_open_q <= p1_stage_done;

			if (ctrl_skid_vld_en)    ctrl_in_skid_vld_q    <= ctrl_from_skid_rdy;
			if (ctrl_flop_rdy)       ctrl_in_vld_q         <= ctrl_r_vld;
			if (abort_skid_vld_en)   abort_in_skid_vld_q   <= abort_from_skid_rdy;
			if (abort_flop_rdy)      abort_in_vld_q        <= abort_r_vld;
			if (cfg_skid_vld_en)     cfg_in_skid_vld_q     <= cfg_from_skid_rdy;
			if (cfg_flop_rdy)        cfg_in_vld_q          <= cfg_r_vld;
			if (ord_skid_vld_en)     ord_in_skid_vld_q     <= ord_from_skid_rdy;
			if (ord_flop_rdy)        ord_in_vld_q          <= ord_r_vld;
			if (frag_skid_vld_en)    frag_in_skid_vld_q    <= frag_from_skid_rdy;
			if (frag_flop_rdy)       frag_in_vld_q         <= frag_r_vld;
			if (mul_rsp_skid_vld_en) mul_rsp_in_skid_vld_q <= mul_rsp_from_skid_rdy;
			if (mul_rsp_flop_rdy)    mul_rsp_in_vld_q      <= mul_rsp_r_vld;
			if (amb_rsp_skid_vld_en) amb_rsp_in_skid_vld_q <= amb_rsp_from_skid_rdy;
			if (amb_rsp_flop_rdy)    amb_rsp_in_vld_q      <= amb_rsp_r_vld;

			if (mul_req_skid_vld_en) mul_req_out_skid_vld_q <= mul_req_from_skid_rdy;
			if (mul_req_flop_rdy)    mul_req_out_vld_q      <= mul_req_vld_buf;
			if (amb_req_skid_vld_en) amb_req_out_skid_vld_q <= amb_req_from_skid_rdy;
			if (amb_req_flop_rdy)    amb_req_out_vld_q      <= amb_req_vld_buf;
			if (occ_skid_vld_en)     occ_out_skid_vld_q     <= occ_from_skid_rdy;
			if (occ_flop_rdy)        occ_out_vld_q          <= occ_vld_buf;

			if (stage0_rdy | p1_stage_done) p1_inputs_valid_q <= stage0_rdy;
		end
	end

	assign ctrl_r_rdy    = ctrl_flop_rdy;
	assign abort_r_rdy   = abort_flop_rdy;
	assign cfg_r_rdy     = cfg_flop_rdy;
	assign ord_r_rdy     = ord_flop_rdy;
	assign frag_r_rdy    = frag_flop_rdy;
	assign mul_rsp_r_rdy = mul_rsp_flop_rdy;
	assign amb_rsp_r_rdy = amb_rsp_flop_rdy;

	assign mul_req_s     = mul_req_out_skid_vld_q ? mul_req_out_skid_data_q : mul_req_out_data_q;
	assign mul_req_s_vld = mul_req_out_vld_q      | mul_req_out_skid_vld_q;
	assign amb_req_s     = amb_req_out_skid_vld_q ? amb_req_out_skid_data_q : amb_req_out_data_q;
	assign amb_req_s_vld = amb_req_out_vld_q      | amb_req_out_skid_vld_q;
	assign occ_s         = occ_out_skid_vld_q     ? occ_out_skid_data_q     : occ_out_data_q;
	assign occ_s_vld     = occ_out_vld_q          | occ_out_skid_vld_q;

	wire unused_ok = &{
		1'b0,
		ctrl_word[51:1],
		cfg_word[61:22],
		cfg_word[4],
		cfg_word[0],
		ord_word[7:0],
		frag_word[183:0],
		frag_in_depth[31:24],
		frag_depth_q[31:24],
		frag_color_q[127:32],
		ord_seq_q[15:8],
		rsp_word[522:2],
		rsp_word[0]
	};
endmodule

`default_nettype wire
