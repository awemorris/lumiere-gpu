/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_core: Memory Controller & Ring Interconnect core
 *              (Stage 2 HR-refactored Base RTL, Verilog-2005, arith-lint = 0).
 *
 * Boundary Struct Bit-Maps (MSB-first, matching mc.x / gpu_types.x):
 *   ctrl_r [3:0] (McCtrl):
 *     [3] quiesce, [2] flush, [1] dc_urgent, [0] dc_panic
 *   dc_req_r / cp_req_r [619:0] (AmbReq):
 *     [619] write, [618:585] line, [584:521] be, [520:9] wdata, [8:1] tag, [0] nocache
 *   ring_req_r [623:0] (RingReq):
 *     [623:620] client_id, [619:0] req (AmbReq)
 *   dc_rsp_s / cp_rsp_s [522:0] (AmbRsp):
 *     [522] write, [521:514] tag, [513:2] rdata, [1] error, [0] nocache
 *   unit_rsp_s [526:0] (RingRsp):
 *     [526:523] client_id, [522:0] rsp (AmbRsp)
 *   axi_req_s [654:0] (AxiMemReq):
 *     [654] id, [653] write, [652:589] addr, [588:525] wstrb, [524:13] wdata,
 *     [12:9] client_id, [8:1] tag, [0] nocache
 *   axi_rsp_r [527:0] (AxiMemRsp):
 *     [527] id, [526] write, [525:14] rdata, [13] error, [12:9] client_id,
 *     [8:1] tag, [0] nocache
 *   mc_idle_s (bool):
 *     [0] mc_idle
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [3:0]   ctrl_r,
	input  wire         ctrl_r_vld,
	output wire         ctrl_r_rdy,
	input  wire [619:0] dc_req_r,
	input  wire         dc_req_r_vld,
	output wire         dc_req_r_rdy,
	output wire [522:0] dc_rsp_s,
	output wire         dc_rsp_s_vld,
	input  wire         dc_rsp_s_rdy,
	input  wire [619:0] cp_req_r,
	input  wire         cp_req_r_vld,
	output wire         cp_req_r_rdy,
	output wire [522:0] cp_rsp_s,
	output wire         cp_rsp_s_vld,
	input  wire         cp_rsp_s_rdy,
	input  wire [623:0] ring_req_r,
	input  wire         ring_req_r_vld,
	output wire         ring_req_r_rdy,
	output wire [526:0] unit_rsp_s,
	output wire         unit_rsp_s_vld,
	input  wire         unit_rsp_s_rdy,
	output wire [654:0] axi_req_s,
	output wire         axi_req_s_vld,
	input  wire         axi_req_s_rdy,
	input  wire [527:0] axi_rsp_r,
	input  wire         axi_rsp_r_vld,
	output wire         axi_rsp_r_rdy,
	output wire         mc_idle_s,
	output wire         mc_idle_s_vld,
	input  wire         mc_idle_s_rdy
);
	localparam [3:0]  CLIENT_CP      = 4'h0;
	localparam [3:0]  CLIENT_BLT     = 4'h1;
	localparam [3:0]  CLIENT_DC      = 4'h9;
	localparam [33:0] APERTURE_LINES = 34'h0_0300_0000;

	/* Arbitration event codes for Stage 1 combinational case */
	localparam [2:0] ARB_NONE = 3'd0;
	localparam [2:0] ARB_AXIR = 3'd1;
	localparam [2:0] ARB_DC   = 3'd2;
	localparam [2:0] ARB_CP   = 3'd3;
	localparam [2:0] ARB_RING = 3'd4;

	/* --------------------------------------------------------------------
	 * Input skid buffers (ctrl_r, axi_rsp_r, dc_req_r, cp_req_r, ring_req_r)
	 * ------------------------------------------------------------------ */
	reg  [3:0]   ctrl_in_data_q,     ctrl_in_skid_data_q;
	reg          ctrl_in_vld_q,      ctrl_in_skid_vld_q;
	reg  [527:0] axi_rsp_in_data_q,  axi_rsp_in_skid_data_q;
	reg          axi_rsp_in_vld_q,   axi_rsp_in_skid_vld_q;
	reg  [619:0] dc_req_in_data_q,   dc_req_in_skid_data_q;
	reg          dc_req_in_vld_q,    dc_req_in_skid_vld_q;
	reg  [619:0] cp_req_in_data_q,   cp_req_in_skid_data_q;
	reg          cp_req_in_vld_q,    cp_req_in_skid_vld_q;
	reg  [623:0] ring_req_in_data_q, ring_req_in_skid_data_q;
	reg          ring_req_in_vld_q,  ring_req_in_skid_vld_q;

	/* Receive-once-per-stage-activation latches */
	reg          ctrl_rx_open_q;
	reg          axi_rsp_rx_open_q;
	reg          dc_req_rx_open_q;
	reg          cp_req_rx_open_q;
	reg          ring_req_rx_open_q;

	/* Stage 0 -> Stage 1 pipeline registers */
	reg          p1_inputs_valid_q;
	reg          p2_valid_q;
	reg          p2_axi_req_req_q;
	reg          p2_dc_rsp_req_q;
	reg          p2_cp_rsp_req_q;
	reg          p2_unit_rsp_req_q;
	reg          p2_mc_idle_req_q;
	reg          p2_mc_idle_val_q;
	reg  [654:0] p2_payload_q;
	reg          p0_axir_v_q;
	reg  [3:0]   p0_axir_client_id_q;
	reg          p0_axir_write_q;
	reg  [7:0]   p0_axir_tag_q;
	reg  [511:0] p0_axir_rdata_q;
	reg          p0_axir_error_q;
	reg          p0_axir_nocache_q;

	reg          p0_dc_v_q;
	reg          p0_dc_req_write_q;
	reg  [33:0]  p0_dc_req_line_q;
	reg  [63:0]  p0_dc_req_be_q;
	reg  [511:0] p0_dc_req_wdata_q;
	reg  [7:0]   p0_dc_req_tag_q;
	reg          p0_dc_req_nocache_q;

	reg          p0_cp_v_q;
	reg          p0_cp_req_write_q;
	reg  [33:0]  p0_cp_req_line_q;
	reg  [63:0]  p0_cp_req_be_q;
	reg  [511:0] p0_cp_req_wdata_q;
	reg  [7:0]   p0_cp_req_tag_q;
	reg          p0_cp_req_nocache_q;

	reg          p0_unit_ok_q;
	reg          p0_dc_panic_n_q;
	reg          p0_ring_req_allow_q;

	/* Architectural MC state */
	reg          ctrl_quiesce_q;
	reg          ctrl_dc_urgent_q;
	reg          ctrl_dc_panic_q;
	reg  [7:0]   inflight_non_dc_q;

	/* Output send completion trackers */
	reg          axi_req_done_q;
	reg          cp_rsp_done_q;
	reg          dc_rsp_done_q;
	reg          mc_idle_done_q;
	reg          unit_rsp_done_q;

	/* Output skid buffers */
	reg  [654:0] axi_req_out_data_q,  axi_req_out_skid_data_q;
	reg          axi_req_out_vld_q,   axi_req_out_skid_vld_q;
	reg  [522:0] cp_rsp_out_data_q,   cp_rsp_out_skid_data_q;
	reg          cp_rsp_out_vld_q,    cp_rsp_out_skid_vld_q;
	reg  [522:0] dc_rsp_out_data_q,   dc_rsp_out_skid_data_q;
	reg          dc_rsp_out_vld_q,    dc_rsp_out_skid_vld_q;
	reg          mc_idle_out_data_q,  mc_idle_out_skid_data_q;
	reg          mc_idle_out_vld_q,   mc_idle_out_skid_vld_q;
	reg  [526:0] unit_rsp_out_data_q, unit_rsp_out_skid_data_q;
	reg          unit_rsp_out_vld_q,  unit_rsp_out_skid_vld_q;

	/* --------------------------------------------------------------------
	 * Stage 0: Input selection, QoS gating & boundary struct unpack
	 * ------------------------------------------------------------------ */
	wire         p1_stage_done;
	wire         stage1_rdy;
	wire         stage0_rdy = ~p1_inputs_valid_q | p1_stage_done;

	wire         ctrl_in_vld_or     = ctrl_in_vld_q     | ctrl_in_skid_vld_q;
	wire         axi_rsp_in_vld_or  = axi_rsp_in_vld_q  | axi_rsp_in_skid_vld_q;
	wire         dc_req_in_vld_or   = dc_req_in_vld_q   | dc_req_in_skid_vld_q;
	wire         cp_req_in_vld_or   = cp_req_in_vld_q   | cp_req_in_skid_vld_q;
	wire         ring_req_in_vld_or = ring_req_in_vld_q | ring_req_in_skid_vld_q;

	wire [3:0]   ctrl_in_sel =
		ctrl_in_skid_vld_q     ? ctrl_in_skid_data_q     : ctrl_in_data_q;
	wire [527:0] axi_rsp_in_sel =
		axi_rsp_in_skid_vld_q  ? axi_rsp_in_skid_data_q  : axi_rsp_in_data_q;
	wire [619:0] dc_req_in_sel =
		dc_req_in_skid_vld_q   ? dc_req_in_skid_data_q   : dc_req_in_data_q;
	wire [619:0] cp_req_in_sel =
		cp_req_in_skid_vld_q   ? cp_req_in_skid_data_q   : cp_req_in_data_q;
	wire [623:0] ring_req_in_sel =
		ring_req_in_skid_vld_q ? ring_req_in_skid_data_q : ring_req_in_data_q;

	wire         ctrl_v             = ctrl_in_vld_or    & ctrl_rx_open_q;
	wire [3:0]   ctrl_word          = ctrl_v ? ctrl_in_sel : 4'd0;
	wire         ctrl_quiesce       = ctrl_word[3];
	wire         ctrl_flush         = ctrl_word[2];
	wire         ctrl_dc_urgent     = ctrl_word[1];
	wire         ctrl_dc_panic      = ctrl_word[0];

	wire         eff_ctrl_quiesce   = ctrl_v ? ctrl_quiesce   : ctrl_quiesce_q;
	wire         eff_ctrl_dc_urgent = ctrl_v ? ctrl_dc_urgent : ctrl_dc_urgent_q;
	wire         eff_ctrl_dc_panic  = ctrl_v ? ctrl_dc_panic  : ctrl_dc_panic_q;
	wire         dc_panic_n         = ~eff_ctrl_dc_panic;
	wire         unit_ok            = ~(eff_ctrl_dc_panic | eff_ctrl_dc_urgent | eff_ctrl_quiesce);

	wire         axir_v             = axi_rsp_in_vld_or & axi_rsp_rx_open_q;
	wire [527:0] axir_word          = axir_v ? axi_rsp_in_sel : 528'd0;
	wire         axir_id            = axir_word[527];
	wire         axir_write         = axir_word[526];
	wire [511:0] axir_rdata         = axir_word[525:14];
	wire         axir_error         = axir_word[13];
	wire [3:0]   axir_client_id     = axir_word[12:9];
	wire [7:0]   axir_tag           = axir_word[8:1];
	wire         axir_nocache       = axir_word[0];

	wire         dc_req_rx_gate     = ~axir_v & dc_req_rx_open_q;
	wire         dc_v               = dc_req_in_vld_or & dc_req_rx_gate;
	wire [619:0] dc_req_word        = dc_v ? dc_req_in_sel : 620'd0;
	wire         dc_req_write       = dc_req_word[619];
	wire [33:0]  dc_req_line        = dc_req_word[618:585];
	wire [63:0]  dc_req_be          = dc_req_word[584:521];
	wire [511:0] dc_req_wdata       = dc_req_word[520:9];
	wire [7:0]   dc_req_tag         = dc_req_word[8:1];
	wire         dc_req_nocache     = dc_req_word[0];

	wire         cp_req_allow       = ~(axir_v | dc_v | eff_ctrl_dc_panic);
	wire         cp_req_rx_gate     = cp_req_allow & cp_req_rx_open_q;
	wire         cp_v               = cp_req_in_vld_or & cp_req_rx_gate;
	wire [619:0] cp_req_word        = cp_v ? cp_req_in_sel : 620'd0;
	wire         cp_req_write       = cp_req_word[619];
	wire [33:0]  cp_req_line        = cp_req_word[618:585];
	wire [63:0]  cp_req_be          = cp_req_word[584:521];
	wire [511:0] cp_req_wdata       = cp_req_word[520:9];
	wire [7:0]   cp_req_tag         = cp_req_word[8:1];
	wire         cp_req_nocache     = cp_req_word[0];

	wire         ring_req_allow     = ~axir_v & ~dc_v & ~cp_v & unit_ok;

	/* --------------------------------------------------------------------
	 * Stage 1: Ring receive, aperture check, routing & arbitration
	 * ------------------------------------------------------------------ */
	wire         ring_req_rx_gate   = p0_ring_req_allow_q & ring_req_rx_open_q;
	wire         ring_req_vld_s1    = ring_req_rx_gate & ring_req_in_vld_or;
	wire [623:0] ring_req_word      = ring_req_vld_s1 ? ring_req_in_sel : 624'd0;
	wire [3:0]   ring_req_cid_raw   = ring_req_word[623:620];
	wire         ring_req_write     = ring_req_word[619];
	wire [33:0]  ring_req_line_raw  = ring_req_word[618:585];
	wire [63:0]  ring_req_be        = ring_req_word[584:521];
	wire [511:0] ring_req_wdata     = ring_req_word[520:9];
	wire [7:0]   ring_req_tag       = ring_req_word[8:1];
	wire         ring_req_nocache   = ring_req_word[0];

	wire         r_v                = p0_unit_ok_q & ring_req_vld_s1;
	wire [3:0]   ring_cid =
		(ring_req_cid_raw == CLIENT_DC || ring_req_cid_raw == CLIENT_CP)
		? CLIENT_BLT : ring_req_cid_raw;

	wire [33:0]  cp_line_masked     = p0_cp_req_line_q & {34{p0_dc_panic_n_q}};
	wire [33:0]  ring_line_masked   = ring_req_line_raw & {34{p0_unit_ok_q}};

	wire         dc_pa_valid        = (p0_dc_req_line_q < APERTURE_LINES);
	wire         cp_pa_valid        = (cp_line_masked   < APERTURE_LINES);
	wire         ring_pa_valid      = (ring_line_masked < APERTURE_LINES);

	wire         dc_axi_id          = ~(|p0_dc_req_line_q[33:25]);
	wire         cp_axi_id          = ~(|cp_line_masked[33:25]);
	wire         ring_axi_id        = ~(|ring_line_masked[33:25]);

	/* Arithmetic via hw_add (arith-lint = 0) */
	wire [7:0]   inflight_dec;
	wire [7:0]   inflight_inc;
	wire         axir_non_dc        = (p0_axir_client_id_q != CLIENT_DC);
	wire         axir_dec_en        = p0_axir_v_q & axir_non_dc & (|inflight_non_dc_q);
	wire [7:0]   inflight_after_rsp = axir_dec_en ? inflight_dec : inflight_non_dc_q;

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(8)) u_inflight_dec (
		.a(inflight_non_dc_q), .b(8'hff), .ci(1'b0), .s(inflight_dec), .co()
	);
	hw_add #(.W(8)) u_inflight_inc (
		.a(inflight_after_rsp), .b(8'h01), .ci(1'b0), .s(inflight_inc), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	wire         prev_idle          = (inflight_non_dc_q == 8'd0);
	wire         next_idle_rsp      = (inflight_after_rsp == 8'd0);
	wire         next_idle_inc      = (inflight_inc == 8'd0);

	wire [2:0]   arb_winner =
		p0_axir_v_q ? ARB_AXIR :
		p0_dc_v_q   ? ARB_DC   :
		p0_cp_v_q   ? ARB_CP   :
		r_v         ? ARB_RING : ARB_NONE;

	reg          axi_req_s_req;
	reg          dc_rsp_s_req;
	reg          cp_rsp_s_req;
	reg          unit_rsp_s_req;
	reg          mc_idle_s_req;
	reg          mc_idle_s_val;
	reg  [654:0] p1_payload_val;
	reg  [7:0]   inflight_d;
	reg          inflight_en;

	always @(*) begin
		axi_req_s_req  = 1'b0;
		dc_rsp_s_req   = 1'b0;
		cp_rsp_s_req   = 1'b0;
		unit_rsp_s_req = 1'b0;
		mc_idle_s_req  = 1'b0;
		mc_idle_s_val  = 1'b0;
		p1_payload_val = 655'd0;
		inflight_d     = inflight_non_dc_q;
		inflight_en    = 1'b0;

		case (arb_winner)
			ARB_AXIR: begin
				if (p0_axir_client_id_q == CLIENT_DC) begin
					dc_rsp_s_req = 1'b1;
					p1_payload_val = {
						132'd0,
						p0_axir_write_q,
						p0_axir_tag_q,
						p0_axir_rdata_q,
						p0_axir_error_q,
						p0_axir_nocache_q
					};
				end else if (p0_axir_client_id_q == CLIENT_CP) begin
					cp_rsp_s_req = 1'b1;
					p1_payload_val = {
						132'd0,
						p0_axir_write_q,
						p0_axir_tag_q,
						p0_axir_rdata_q,
						p0_axir_error_q,
						p0_axir_nocache_q
					};
				end else begin
					unit_rsp_s_req = 1'b1;
					p1_payload_val = {
						128'd0,
						p0_axir_client_id_q,
						p0_axir_write_q,
						p0_axir_tag_q,
						p0_axir_rdata_q,
						p0_axir_error_q,
						p0_axir_nocache_q
					};
				end
				if (axir_dec_en) begin
					inflight_d  = inflight_dec;
					inflight_en = 1'b1;
				end
				if (next_idle_rsp != prev_idle) begin
					mc_idle_s_req = 1'b1;
					mc_idle_s_val = next_idle_rsp;
				end
			end

			ARB_DC: begin
				if (dc_pa_valid) begin
					axi_req_s_req = 1'b1;
					p1_payload_val = {
						dc_axi_id,
						p0_dc_req_write_q,
						{24'h00_0000, p0_dc_req_line_q, 6'h00},
						p0_dc_req_be_q,
						p0_dc_req_wdata_q,
						CLIENT_DC,
						p0_dc_req_tag_q,
						p0_dc_req_nocache_q
					};
				end else begin
					dc_rsp_s_req = 1'b1;
					p1_payload_val = {
						132'd0,
						p0_dc_req_write_q,
						p0_dc_req_tag_q,
						512'd0,
						1'b1,
						p0_dc_req_nocache_q
					};
				end
				if (next_idle_rsp != prev_idle) begin
					mc_idle_s_req = 1'b1;
					mc_idle_s_val = next_idle_rsp;
				end
			end

			ARB_CP: begin
				if (cp_pa_valid) begin
					axi_req_s_req = 1'b1;
					p1_payload_val = {
						cp_axi_id,
						p0_cp_req_write_q,
						{24'h00_0000, cp_line_masked, 6'h00},
						p0_cp_req_be_q,
						p0_cp_req_wdata_q,
						CLIENT_CP,
						p0_cp_req_tag_q,
						p0_cp_req_nocache_q
					};
					inflight_d  = inflight_inc;
					inflight_en = 1'b1;
					if (next_idle_inc != prev_idle) begin
						mc_idle_s_req = 1'b1;
						mc_idle_s_val = next_idle_inc;
					end
				end else begin
					cp_rsp_s_req = 1'b1;
					p1_payload_val = {
						132'd0,
						p0_cp_req_write_q,
						p0_cp_req_tag_q,
						512'd0,
						1'b1,
						p0_cp_req_nocache_q
					};
					if (next_idle_rsp != prev_idle) begin
						mc_idle_s_req = 1'b1;
						mc_idle_s_val = next_idle_rsp;
					end
				end
			end

			ARB_RING: begin
				if (ring_pa_valid) begin
					axi_req_s_req = 1'b1;
					p1_payload_val = {
						ring_axi_id,
						ring_req_write,
						{24'h00_0000, ring_line_masked, 6'h00},
						ring_req_be,
						ring_req_wdata,
						ring_cid,
						ring_req_tag,
						ring_req_nocache
					};
					inflight_d  = inflight_inc;
					inflight_en = 1'b1;
					if (next_idle_inc != prev_idle) begin
						mc_idle_s_req = 1'b1;
						mc_idle_s_val = next_idle_inc;
					end
				end else begin
					unit_rsp_s_req = 1'b1;
					p1_payload_val = {
						128'd0,
						ring_cid,
						ring_req_write,
						ring_req_tag,
						512'd0,
						1'b1,
						ring_req_nocache
					};
					if (next_idle_rsp != prev_idle) begin
						mc_idle_s_req = 1'b1;
						mc_idle_s_val = next_idle_rsp;
					end
				end
			end

			default: begin
				if (next_idle_rsp != prev_idle) begin
					mc_idle_s_req = 1'b1;
					mc_idle_s_val = next_idle_rsp;
				end
			end
		endcase
	end

	/* --------------------------------------------------------------------
	 * Stage 2: Class E output handshake & skid buffer control
	 * ------------------------------------------------------------------ */
	wire axi_req_out_from_skid_rdy  = ~axi_req_out_skid_vld_q;
	wire axi_req_out_flop_rdy       = axi_req_out_from_skid_rdy | ~axi_req_out_vld_q;
	wire cp_rsp_out_from_skid_rdy   = ~cp_rsp_out_skid_vld_q;
	wire cp_rsp_out_flop_rdy        = cp_rsp_out_from_skid_rdy | ~cp_rsp_out_vld_q;
	wire dc_rsp_out_from_skid_rdy   = ~dc_rsp_out_skid_vld_q;
	wire dc_rsp_out_flop_rdy        = dc_rsp_out_from_skid_rdy | ~dc_rsp_out_vld_q;
	wire mc_idle_out_from_skid_rdy  = ~mc_idle_out_skid_vld_q;
	wire mc_idle_out_flop_rdy       = mc_idle_out_from_skid_rdy | ~mc_idle_out_vld_q;
	wire unit_rsp_out_from_skid_rdy = ~unit_rsp_out_skid_vld_q;
	wire unit_rsp_out_flop_rdy      = unit_rsp_out_from_skid_rdy | ~unit_rsp_out_vld_q;

	wire active_outputs_ready =
		(axi_req_out_flop_rdy  | axi_req_done_q  | ~p2_axi_req_req_q)  &
		(cp_rsp_out_flop_rdy   | cp_rsp_done_q   | ~p2_cp_rsp_req_q)   &
		(dc_rsp_out_flop_rdy   | dc_rsp_done_q   | ~p2_dc_rsp_req_q)   &
		(mc_idle_out_flop_rdy  | mc_idle_done_q  | ~p2_mc_idle_req_q)  &
		(unit_rsp_out_flop_rdy | unit_rsp_done_q | ~p2_unit_rsp_req_q);

	wire p2_stage_done   = p2_valid_q & active_outputs_ready;
	assign stage1_rdy    = ~p2_valid_q | p2_stage_done;
	assign p1_stage_done = p1_inputs_valid_q & stage1_rdy;

	wire axi_req_vld_buf   = p2_valid_q & p2_axi_req_req_q  & ~axi_req_done_q;
	wire cp_rsp_vld_buf    = p2_valid_q & p2_cp_rsp_req_q   & ~cp_rsp_done_q;
	wire dc_rsp_vld_buf    = p2_valid_q & p2_dc_rsp_req_q   & ~dc_rsp_done_q;
	wire mc_idle_vld_buf   = p2_valid_q & p2_mc_idle_req_q  & ~mc_idle_done_q;
	wire unit_rsp_vld_buf  = p2_valid_q & p2_unit_rsp_req_q & ~unit_rsp_done_q;

	wire axi_req_out_load_en  = axi_req_vld_buf  & axi_req_out_flop_rdy;
	wire cp_rsp_out_load_en   = cp_rsp_vld_buf   & cp_rsp_out_flop_rdy;
	wire dc_rsp_out_load_en   = dc_rsp_vld_buf   & dc_rsp_out_flop_rdy;
	wire mc_idle_out_load_en  = mc_idle_vld_buf  & mc_idle_out_flop_rdy;
	wire unit_rsp_out_load_en = unit_rsp_vld_buf & unit_rsp_out_flop_rdy;

	wire axi_req_req_done     = p2_axi_req_req_q  & p2_stage_done;
	wire cp_rsp_req_done      = p2_cp_rsp_req_q   & p2_stage_done;
	wire dc_rsp_req_done      = p2_dc_rsp_req_q   & p2_stage_done;
	wire mc_idle_req_done     = p2_mc_idle_req_q  & p2_stage_done;
	wire unit_rsp_req_done    = p2_unit_rsp_req_q & p2_stage_done;

	wire axi_req_out_skid_data_load_en  = axi_req_out_vld_q  & axi_req_out_from_skid_rdy  & ~axi_req_s_rdy;
	wire axi_req_out_skid_vld_load_en   = axi_req_out_skid_data_load_en  | (axi_req_out_skid_vld_q  & axi_req_s_rdy);
	wire cp_rsp_out_skid_data_load_en   = cp_rsp_out_vld_q   & cp_rsp_out_from_skid_rdy   & ~cp_rsp_s_rdy;
	wire cp_rsp_out_skid_vld_load_en    = cp_rsp_out_skid_data_load_en   | (cp_rsp_out_skid_vld_q   & cp_rsp_s_rdy);
	wire dc_rsp_out_skid_data_load_en   = dc_rsp_out_vld_q   & dc_rsp_out_from_skid_rdy   & ~dc_rsp_s_rdy;
	wire dc_rsp_out_skid_vld_load_en    = dc_rsp_out_skid_data_load_en   | (dc_rsp_out_skid_vld_q   & dc_rsp_s_rdy);
	wire mc_idle_out_skid_data_load_en  = mc_idle_out_vld_q  & mc_idle_out_from_skid_rdy  & ~mc_idle_s_rdy;
	wire mc_idle_out_skid_vld_load_en   = mc_idle_out_skid_data_load_en  | (mc_idle_out_skid_vld_q  & mc_idle_s_rdy);
	wire unit_rsp_out_skid_data_load_en = unit_rsp_out_vld_q & unit_rsp_out_from_skid_rdy & ~unit_rsp_s_rdy;
	wire unit_rsp_out_skid_vld_load_en  = unit_rsp_out_skid_data_load_en | (unit_rsp_out_skid_vld_q & unit_rsp_s_rdy);

	/* --------------------------------------------------------------------
	 * Class E input handshake & skid buffer control
	 * ------------------------------------------------------------------ */
	wire stage0_ctrl_consume     = stage0_rdy & ctrl_rx_open_q;
	wire stage0_axi_rsp_consume  = stage0_rdy & axi_rsp_rx_open_q;
	wire stage0_dc_req_consume   = stage0_rdy & dc_req_rx_gate;
	wire stage0_cp_req_consume   = stage0_rdy & cp_req_rx_gate;
	wire stage1_ring_req_consume = p1_stage_done & ring_req_rx_gate;

	wire ctrl_in_from_skid_rdy     = ~ctrl_in_skid_vld_q;
	wire ctrl_in_flop_rdy          = ctrl_in_from_skid_rdy | ~ctrl_in_vld_q;
	wire ctrl_in_load_en           = ctrl_r_vld & ctrl_in_flop_rdy;
	wire ctrl_in_skid_data_load_en = ctrl_in_vld_q & ctrl_in_from_skid_rdy & ~stage0_ctrl_consume;
	wire ctrl_in_skid_vld_load_en  = ctrl_in_skid_data_load_en | (ctrl_in_skid_vld_q & stage0_ctrl_consume);

	wire axi_rsp_in_from_skid_rdy     = ~axi_rsp_in_skid_vld_q;
	wire axi_rsp_in_flop_rdy          = axi_rsp_in_from_skid_rdy | ~axi_rsp_in_vld_q;
	wire axi_rsp_in_load_en           = axi_rsp_r_vld & axi_rsp_in_flop_rdy;
	wire axi_rsp_in_skid_data_load_en = axi_rsp_in_vld_q & axi_rsp_in_from_skid_rdy & ~stage0_axi_rsp_consume;
	wire axi_rsp_in_skid_vld_load_en  = axi_rsp_in_skid_data_load_en | (axi_rsp_in_skid_vld_q & stage0_axi_rsp_consume);

	wire dc_req_in_from_skid_rdy     = ~dc_req_in_skid_vld_q;
	wire dc_req_in_flop_rdy          = dc_req_in_from_skid_rdy | ~dc_req_in_vld_q;
	wire dc_req_in_load_en           = dc_req_r_vld & dc_req_in_flop_rdy;
	wire dc_req_in_skid_data_load_en = dc_req_in_vld_q & dc_req_in_from_skid_rdy & ~stage0_dc_req_consume;
	wire dc_req_in_skid_vld_load_en  = dc_req_in_skid_data_load_en | (dc_req_in_skid_vld_q & stage0_dc_req_consume);

	wire cp_req_in_from_skid_rdy     = ~cp_req_in_skid_vld_q;
	wire cp_req_in_flop_rdy          = cp_req_in_from_skid_rdy | ~cp_req_in_vld_q;
	wire cp_req_in_load_en           = cp_req_r_vld & cp_req_in_flop_rdy;
	wire cp_req_in_skid_data_load_en = cp_req_in_vld_q & cp_req_in_from_skid_rdy & ~stage0_cp_req_consume;
	wire cp_req_in_skid_vld_load_en  = cp_req_in_skid_data_load_en | (cp_req_in_skid_vld_q & stage0_cp_req_consume);

	wire ring_req_in_from_skid_rdy     = ~ring_req_in_skid_vld_q;
	wire ring_req_in_flop_rdy          = ring_req_in_from_skid_rdy | ~ring_req_in_vld_q;
	wire ring_req_in_load_en           = ring_req_r_vld & ring_req_in_flop_rdy;
	wire ring_req_in_skid_data_load_en = ring_req_in_vld_q & ring_req_in_from_skid_rdy & ~stage1_ring_req_consume;
	wire ring_req_in_skid_vld_load_en  = ring_req_in_skid_data_load_en | (ring_req_in_skid_vld_q & stage1_ring_req_consume);

	/* --------------------------------------------------------------------
	 * Sequential datapath & skid data registers (no reset)
	 * ------------------------------------------------------------------ */
	always @(posedge clk) begin
		if (stage0_rdy) begin
			p0_axir_v_q          <= axir_v;
			p0_axir_client_id_q  <= axir_client_id;
			p0_axir_write_q      <= axir_write;
			p0_axir_tag_q        <= axir_tag;
			p0_axir_rdata_q      <= axir_rdata;
			p0_axir_error_q      <= axir_error;
			p0_axir_nocache_q    <= axir_nocache;
			p0_dc_v_q            <= dc_v;
			p0_dc_req_write_q    <= dc_req_write;
			p0_dc_req_line_q     <= dc_req_line;
			p0_dc_req_be_q       <= dc_req_be;
			p0_dc_req_wdata_q    <= dc_req_wdata;
			p0_dc_req_tag_q      <= dc_req_tag;
			p0_dc_req_nocache_q  <= dc_req_nocache;
			p0_cp_v_q            <= cp_v;
			p0_cp_req_write_q    <= cp_req_write;
			p0_cp_req_line_q     <= cp_req_line;
			p0_cp_req_be_q       <= cp_req_be;
			p0_cp_req_wdata_q    <= cp_req_wdata;
			p0_cp_req_tag_q      <= cp_req_tag;
			p0_cp_req_nocache_q  <= cp_req_nocache;
			p0_unit_ok_q         <= unit_ok;
			p0_dc_panic_n_q      <= dc_panic_n;
			p0_ring_req_allow_q  <= ring_req_allow;
		end

		if (ctrl_in_skid_data_load_en)     ctrl_in_skid_data_q     <= ctrl_in_data_q;
		if (ctrl_in_load_en)               ctrl_in_data_q          <= ctrl_r;
		if (axi_rsp_in_skid_data_load_en)  axi_rsp_in_skid_data_q  <= axi_rsp_in_data_q;
		if (axi_rsp_in_load_en)            axi_rsp_in_data_q       <= axi_rsp_r;
		if (dc_req_in_skid_data_load_en)   dc_req_in_skid_data_q   <= dc_req_in_data_q;
		if (dc_req_in_load_en)             dc_req_in_data_q        <= dc_req_r;
		if (cp_req_in_skid_data_load_en)   cp_req_in_skid_data_q   <= cp_req_in_data_q;
		if (cp_req_in_load_en)             cp_req_in_data_q        <= cp_req_r;
		if (ring_req_in_skid_data_load_en) ring_req_in_skid_data_q <= ring_req_in_data_q;
		if (ring_req_in_load_en)           ring_req_in_data_q      <= ring_req_r;

		if (p1_stage_done) begin
			p2_payload_q <= p1_payload_val;
		end

		if (axi_req_out_skid_data_load_en)  axi_req_out_skid_data_q  <= axi_req_out_data_q;
		if (axi_req_out_load_en)            axi_req_out_data_q       <= p2_payload_q;
		if (cp_rsp_out_skid_data_load_en)   cp_rsp_out_skid_data_q   <= cp_rsp_out_data_q;
		if (cp_rsp_out_load_en)             cp_rsp_out_data_q        <= p2_payload_q[522:0];
		if (dc_rsp_out_skid_data_load_en)   dc_rsp_out_skid_data_q   <= dc_rsp_out_data_q;
		if (dc_rsp_out_load_en)             dc_rsp_out_data_q        <= p2_payload_q[522:0];
		if (mc_idle_out_skid_data_load_en)  mc_idle_out_skid_data_q  <= mc_idle_out_data_q;
		if (mc_idle_out_load_en)            mc_idle_out_data_q       <= p2_mc_idle_val_q;
		if (unit_rsp_out_skid_data_load_en) unit_rsp_out_skid_data_q <= unit_rsp_out_data_q;
		if (unit_rsp_out_load_en)           unit_rsp_out_data_q      <= p2_payload_q[526:0];
	end

	/* --------------------------------------------------------------------
	 * Sequential control & state registers (synchronous active-low reset)
	 * ------------------------------------------------------------------ */
	always @(posedge clk) begin
		if (!rst_n) begin
			ctrl_quiesce_q          <= 1'b0;
			ctrl_dc_urgent_q        <= 1'b0;
			ctrl_dc_panic_q         <= 1'b0;
			inflight_non_dc_q       <= 8'd0;

			axi_req_done_q          <= 1'b0;
			cp_rsp_done_q           <= 1'b0;
			dc_rsp_done_q           <= 1'b0;
			mc_idle_done_q          <= 1'b0;
			unit_rsp_done_q         <= 1'b0;

			ctrl_rx_open_q          <= 1'b1;
			axi_rsp_rx_open_q       <= 1'b1;
			dc_req_rx_open_q        <= 1'b1;
			cp_req_rx_open_q        <= 1'b1;
			ring_req_rx_open_q      <= 1'b1;

			ctrl_in_vld_q           <= 1'b0;
			ctrl_in_skid_vld_q      <= 1'b0;
			axi_rsp_in_vld_q        <= 1'b0;
			axi_rsp_in_skid_vld_q   <= 1'b0;
			dc_req_in_vld_q         <= 1'b0;
			dc_req_in_skid_vld_q    <= 1'b0;
			cp_req_in_vld_q         <= 1'b0;
			cp_req_in_skid_vld_q    <= 1'b0;
			ring_req_in_vld_q       <= 1'b0;
			ring_req_in_skid_vld_q  <= 1'b0;

			axi_req_out_vld_q       <= 1'b0;
			axi_req_out_skid_vld_q  <= 1'b0;
			cp_rsp_out_vld_q        <= 1'b0;
			cp_rsp_out_skid_vld_q   <= 1'b0;
			dc_rsp_out_vld_q        <= 1'b0;
			dc_rsp_out_skid_vld_q   <= 1'b0;
			mc_idle_out_vld_q       <= 1'b0;
			mc_idle_out_skid_vld_q  <= 1'b0;
			unit_rsp_out_vld_q      <= 1'b0;
			unit_rsp_out_skid_vld_q <= 1'b0;

			p1_inputs_valid_q       <= 1'b0;
			p2_valid_q              <= 1'b0;
			p2_axi_req_req_q        <= 1'b0;
			p2_dc_rsp_req_q         <= 1'b0;
			p2_cp_rsp_req_q         <= 1'b0;
			p2_unit_rsp_req_q       <= 1'b0;
			p2_mc_idle_req_q        <= 1'b0;
			p2_mc_idle_val_q        <= 1'b0;
		end else begin
			if (stage0_rdy & ctrl_v) begin
				ctrl_quiesce_q   <= ctrl_quiesce;
				ctrl_dc_urgent_q <= ctrl_dc_urgent;
				ctrl_dc_panic_q  <= ctrl_dc_panic;
			end

			if (p1_stage_done & inflight_en)
				inflight_non_dc_q <= inflight_d;

			if (axi_req_out_load_en | axi_req_req_done)
				axi_req_done_q <= axi_req_out_load_en & ~axi_req_req_done;
			if (cp_rsp_out_load_en | cp_rsp_req_done)
				cp_rsp_done_q <= cp_rsp_out_load_en & ~cp_rsp_req_done;
			if (dc_rsp_out_load_en | dc_rsp_req_done)
				dc_rsp_done_q <= dc_rsp_out_load_en & ~dc_rsp_req_done;
			if (mc_idle_out_load_en | mc_idle_req_done)
				mc_idle_done_q <= mc_idle_out_load_en & ~mc_idle_req_done;
			if (unit_rsp_out_load_en | unit_rsp_req_done)
				unit_rsp_done_q <= unit_rsp_out_load_en & ~unit_rsp_req_done;

			if (~ctrl_in_vld_or | stage0_rdy)
				ctrl_rx_open_q <= stage0_rdy;
			if (~axi_rsp_in_vld_or | stage0_rdy)
				axi_rsp_rx_open_q <= stage0_rdy;
			if ((~dc_req_in_vld_or & ~axir_v) | stage0_rdy)
				dc_req_rx_open_q <= stage0_rdy;
			if ((~cp_req_in_vld_or & cp_req_allow) | stage0_rdy)
				cp_req_rx_open_q <= stage0_rdy;
			if ((p1_inputs_valid_q & ~ring_req_in_vld_or & p0_ring_req_allow_q) | p1_stage_done)
				ring_req_rx_open_q <= p1_stage_done;

			if (ctrl_in_skid_vld_load_en)
				ctrl_in_skid_vld_q <= ctrl_in_from_skid_rdy;
			if (ctrl_in_flop_rdy)
				ctrl_in_vld_q <= ctrl_r_vld;

			if (axi_rsp_in_skid_vld_load_en)
				axi_rsp_in_skid_vld_q <= axi_rsp_in_from_skid_rdy;
			if (axi_rsp_in_flop_rdy)
				axi_rsp_in_vld_q <= axi_rsp_r_vld;

			if (dc_req_in_skid_vld_load_en)
				dc_req_in_skid_vld_q <= dc_req_in_from_skid_rdy;
			if (dc_req_in_flop_rdy)
				dc_req_in_vld_q <= dc_req_r_vld;

			if (cp_req_in_skid_vld_load_en)
				cp_req_in_skid_vld_q <= cp_req_in_from_skid_rdy;
			if (cp_req_in_flop_rdy)
				cp_req_in_vld_q <= cp_req_r_vld;

			if (ring_req_in_skid_vld_load_en)
				ring_req_in_skid_vld_q <= ring_req_in_from_skid_rdy;
			if (ring_req_in_flop_rdy)
				ring_req_in_vld_q <= ring_req_r_vld;

			if (axi_req_out_skid_vld_load_en)
				axi_req_out_skid_vld_q <= axi_req_out_from_skid_rdy;
			if (axi_req_out_flop_rdy)
				axi_req_out_vld_q <= axi_req_vld_buf;

			if (cp_rsp_out_skid_vld_load_en)
				cp_rsp_out_skid_vld_q <= cp_rsp_out_from_skid_rdy;
			if (cp_rsp_out_flop_rdy)
				cp_rsp_out_vld_q <= cp_rsp_vld_buf;

			if (dc_rsp_out_skid_vld_load_en)
				dc_rsp_out_skid_vld_q <= dc_rsp_out_from_skid_rdy;
			if (dc_rsp_out_flop_rdy)
				dc_rsp_out_vld_q <= dc_rsp_vld_buf;

			if (mc_idle_out_skid_vld_load_en)
				mc_idle_out_skid_vld_q <= mc_idle_out_from_skid_rdy;
			if (mc_idle_out_flop_rdy)
				mc_idle_out_vld_q <= mc_idle_vld_buf;

			if (unit_rsp_out_skid_vld_load_en)
				unit_rsp_out_skid_vld_q <= unit_rsp_out_from_skid_rdy;
			if (unit_rsp_out_flop_rdy)
				unit_rsp_out_vld_q <= unit_rsp_vld_buf;

			if (stage0_rdy | p1_stage_done)
				p1_inputs_valid_q <= stage0_rdy;

			if (stage1_rdy) begin
				p2_valid_q        <= p1_inputs_valid_q;
				p2_axi_req_req_q  <= p1_inputs_valid_q & axi_req_s_req;
				p2_dc_rsp_req_q   <= p1_inputs_valid_q & dc_rsp_s_req;
				p2_cp_rsp_req_q   <= p1_inputs_valid_q & cp_rsp_s_req;
				p2_unit_rsp_req_q <= p1_inputs_valid_q & unit_rsp_s_req;
				p2_mc_idle_req_q  <= p1_inputs_valid_q & mc_idle_s_req;
				p2_mc_idle_val_q  <= mc_idle_s_val;
			end
		end
	end

	/* --------------------------------------------------------------------
	 * Output assignments
	 * ------------------------------------------------------------------ */
	assign ctrl_r_rdy     = ctrl_in_flop_rdy;
	assign dc_req_r_rdy   = dc_req_in_flop_rdy;
	assign dc_rsp_s       = dc_rsp_out_skid_vld_q ? dc_rsp_out_skid_data_q : dc_rsp_out_data_q;
	assign dc_rsp_s_vld   = dc_rsp_out_vld_q | dc_rsp_out_skid_vld_q;
	assign cp_req_r_rdy   = cp_req_in_flop_rdy;
	assign cp_rsp_s       = cp_rsp_out_skid_vld_q ? cp_rsp_out_skid_data_q : cp_rsp_out_data_q;
	assign cp_rsp_s_vld   = cp_rsp_out_vld_q | cp_rsp_out_skid_vld_q;
	assign ring_req_r_rdy = ring_req_in_flop_rdy;
	assign unit_rsp_s     = unit_rsp_out_skid_vld_q ? unit_rsp_out_skid_data_q : unit_rsp_out_data_q;
	assign unit_rsp_s_vld = unit_rsp_out_vld_q | unit_rsp_out_skid_vld_q;
	assign axi_req_s      = axi_req_out_skid_vld_q ? axi_req_out_skid_data_q : axi_req_out_data_q;
	assign axi_req_s_vld  = axi_req_out_vld_q | axi_req_out_skid_vld_q;
	assign axi_rsp_r_rdy  = axi_rsp_in_flop_rdy;
	assign mc_idle_s      = mc_idle_out_skid_vld_q ? mc_idle_out_skid_data_q : mc_idle_out_data_q;
	assign mc_idle_s_vld  = mc_idle_out_vld_q | mc_idle_out_skid_vld_q;

	wire unused_ok = &{1'b0, ctrl_flush, axir_id};

endmodule
`default_nettype wire
