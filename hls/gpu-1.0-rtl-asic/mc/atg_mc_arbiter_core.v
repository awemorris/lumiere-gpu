/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_arbiter_core: Stage 3 ASIC-optimized 8-client MC arbiter & address decoder.
 *   - Class E (valid/ready elastic boundary) via am_skid (Feedthrough = 0)
 *   - 2-stage async-assert / sync-deassert reset tree (core_rst_s0_q -> core_rst_s1_q)
 *   - Reset-free datapath registers (RstInD/EN = 0)
 *   - Parallel 8-way RR priority tree + 16-bit split add/cmp FSM for cmos3 <= 12
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_arbiter_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [186:0] _req_in,
	input  wire         _req_in_vld,
	input  wire         _rsp_out_rdy,
	output wire         _req_in_rdy,
	output wire [73:0]  _rsp_out,
	output wire         _rsp_out_vld
);
	localparam [2:0] ST_IDLE = 3'd0;
	localparam [2:0] ST_ARB  = 3'd1;
	localparam [2:0] ST_S1   = 3'd2;
	localparam [2:0] ST_S2   = 3'd3;
	localparam [2:0] ST_OUT  = 3'd4;

	/* 2-stage reset tree */
	reg core_rst_s0_q;
	reg core_rst_s1_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			core_rst_s0_q <= 1'b0;
			core_rst_s1_q <= 1'b0;
		end else begin
			core_rst_s0_q <= 1'b1;
			core_rst_s1_q <= core_rst_s0_q;
		end
	end

	/* Input & Output elastic skid buffers (Feedthrough = 0) */
	wire         in_valid, in_ready, in_skid_rdy;
	wire [186:0] in_data;
	am_skid #(.W(187), .RST_DATA(0)) u_in_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(_req_in_vld), .in_ready(in_skid_rdy), .in_data(_req_in),
		.out_valid(in_valid), .out_ready(in_ready), .out_data(in_data)
	);
	assign _req_in_rdy = in_skid_rdy & core_rst_s1_q;

	reg         out_valid_q;
	wire        out_ready;
	reg  [73:0] out_data_q;
	am_skid #(.W(74), .RST_DATA(0)) u_out_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(out_valid_q), .in_ready(out_ready), .in_data(out_data_q),
		.out_valid(_rsp_out_vld), .out_ready(_rsp_out_rdy), .out_data(_rsp_out)
	);

	/* Unpack McReq (187b) */
	wire [7:0]  in_req_valid = in_data[186:179];
	wire [7:0]  in_high_mask = in_data[178:171];
	wire        in_dc_urgent = in_data[170];
	wire        in_dc_panic  = in_data[169];
	wire        in_write     = in_data[168];
	wire [31:0] in_addr      = in_data[167:136];
	wire [7:0]  in_tag       = in_data[135:128];
	wire [31:0] in_ap_base   = in_data[127:96];
	wire [31:0] in_ap_limit  = in_data[95:64];
	wire [31:0] in_loc_base  = in_data[63:32];
	wire [31:0] in_loc_bytes = in_data[31:0];

	/* Control registers */
	reg [2:0] state_q;
	reg [2:0] rr_ptr_q;

	/* Datapath registers (reset-free) */
	reg        write_q;
	reg [31:0] addr_q, ap_base_q, ap_limit_q, loc_base_q, loc_bytes_q;
	reg [7:0]  tag_q, rot_hi_q, rot_nm_q;
	reg        grant_valid_q;
	reg [2:0]  grant_client_q;
	reg [15:0] loc_end_lo_q;
	reg        loc_end_lo_co_q;
	reg [31:0] loc_end_q;
	reg        loc_zero_q;
	reg        ap_ge_base_hi_gt_q, ap_ge_base_hi_eq_q, ap_ge_base_lo_ge_q;
	reg        ap_lt_lim_hi_lt_q,  ap_lt_lim_hi_eq_q,  ap_lt_lim_lo_lt_q;
	reg        loc_ge_base_hi_gt_q, loc_ge_base_hi_eq_q, loc_ge_base_lo_ge_q;
	reg        loc_lt_end_hi_lt_q,  loc_lt_end_hi_eq_q,  loc_lt_end_lo_lt_q;

	/* Stage 1: rotate 8-bit masks by rr_ptr_q + 1; Stage 2: priority encode + 3-bit add */
	function [7:0] rot_mask8;
		input [7:0] mask;
		input [2:0] ptr;
		begin
			case (ptr)
				3'd0: rot_mask8 = {mask[0],   mask[7:1]};
				3'd1: rot_mask8 = {mask[1:0], mask[7:2]};
				3'd2: rot_mask8 = {mask[2:0], mask[7:3]};
				3'd3: rot_mask8 = {mask[3:0], mask[7:4]};
				3'd4: rot_mask8 = {mask[4:0], mask[7:5]};
				3'd5: rot_mask8 = {mask[5:0], mask[7:6]};
				3'd6: rot_mask8 = {mask[6:0], mask[7]};
				default: rot_mask8 = mask;
			endcase
		end
	endfunction

	function [3:0] pe8;
		input [7:0] rot;
		reg [2:0] off;
		begin
			if      (rot[0]) off = 3'd1;
			else if (rot[1]) off = 3'd2;
			else if (rot[2]) off = 3'd3;
			else if (rot[3]) off = 3'd4;
			else if (rot[4]) off = 3'd5;
			else if (rot[5]) off = 3'd6;
			else if (rot[6]) off = 3'd7;
			else             off = 3'd0;
			pe8 = {|rot, off};
		end
	endfunction

	wire [7:0] dc_hold_mask  = (in_dc_panic || in_dc_urgent) ? 8'h80 : 8'hFF;
	wire [7:0] eligible      = in_req_valid & dc_hold_mask;
	wire [7:0] high_eligible = eligible & in_high_mask;
	wire [7:0] rot_hi_c      = rot_mask8(high_eligible, rr_ptr_q);
	wire [7:0] rot_nm_c      = rot_mask8(eligible, rr_ptr_q);
	wire [3:0] hi_res        = pe8(rot_hi_q);
	wire [3:0] nm_res        = pe8(rot_nm_q);
	wire       arb_hit       = hi_res[3] | nm_res[3];
	wire [2:0] arb_off       = hi_res[3] ? hi_res[2:0] : nm_res[2:0];
	wire [2:0] arb_client;
	wire       arb_co;
	am_add #(.W(3)) u_rr_add (.a(rr_ptr_q), .b(arb_off), .ci(1'b0), .s(arb_client), .co(arb_co));

	/* 16-bit split add for local_base + local_bytes */
	wire [15:0] loc_end_lo, loc_end_hi;
	wire        loc_end_lo_co, loc_end_hi_co;
	am_add #(.W(16)) u_loc_lo (.a(in_loc_base[15:0]),  .b(in_loc_bytes[15:0]),  .ci(1'b0),           .s(loc_end_lo), .co(loc_end_lo_co));
	am_add #(.W(16)) u_loc_hi (.a(loc_base_q[31:16]),  .b(loc_bytes_q[31:16]),  .ci(loc_end_lo_co_q), .s(loc_end_hi), .co(loc_end_hi_co));

	/* Split 16-bit comparators for aperture & local range */
	wire ap_ge_base = ap_ge_base_hi_gt_q | (ap_ge_base_hi_eq_q & ap_ge_base_lo_ge_q);
	wire ap_lt_lim  = ap_lt_lim_hi_lt_q  | (ap_lt_lim_hi_eq_q  & ap_lt_lim_lo_lt_q);
	wire in_aper    = ap_ge_base & ap_lt_lim;
	wire fault_c    = grant_valid_q & ~in_aper;

	wire loc_ge_base = loc_ge_base_hi_gt_q | (loc_ge_base_hi_eq_q & loc_ge_base_lo_ge_q);
	wire loc_lt_end  = loc_lt_end_hi_lt_q  | (loc_lt_end_hi_eq_q  & loc_lt_end_lo_lt_q);
	wire axi_id_c    = loc_zero_q ? 1'b0 : !(loc_ge_base & loc_lt_end);

	assign in_ready = (state_q == ST_IDLE);

	always @(posedge clk or negedge core_rst_s1_q) begin
		if (!core_rst_s1_q) begin
			state_q     <= ST_IDLE;
			rr_ptr_q    <= 3'd7;
			out_valid_q <= 1'b0;
		end else begin
			case (state_q)
				ST_IDLE: begin
					if (in_valid) begin
						state_q <= ST_ARB;
					end
				end
				ST_ARB: begin
					if (arb_hit)
						rr_ptr_q <= arb_client;
					state_q <= ST_S1;
				end
				ST_S1: state_q <= ST_S2;
				ST_S2: state_q <= ST_OUT;
				ST_OUT: begin
					if (!out_valid_q) begin
						out_valid_q <= 1'b1;
					end else if (out_ready) begin
						out_valid_q <= 1'b0;
						state_q     <= ST_IDLE;
					end
				end
				default: state_q <= ST_IDLE;
			endcase
		end
	end

	/* Reset-free datapath registers */
	always @(posedge clk) begin
		if (state_q == ST_IDLE && in_valid) begin
			write_q         <= in_write;
			addr_q          <= in_addr;
			ap_base_q       <= in_ap_base;
			ap_limit_q      <= in_ap_limit;
			loc_base_q      <= in_loc_base;
			loc_bytes_q     <= in_loc_bytes;
			tag_q           <= in_tag;
			rot_hi_q        <= rot_hi_c;
			rot_nm_q        <= rot_nm_c;
			loc_end_lo_q    <= loc_end_lo;
			loc_end_lo_co_q <= loc_end_lo_co;
			loc_zero_q      <= (in_loc_bytes[31:16] == 16'd0) && (in_loc_bytes[15:0] == 16'd0);
		end else if (state_q == ST_ARB) begin
			grant_valid_q  <= arb_hit;
			grant_client_q <= arb_hit ? arb_client : 3'd0;
		end else if (state_q == ST_S1) begin
			loc_end_q           <= {loc_end_hi, loc_end_lo_q};
			ap_ge_base_hi_gt_q  <= (addr_q[31:16] >  ap_base_q[31:16]);
			ap_ge_base_hi_eq_q  <= (addr_q[31:16] == ap_base_q[31:16]);
			ap_ge_base_lo_ge_q  <= (addr_q[15:0]  >= ap_base_q[15:0]);
			ap_lt_lim_hi_lt_q   <= (addr_q[31:16] <  ap_limit_q[31:16]);
			ap_lt_lim_hi_eq_q   <= (addr_q[31:16] == ap_limit_q[31:16]);
			ap_lt_lim_lo_lt_q   <= (addr_q[15:0]  <  ap_limit_q[15:0]);
			loc_ge_base_hi_gt_q <= (addr_q[31:16] >  loc_base_q[31:16]);
			loc_ge_base_hi_eq_q <= (addr_q[31:16] == loc_base_q[31:16]);
			loc_ge_base_lo_ge_q <= (addr_q[15:0]  >= loc_base_q[15:0]);
		end else if (state_q == ST_S2) begin
			loc_lt_end_hi_lt_q  <= (addr_q[31:16] <  loc_end_q[31:16]);
			loc_lt_end_hi_eq_q  <= (addr_q[31:16] == loc_end_q[31:16]);
			loc_lt_end_lo_lt_q  <= (addr_q[15:0]  <  loc_end_q[15:0]);
		end else if (state_q == ST_OUT && !out_valid_q) begin
			out_data_q <= {
				grant_valid_q,
				grant_client_q,
				write_q,
				addr_q[31:5],
				axi_id_c,
				addr_q[31:16],
				addr_q[15:13],
				addr_q[12:6],
				addr_q[5:0],
				fault_c,
				tag_q
			};
		end
	end

	wire unused_ok = &{1'b0, arb_co, loc_end_hi_co};
endmodule

`default_nettype wire
