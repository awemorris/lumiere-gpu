/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_frontend_core: Stage 3 ASIC-optimized CP ring-fetch & GHCI packet dispatch.
 *   - Class E (valid/ready elastic boundary) via am_skid (Feedthrough = 0)
 *   - 2-stage async-assert / sync-deassert reset tree (core_rst_s0_q -> core_rst_s1_q)
 *   - Reset-free datapath registers (RstInD/EN = 0)
 *   - 16-bit split add/sub/cmp FSM for cmos3 <= 12 (13 FO4)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_frontend_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [129:0] _cmd_in,
	input  wire         _cmd_in_vld,
	input  wire         _disp_out_rdy,
	output wire         _cmd_in_rdy,
	output wire [104:0] _disp_out,
	output wire         _disp_out_vld
);
	localparam [2:0] ST_IDLE = 3'd0;
	localparam [2:0] ST_S1   = 3'd1;
	localparam [2:0] ST_S2   = 3'd2;
	localparam [2:0] ST_S3   = 3'd3;
	localparam [2:0] ST_S4   = 3'd4;
	localparam [2:0] ST_S5   = 3'd5;
	localparam [2:0] ST_S6   = 3'd6;
	localparam [2:0] ST_OUT  = 3'd7;

	localparam [1:0] GHCI_PKT_CLASS_STD    = 2'd0;
	localparam [1:0] GHCI_PKT_CLASS_VENDOR = 2'd1;
	localparam [1:0] GHCI_PKT_CLASS_V      = 2'd2;
	localparam [1:0] GHCI_PKT_CLASS_PAD    = 2'd3;

	localparam [3:0] CP_UNIT_NONE  = 4'd0;
	localparam [3:0] CP_UNIT_STATE = 4'd1;
	localparam [3:0] CP_UNIT_BLT   = 4'd2;
	localparam [3:0] CP_UNIT_VF    = 4'd3;
	localparam [3:0] CP_UNIT_SU    = 4'd4;
	localparam [3:0] CP_UNIT_FENCE = 4'd5;
	localparam [3:0] CP_UNIT_CTL   = 4'd6;
	localparam [3:0] CP_UNIT_CPU   = 4'd7;
	localparam [3:0] CP_UNIT_FAULT = 4'd8;

	localparam [3:0] CP_FAULT_NONE           = 4'd0;
	localparam [3:0] CP_FAULT_CLASS_V_NO_CPU = 4'd2;
	localparam [3:0] CP_FAULT_RING_OVERRUN   = 4'd3;
	localparam [3:0] CP_FAULT_ILLEGAL_OP     = 4'd4;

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
	wire         in_valid;
	wire         in_ready;
	wire         in_skid_rdy;
	wire [129:0] in_data;

	am_skid #(.W(130), .RST_DATA(0)) u_in_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(_cmd_in_vld), .in_ready(in_skid_rdy), .in_data(_cmd_in),
		.out_valid(in_valid), .out_ready(in_ready), .out_data(in_data)
	);
	assign _cmd_in_rdy = in_skid_rdy & core_rst_s1_q;

	reg          out_valid_q;
	wire         out_ready;
	reg  [104:0] out_data_q;

	am_skid #(.W(105), .RST_DATA(0)) u_out_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(out_valid_q), .in_ready(out_ready), .in_data(out_data_q),
		.out_valid(_disp_out_vld), .out_ready(_disp_out_rdy), .out_data(_disp_out)
	);

	/* Unpack input */
	wire [31:0] in_ring_base = in_data[129:98];
	wire [31:0] in_ring_size = in_data[97:66];
	wire [31:0] in_wptr      = in_data[65:34];
	wire [31:0] in_dword0    = in_data[33:2];
	wire        in_has_cpu   = in_data[1];
	wire        in_halt      = in_data[0];

	/* Control & state registers */
	reg [2:0]  state_q;
	reg [31:0] rptr_q;
	reg        idle_empty_q;
	reg        w_gt_r_hi_q, w_eq_r_hi_q, w_ge_r_lo_q;
	reg        sum_gt_sz_hi_q, sum_eq_sz_hi_q, sum_ge_sz_lo_q;
	wire       w_ge_r_q    = w_gt_r_hi_q   | (w_eq_r_hi_q   & w_ge_r_lo_q);
	wire       sum_ge_sz_q = sum_gt_sz_hi_q | (sum_eq_sz_hi_q & sum_ge_sz_lo_q);
	reg        need_gt_avail_q;

	/* Datapath registers (reset-free) */
	reg [31:0] ring_base_q, ring_size_q, wptr_q;
	reg [31:0] fetch_addr_q, avail_q, rptr_sum_q, rptr_wrap_q, next_rptr_q;
	reg        c_fa_q, c_av_sub_q, c_rsum_q, c_av_add_q, c_rwrap_q;
	reg [15:0] fa_lo_q, avail_lo_q, sum_lo_q, wrap_lo_q;

	reg [3:0]  dec_unit_q;
	reg [5:0]  dec_op_q;
	reg [7:0]  dec_tag_q;
	reg [8:0]  dec_total_dw_q;
	reg [7:0]  dec_flags_q;
	reg        dec_fault_q;
	reg [3:0]  dec_fault_kind_q;

	/* Packet decode */
	wire [1:0] pkt_class  = in_dword0[31:30];
	wire [5:0] pkt_op     = in_dword0[29:24];
	wire [7:0] pkt_tag    = in_dword0[23:16];
	wire [7:0] pkt_pay_dw = in_dword0[7:0];
	wire [8:0] pkt_tot_dw;
	wire       tot_dw_co;
	am_add #(.W(9)) u_tot_dw (.a({1'b0, pkt_pay_dw}), .b(9'd1), .ci(1'b0), .s(pkt_tot_dw), .co(tot_dw_co));

	reg [3:0]  c_unit;
	reg [7:0]  c_flags;
	reg        c_fault;
	reg [3:0]  c_fkind;
	always @(*) begin
		c_unit  = CP_UNIT_NONE;
		c_flags = 8'h00;
		c_fault = 1'b0;
		c_fkind = CP_FAULT_NONE;
		if (pkt_class == GHCI_PKT_CLASS_PAD) begin
			c_unit  = CP_UNIT_NONE;
			c_flags = 8'b0000_0010;
		end else if (pkt_class == GHCI_PKT_CLASS_V) begin
			c_unit  = in_has_cpu ? CP_UNIT_CPU : CP_UNIT_FAULT;
			c_flags = in_has_cpu ? 8'b0000_0001 : 8'h00;
			c_fault = !in_has_cpu;
			c_fkind = in_has_cpu ? CP_FAULT_NONE : CP_FAULT_CLASS_V_NO_CPU;
		end else if (pkt_class == GHCI_PKT_CLASS_STD) begin
			case (pkt_op)
				6'd0: begin c_unit = CP_UNIT_NONE;  c_flags = 8'b0000_0000; end
				6'd1: begin c_unit = CP_UNIT_STATE; c_flags = 8'b0001_0000; end
				6'd2: begin c_unit = CP_UNIT_BLT;   c_flags = 8'b1000_0000; end
				6'd3: begin c_unit = CP_UNIT_VF;    c_flags = 8'b0100_0000; end
				6'd4: begin c_unit = CP_UNIT_SU;    c_flags = 8'b0010_0000; end
				6'd5: begin c_unit = CP_UNIT_FENCE; c_flags = 8'b0000_1000; end
				6'd6: begin c_unit = CP_UNIT_CTL;   c_flags = 8'b0000_0100; end
				default: begin
					c_unit  = CP_UNIT_FAULT;
					c_fault = 1'b1;
					c_fkind = CP_FAULT_ILLEGAL_OP;
				end
			endcase
		end else begin
			c_unit  = CP_UNIT_FAULT;
			c_fault = 1'b1;
			c_fkind = CP_FAULT_ILLEGAL_OP;
		end
	end

	/* 16-bit split add/sub units for ring arithmetic (cmos3 <= 12) */
	wire [31:0] rptr_bytes = {rptr_q[29:0], 2'b00};
	wire [15:0] fa_lo, fa_hi;
	wire        fa_lo_co, fa_hi_co;
	am_add #(.W(16)) u_fa_lo (.a(in_ring_base[15:0]), .b(rptr_bytes[15:0]),  .ci(1'b0),   .s(fa_lo), .co(fa_lo_co));
	am_add #(.W(16)) u_fa_hi (.a(ring_base_q[31:16]), .b(rptr_bytes[31:16]), .ci(c_fa_q), .s(fa_hi), .co(fa_hi_co));

	/* wptr >= rptr split 16-bit compare (registered in ST_IDLE -> ST_S1) */
	wire w_eq_r_lo = (in_wptr[15:0]  == rptr_q[15:0]);
	wire w_eq_r_hi = (in_wptr[31:16] == rptr_q[31:16]);
	wire w_gt_r_hi = (in_wptr[31:16] >  rptr_q[31:16]);
	wire w_ge_r_lo = (in_wptr[15:0]  >= rptr_q[15:0]);

	/* avail sub: (w_ge_r ? wptr : ring_size) - rptr */
	wire [15:0] av_sub_a_lo = w_ge_r_q ? wptr_q[15:0]  : ring_size_q[15:0];
	wire [15:0] av_sub_a_hi = w_ge_r_q ? wptr_q[31:16] : ring_size_q[31:16];
	wire [15:0] av_sub_lo, av_sub_hi;
	wire        av_sub_lo_bo, av_sub_hi_bo;
	am_sub #(.W(16)) u_av_sub_lo (.a(av_sub_a_lo), .b(rptr_q[15:0]),  .bi(1'b0),       .d(av_sub_lo), .bo(av_sub_lo_bo));
	am_sub #(.W(16)) u_av_sub_hi (.a(av_sub_a_hi), .b(rptr_q[31:16]), .bi(c_av_sub_q), .d(av_sub_hi), .bo(av_sub_hi_bo));

	/* avail add (when !w_ge_r): avail_q + wptr_q */
	wire [15:0] av_add_lo, av_add_hi;
	wire        av_add_lo_co, av_add_hi_co;
	am_add #(.W(16)) u_av_add_lo (.a(avail_q[15:0]),  .b(wptr_q[15:0]),  .ci(1'b0),       .s(av_add_lo), .co(av_add_lo_co));
	am_add #(.W(16)) u_av_add_hi (.a(avail_q[31:16]), .b(wptr_q[31:16]), .ci(c_av_add_q), .s(av_add_hi), .co(av_add_hi_co));

	/* rptr_sum = rptr_q + dec_total_dw_q */
	wire [15:0] rsum_lo, rsum_hi;
	wire        rsum_lo_co, rsum_hi_co;
	am_add #(.W(16)) u_rsum_lo (.a(rptr_q[15:0]),  .b({7'd0, dec_total_dw_q}), .ci(1'b0),     .s(rsum_lo), .co(rsum_lo_co));
	am_add #(.W(16)) u_rsum_hi (.a(rptr_q[31:16]), .b(16'd0),                  .ci(c_rsum_q), .s(rsum_hi), .co(rsum_hi_co));

	/* rptr_sum >= ring_size */
	wire sum_gt_sz_hi = (rptr_sum_q[31:16] >  ring_size_q[31:16]);
	wire sum_eq_sz_hi = (rptr_sum_q[31:16] == ring_size_q[31:16]);
	wire sum_ge_sz_lo = (rptr_sum_q[15:0]  >= ring_size_q[15:0]);

	/* rptr_wrap = rptr_sum_q - ring_size_q */
	wire [15:0] rwrap_lo, rwrap_hi;
	wire        rwrap_lo_bo, rwrap_hi_bo;
	am_sub #(.W(16)) u_rwrap_lo (.a(rptr_sum_q[15:0]),  .b(ring_size_q[15:0]),  .bi(1'b0),      .d(rwrap_lo), .bo(rwrap_lo_bo));
	am_sub #(.W(16)) u_rwrap_hi (.a(rptr_sum_q[31:16]), .b(ring_size_q[31:16]), .bi(c_rwrap_q), .d(rwrap_hi), .bo(rwrap_hi_bo));

	/* need_dw > avail_q */
	reg         ring_sz_zero_q;
	wire        need_gt_avail = (avail_q[31:16] == 16'd0) && ({7'd0, dec_total_dw_q} > avail_q[15:0]);
	wire [31:0] next_rptr_c = ring_sz_zero_q ? 32'd0 : (sum_ge_sz_q ? rptr_wrap_q : rptr_sum_q);

	assign in_ready = (state_q == ST_IDLE);

	always @(posedge clk or negedge core_rst_s1_q) begin
		if (!core_rst_s1_q) begin
			state_q      <= ST_IDLE;
			rptr_q       <= 32'd0;
			out_valid_q  <= 1'b0;
			idle_empty_q    <= 1'b0;
			w_gt_r_hi_q     <= 1'b0;
			w_eq_r_hi_q     <= 1'b0;
			w_ge_r_lo_q     <= 1'b0;
			sum_gt_sz_hi_q  <= 1'b0;
			sum_eq_sz_hi_q  <= 1'b0;
			sum_ge_sz_lo_q  <= 1'b0;
			need_gt_avail_q <= 1'b0;
		end else begin
			case (state_q)
				ST_IDLE: begin
					if (in_valid) begin
						idle_empty_q <= in_halt || (w_eq_r_lo && w_eq_r_hi);
						w_gt_r_hi_q  <= w_gt_r_hi;
						w_eq_r_hi_q  <= w_eq_r_hi;
						w_ge_r_lo_q  <= w_ge_r_lo;
						state_q      <= ST_S1;
					end
				end
				ST_S1: begin
					if (idle_empty_q) begin
						state_q <= ST_OUT;
					end else begin
						state_q <= ST_S2;
					end
				end
				ST_S2: begin
					state_q <= ST_S3;
				end
				ST_S3: begin
					sum_gt_sz_hi_q <= sum_gt_sz_hi;
					sum_eq_sz_hi_q <= sum_eq_sz_hi;
					sum_ge_sz_lo_q <= sum_ge_sz_lo;
					state_q        <= ST_S4;
				end
				ST_S4: begin
					state_q <= ST_S5;
				end
				ST_S5: begin
					need_gt_avail_q <= need_gt_avail;
					state_q         <= ST_S6;
				end
				ST_S6: begin
					if (!need_gt_avail_q) begin
						rptr_q <= next_rptr_q;
					end
					state_q <= ST_OUT;
				end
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
			ring_base_q      <= in_ring_base;
			ring_size_q      <= in_ring_size;
			ring_sz_zero_q   <= (in_ring_size[31:16] == 16'd0) && (in_ring_size[15:0] == 16'd0);
			wptr_q           <= in_wptr;
			fa_lo_q          <= fa_lo;
			c_fa_q           <= fa_lo_co;
			dec_unit_q       <= c_unit;
			dec_op_q         <= pkt_op;
			dec_tag_q        <= pkt_tag;
			dec_total_dw_q   <= pkt_tot_dw;
			dec_flags_q      <= c_flags;
			dec_fault_q      <= c_fault;
			dec_fault_kind_q <= c_fkind;
		end else if (state_q == ST_S1) begin
			fetch_addr_q <= {fa_hi, fa_lo_q};
			avail_lo_q   <= av_sub_lo;
			c_av_sub_q   <= av_sub_lo_bo;
			sum_lo_q     <= rsum_lo;
			c_rsum_q     <= rsum_lo_co;
			if (idle_empty_q) begin
				out_data_q <= {
					1'b0, CP_UNIT_NONE, 6'd0, 8'd0, 9'd0, 8'd0,
					1'b0, CP_FAULT_NONE, rptr_q, {fa_hi, fa_lo_q}
				};
			end
		end else if (state_q == ST_S2) begin
			avail_q    <= {av_sub_hi, avail_lo_q};
			rptr_sum_q <= {rsum_hi, sum_lo_q};
		end else if (state_q == ST_S3) begin
			avail_lo_q <= av_add_lo;
			c_av_add_q <= av_add_lo_co;
			wrap_lo_q  <= rwrap_lo;
			c_rwrap_q  <= rwrap_lo_bo;
		end else if (state_q == ST_S4) begin
			if (!w_ge_r_q) begin
				avail_q <= {av_add_hi, avail_lo_q};
			end
			rptr_wrap_q <= {rwrap_hi, wrap_lo_q};
		end else if (state_q == ST_S5) begin
			next_rptr_q <= next_rptr_c;
		end else if (state_q == ST_S6) begin
			if (need_gt_avail_q) begin
				out_data_q <= {
					1'b1, CP_UNIT_FAULT, dec_op_q, dec_tag_q, dec_total_dw_q,
					dec_flags_q, 1'b1, CP_FAULT_RING_OVERRUN, rptr_q, fetch_addr_q
				};
			end else begin
				out_data_q <= {
					1'b1, dec_unit_q, dec_op_q, dec_tag_q, dec_total_dw_q,
					dec_flags_q, dec_fault_q, dec_fault_kind_q, next_rptr_q, fetch_addr_q
				};
			end
		end
	end

	wire unused_ok = &{1'b0, tot_dw_co, fa_hi_co, av_sub_hi_bo, av_add_hi_co, rsum_hi_co, rwrap_hi_bo};
endmodule

`default_nettype wire
