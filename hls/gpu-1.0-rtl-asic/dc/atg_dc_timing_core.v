/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_timing_core: Stage 3 ASIC-optimized CRTC display timing generator.
 *   - Class E (valid/ready elastic boundary) via am_skid (Feedthrough = 0)
 *   - 2-stage async-assert / sync-deassert reset tree (core_rst_s0_q -> core_rst_s1_q)
 *   - Reset-free datapath registers (RstInD/EN = 0)
 *   - 4-cycle FSM with 12-bit/16-bit split adders for cmos3 <= 12 (13 FO4)
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_timing_core (
	input  wire        clk,
	input  wire        rst_n,
	input  wire [98:0] _ctrl_in,
	input  wire        _ctrl_in_vld,
	input  wire        _sig_out_rdy,
	output wire        _ctrl_in_rdy,
	output wire [59:0] _sig_out,
	output wire        _sig_out_vld
);
	localparam [2:0] ST_IDLE = 3'd0;
	localparam [2:0] ST_S1   = 3'd1;
	localparam [2:0] ST_S2   = 3'd2;
	localparam [2:0] ST_S3   = 3'd3;
	localparam [2:0] ST_S4   = 3'd4;
	localparam [2:0] ST_OUT  = 3'd5;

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
	wire        in_valid;
	wire        in_ready;
	wire        in_skid_rdy;
	wire [98:0] in_data;

	am_skid #(.W(99), .RST_DATA(0)) u_in_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(_ctrl_in_vld), .in_ready(in_skid_rdy), .in_data(_ctrl_in),
		.out_valid(in_valid), .out_ready(in_ready), .out_data(in_data)
	);
	assign _ctrl_in_rdy = in_skid_rdy & core_rst_s1_q;

	reg         out_valid_q;
	wire        out_ready;
	reg  [59:0] out_data_q;

	am_skid #(.W(60), .RST_DATA(0)) u_out_skid (
		.clk(clk), .rst_n(core_rst_s1_q),
		.in_valid(out_valid_q), .in_ready(out_ready), .in_data(out_data_q),
		.out_valid(_sig_out_vld), .out_ready(_sig_out_rdy), .out_data(_sig_out)
	);

	/* Unpack DcTimingIn (99b) */
	wire        in_enable    = in_data[98];
	wire [11:0] in_h_active  = in_data[97:86];
	wire [11:0] in_h_fp      = in_data[85:74];
	wire [11:0] in_h_sync    = in_data[73:62];
	wire [11:0] in_h_bp      = in_data[61:50];
	wire [11:0] in_v_active  = in_data[49:38];
	wire [11:0] in_v_fp      = in_data[37:26];
	wire [11:0] in_v_sync    = in_data[25:14];
	wire [11:0] in_v_bp      = in_data[13:2];
	wire        in_hsync_pol = in_data[1];
	wire        in_vsync_pol = in_data[0];

	/* Control registers */
	reg [2:0]  state_q;
	reg [11:0] h_q, v_q;
	reg [15:0] fc_lo_q, fc_hi_q;

	/* Datapath registers (reset-free) */
	reg        en_q, hpol_q, vpol_q;
	reg [11:0] h_act_q, v_act_q, h_sync_q, v_sync_q, h_bp_q, v_bp_q;
	reg [11:0] h_ss_q, v_ss_q, h_se_q, v_se_q, h_tot_q, v_tot_q;
	reg [11:0] h_p1_q, v_p1_q, h_tm1_q, v_tm1_q;
	reg        de_q, hs_q, vs_q, vs_start_q;

	/* 12-bit adders */
	wire [11:0] h_ss_c, v_ss_c, h_se_c, v_se_c, h_tot_c, v_tot_c;
	wire [11:0] h_p1_c, v_p1_c, h_tm1_c, v_tm1_c;
	wire [9:0]  add_unused;

	am_add #(.W(12)) u_h_ss  (.a(in_h_active), .b(in_h_fp),   .ci(1'b0), .s(h_ss_c),  .co(add_unused[0]));
	am_add #(.W(12)) u_v_ss  (.a(in_v_active), .b(in_v_fp),   .ci(1'b0), .s(v_ss_c),  .co(add_unused[1]));
	am_add #(.W(12)) u_h_se  (.a(h_ss_q),      .b(h_sync_q),  .ci(1'b0), .s(h_se_c),  .co(add_unused[2]));
	am_add #(.W(12)) u_v_se  (.a(v_ss_q),      .b(v_sync_q),  .ci(1'b0), .s(v_se_c),  .co(add_unused[3]));
	am_add #(.W(12)) u_h_tot (.a(h_se_q),      .b(h_bp_q),    .ci(1'b0), .s(h_tot_c), .co(add_unused[4]));
	am_add #(.W(12)) u_v_tot (.a(v_se_q),      .b(v_bp_q),    .ci(1'b0), .s(v_tot_c), .co(add_unused[5]));
	am_add #(.W(12)) u_h_p1  (.a(h_q),         .b(12'd1),     .ci(1'b0), .s(h_p1_c),  .co(add_unused[6]));
	am_add #(.W(12)) u_v_p1  (.a(v_q),         .b(12'd1),     .ci(1'b0), .s(v_p1_c),  .co(add_unused[7]));
	am_add #(.W(12)) u_h_tm1 (.a(h_tot_q),     .b(12'hfff),   .ci(1'b0), .s(h_tm1_c), .co(add_unused[8]));
	am_add #(.W(12)) u_v_tm1 (.a(v_tot_q),     .b(12'hfff),   .ci(1'b0), .s(v_tm1_c), .co(add_unused[9]));

	/* 16-bit split frame_count + 1 */
	wire [15:0] fc_next_lo, fc_next_hi;
	wire        fc_lo_co, fc_hi_co;
	wire        fc_lo_all1 = &fc_lo_q;
	am_add #(.W(16)) u_fc_lo (.a(fc_lo_q), .b(16'd1), .ci(1'b0),       .s(fc_next_lo), .co(fc_lo_co));
	am_add #(.W(16)) u_fc_hi (.a(fc_hi_q), .b(16'd0), .ci(fc_lo_all1), .s(fc_next_hi), .co(fc_hi_co));

	/* 12-bit comparisons (cmos3 <= 10) */
	wire h_in_sync = (h_q >= h_ss_q) && (h_q < h_se_q);
	wire v_in_sync = (v_q >= v_ss_q) && (v_q < v_se_q);
	wire de_c      = (h_q < h_act_q) && (v_q < v_act_q);
	wire hs_c      = hpol_q ? h_in_sync : !h_in_sync;
	wire vs_c      = vpol_q ? v_in_sync : !v_in_sync;
	wire vs_st_c   = (h_q == 12'd0) && (v_q == v_ss_q);

	wire h_wrap_c  = (h_p1_q >= h_tot_q);
	wire v_wrap_c  = (v_p1_q >= v_tot_q);
	wire f_wrap_c  = (h_q == h_tm1_q) && (v_q == v_tm1_q);

	assign in_ready = (state_q == ST_IDLE);

	always @(posedge clk or negedge core_rst_s1_q) begin
		if (!core_rst_s1_q) begin
			state_q     <= ST_IDLE;
			h_q         <= 12'd0;
			v_q         <= 12'd490;
			fc_lo_q     <= 16'd0;
			fc_hi_q     <= 16'd0;
			out_valid_q <= 1'b0;
		end else begin
			case (state_q)
				ST_IDLE: begin
					if (in_valid) begin
						state_q <= ST_S1;
					end
				end
				ST_S1: begin
					if (!en_q) begin
						h_q     <= 12'd0;
						v_q     <= v_ss_q;
						state_q <= ST_OUT;
					end else begin
						state_q <= ST_S2;
					end
				end
				ST_S2: begin
					state_q <= ST_S3;
				end
				ST_S3: begin
					state_q <= ST_S4;
				end
				ST_S4: begin
					if (!h_wrap_c) begin
						h_q <= h_p1_q;
					end else if (!v_wrap_c) begin
						h_q <= 12'd0;
						v_q <= v_p1_q;
					end else begin
						h_q <= 12'd0;
						v_q <= 12'd0;
					end
					if (f_wrap_c) begin
						fc_lo_q <= fc_next_lo;
						fc_hi_q <= fc_next_hi;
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
			en_q     <= in_enable;
			hpol_q   <= in_hsync_pol;
			vpol_q   <= in_vsync_pol;
			h_act_q  <= in_h_active;
			v_act_q  <= in_v_active;
			h_sync_q <= in_h_sync;
			v_sync_q <= in_v_sync;
			h_bp_q   <= in_h_bp;
			v_bp_q   <= in_v_bp;
			h_ss_q   <= h_ss_c;
			v_ss_q   <= v_ss_c;
		end else if (state_q == ST_S1) begin
			h_se_q     <= h_se_c;
			v_se_q     <= v_se_c;
			h_p1_q     <= h_p1_c;
			v_p1_q     <= v_p1_c;
			de_q       <= de_c;
			vs_start_q <= vs_st_c;
			if (!en_q) begin
				out_data_q <= {12'd0, v_ss_q, 1'b0, !hpol_q, !vpol_q, 1'b0, fc_hi_q, fc_lo_q};
			end
		end else if (state_q == ST_S2) begin
			h_tot_q <= h_tot_c;
			v_tot_q <= v_tot_c;
			hs_q    <= hs_c;
			vs_q    <= vs_c;
		end else if (state_q == ST_S3) begin
			h_tm1_q <= h_tm1_c;
			v_tm1_q <= v_tm1_c;
		end else if (state_q == ST_S4) begin
			out_data_q <= {h_q, v_q, de_q, hs_q, vs_q, vs_start_q, fc_hi_q, fc_lo_q};
		end
	end

	wire unused_ok = &{1'b0, add_unused, fc_lo_co, fc_hi_co};
endmodule

`default_nettype wire
