/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_blt_acc: a row address of the blitter's engines (atg_blt_2d,
 * atg_blt_rsv): go loads r = b and starts r += y x s by shift and add, one
 * bit of y a cycle (idle when the bits are used up); add (when idle) adds
 * d to r (the next row), holding idle low until the 8-nibble pipelined add
 * completes.  32-bit wrap.
 * See spec/gpu/blt/atg_blt_acc.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_blt_acc #(
	parameter W = 32
) (
	input wire clk,
	input wire rst_n,
	input wire go,
	input wire [16:0] y,
	input wire [W-1:0] s,
	input wire [W-1:0] b,
	input wire add,
	input wire [W-1:0] d,
	output wire [W-1:0] r,
	output wire idle
);
	/* 2-level registered reset tree (FO <= 16) */
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] rst_s0_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [19:0] rst_s1_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_s0_q <= 5'd0;
		else
			rst_s0_q <= 5'h1F;
	end
	genvar gr_a;
	generate
		for (gr_a = 0; gr_a < 20; gr_a = gr_a + 1) begin : g_rst_s1
			wire rst_s0_w = rst_s0_q[gr_a / 4];
			always @(posedge clk or negedge rst_s0_w) begin
				if (!rst_s0_w)
					rst_s1_q[gr_a] <= 1'b0;
				else
					rst_s1_q[gr_a] <= 1'b1;
			end
		end
	endgenerate

	wire go_p0, go_p1;
	atg_blt_inv u_gp0 (.a(go), .y(go_p0));
	atg_blt_inv u_gp1 (.a(go), .y(go_p1));
	wire [16:0] go_n;
	wire [6:0] add_n;
	genvar gi_a;
	generate
		for (gi_a = 0; gi_a < 17; gi_a = gi_a + 1) begin : g_ginv
			atg_blt_inv u_ginv (.a(gi_a < 9 ? go_p0 : go_p1), .y(go_n[gi_a]));
		end
		for (gi_a = 0; gi_a < 7; gi_a = gi_a + 1) begin : g_ainv
			atg_blt_inv u_ainv (.a(add), .y(add_n[gi_a]));
		end
	endgenerate

	reg [16:0] my_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [W-1:0] ms_pipe [0:7];
	reg [16:0] mul_sr;
	reg mul_sr_ms0;
	(* keep = "true", equivalent_register_removal = "no" *) reg mul_run_ctl, mul_run_sr1, mul_run_ms_en, mul_run_my0, mul_run_my1, mul_run_my2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] mul_run_ms;
	reg [7:0] mul_pipe;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] add_hi_q;
	reg c16_q;
	localparam integer HI_W  = W - 16;
	localparam integer HI_N  = (HI_W + 3) / 4;
	localparam integer TOP_W = W - 28;
	reg [HI_W-1:0] d_hi_q;
	reg [6:0] mul_en_d;
	reg idle_q;
	assign idle = idle_q;

	reg [W-1:0] r_q;
	assign r = r_q;

	reg [6:0] c_q;

	wire [3:0] sum_n [0:6];
	wire [TOP_W-1:0] sum_n7;
	wire [7:0] c_w;
	genvar gn;
	generate
		for (gn = 0; gn < 8; gn = gn + 1) begin : g_nib
			wire en_m;
			wire ci_w;
			if (gn == 0) begin : g_nib0
				assign en_m = mul_pipe[0] && my_r[0];
				assign ci_w = 1'b0;
			end else begin : g_nibn
				assign en_m = mul_en_d[gn-1];
				assign ci_w = c_q[gn-1];
			end
			if (gn == 7) begin : g_nib7_fast
				wire [TOP_W-1:0] op_b7 = {TOP_W{en_m}} & ms_pipe[7][W-1:28];
				wire [1:0] s7_lo, s7_hi0, s7_hi1;
				wire c7_lo, c7_hi0, c7_hi1, c7_31;
				am_add #(.W(2)) u_add_n7_lo  (.a(r_q[29:28]), .b(op_b7[1:0]), .ci(ci_w), .s(s7_lo),  .co(c7_lo));
				am_add #(.W(2)) u_add_n7_hi0 (.a(r_q[31:30]), .b(op_b7[3:2]), .ci(1'b0), .s(s7_hi0), .co(c7_hi0));
				am_add #(.W(2)) u_add_n7_hi1 (.a(r_q[31:30]), .b(op_b7[3:2]), .ci(1'b1), .s(s7_hi1), .co(c7_hi1));
				assign sum_n7[3:0] = {c7_lo ? s7_hi1 : s7_hi0, s7_lo};
				assign c7_31       = c7_lo ? c7_hi1 : c7_hi0;
				if (TOP_W > 4) begin : g_nib7_ext
					localparam integer EXT_W = TOP_W - 4;
					wire [EXT_W-1:0] ext_s0, ext_s1;
					wire ext_co0, ext_co1;
					am_add #(.W(EXT_W)) u_add_n7_e0 (.a(r_q[W-1:32]), .b(op_b7[TOP_W-1:4]), .ci(1'b0), .s(ext_s0), .co(ext_co0));
					am_add #(.W(EXT_W)) u_add_n7_e1 (.a(r_q[W-1:32]), .b(op_b7[TOP_W-1:4]), .ci(1'b1), .s(ext_s1), .co(ext_co1));
					assign sum_n7[TOP_W-1:4] = c7_31 ? ext_s1 : ext_s0;
					assign c_w[7]            = c7_31 ? ext_co1 : ext_co0;
				end else begin : g_nib7_32
					assign c_w[7] = c7_31;
				end
			end else begin : g_nib_4
				wire [3:0] op_b = {4{en_m}} & ms_pipe[gn][gn*4 +: 4];
				am_add #(.W(4)) u_add_n (.a(r_q[gn*4 +: 4]), .b(op_b), .ci(ci_w), .s(sum_n[gn]), .co(c_w[gn]));
			end
		end
	endgenerate

	/* Dedicated carry-select adders: 4+3+3+3+3 for lo16 (<= 11 cmos3) and 4b chunks for hi. */
	wire [3:0]  cs_lo0_s;
	wire        cs_lo0_co;
	wire [2:0]  cs_lo_s0 [1:4], cs_lo_s1 [1:4];
	wire [4:1]  cs_lo_co0, cs_lo_co1, cs_lo_p, cs_lo_c;
	wire [3:0]  cs_hi_s0 [0:HI_N-1], cs_hi_s1 [0:HI_N-1];
	wire [HI_N-1:0] cs_hi_co0, cs_hi_co1, cs_hi_p, cs_hi_c;
	am_add #(.W(4)) u_lo0 (.a(r_q[3:0]), .b(d[3:0]), .ci(1'b0), .s(cs_lo0_s), .co(cs_lo0_co));
	genvar ga;
	generate
		for (ga = 1; ga <= 4; ga = ga + 1) begin : g_lo3
			wire [2:0] al3 = r_q[4 + (ga-1)*3 +: 3];
			wire [2:0] bl3 = d[4 + (ga-1)*3 +: 3];
			assign cs_lo_p[ga] = &(al3 ^ bl3);
			am_add #(.W(3)) u_lo3_0 (.a(al3), .b(bl3), .ci(1'b0), .s(cs_lo_s0[ga]), .co(cs_lo_co0[ga]));
			am_add #(.W(3)) u_lo3_1 (.a(al3), .b(bl3), .ci(1'b1), .s(cs_lo_s1[ga]), .co(cs_lo_co1[ga]));
		end
		for (ga = 0; ga < HI_N; ga = ga + 1) begin : g_cs4
			localparam integer GW = ((ga * 4 + 4) <= HI_W) ? 4 : (HI_W - ga * 4);
			wire [GW-1:0] ah_g = r_q[16 + ga*4 +: GW];
			wire [GW-1:0] bh_g = d_hi_q[ga*4 +: GW];
			wire [GW-1:0] hs0, hs1;
			assign cs_hi_p[ga] = &(ah_g ^ bh_g);
			if (ga == 0) begin : g_hi0
				am_add #(.W(GW)) u_hi0 (.a(ah_g), .b(bh_g), .ci(c16_q), .s(hs0), .co(cs_hi_co0[0]));
				assign hs1 = hs0;
				assign cs_hi_co1[0] = cs_hi_co0[0];
			end else begin : g_hin
				am_add #(.W(GW)) u_hi0 (.a(ah_g), .b(bh_g), .ci(1'b0), .s(hs0), .co(cs_hi_co0[ga]));
				am_add #(.W(GW)) u_hi1 (.a(ah_g), .b(bh_g), .ci(1'b1), .s(hs1), .co(cs_hi_co1[ga]));
			end
			assign cs_hi_s0[ga] = {{(4-GW){1'b0}}, hs0};
			assign cs_hi_s1[ga] = {{(4-GW){1'b0}}, hs1};
		end
	endgenerate
	assign cs_lo_c[1] = cs_lo0_co;
	assign cs_lo_c[2] = cs_lo_co0[1] | (cs_lo_p[1] & cs_lo0_co);
	assign cs_lo_c[3] = cs_lo_co0[2] | (cs_lo_p[2] & cs_lo_co0[1]) | (cs_lo_p[2] & cs_lo_p[1] & cs_lo0_co);
	assign cs_lo_c[4] = cs_lo_co0[3] | (cs_lo_p[3] & cs_lo_co0[2]) | (cs_lo_p[3] & cs_lo_p[2] & cs_lo_co0[1]) |
	                    (cs_lo_p[3] & cs_lo_p[2] & cs_lo_p[1] & cs_lo0_co);
	wire cs_co_lo = cs_lo_co0[4] | (cs_lo_p[4] & cs_lo_c[4]);
	wire [15:0] add_sum_lo = {
		cs_lo_c[4] ? cs_lo_s1[4] : cs_lo_s0[4],
		cs_lo_c[3] ? cs_lo_s1[3] : cs_lo_s0[3],
		cs_lo_c[2] ? cs_lo_s1[2] : cs_lo_s0[2],
		cs_lo_c[1] ? cs_lo_s1[1] : cs_lo_s0[1],
		cs_lo0_s
	};

	function [HI_N-1:0] fn_cs_hi_c;
		input [HI_N-1:0] co0_in;
		input [HI_N-1:0] p_in;
		input c0_in;
		integer fk;
		begin
			fn_cs_hi_c[0] = c0_in;
			for (fk = 1; fk < HI_N; fk = fk + 1)
				fn_cs_hi_c[fk] = co0_in[fk-1] | (p_in[fk-1] & fn_cs_hi_c[fk-1]);
		end
	endfunction
	assign cs_hi_c = fn_cs_hi_c(cs_hi_co0, cs_hi_p, c16_q);
	wire [HI_N*4-1:0] add_sum_hi_full;
	genvar gc;
	generate
		for (gc = 0; gc < HI_N; gc = gc + 1) begin : g_his
			if (gc == 0) begin : g_hs0
				assign add_sum_hi_full[3:0] = cs_hi_s0[0];
			end else begin : g_hsn
				assign add_sum_hi_full[gc*4 +: 4] = cs_hi_c[gc] ? cs_hi_s1[gc] : cs_hi_s0[gc];
			end
		end
	endgenerate
	wire [HI_W-1:0] add_sum_hi = add_sum_hi_full[HI_W-1:0];

	wire mul_last = mul_sr[0];
	wire idle_next = mul_pipe[7] || add_hi_q[0];

	always @(posedge clk or negedge rst_s1_q[19]) begin
		if (!rst_s1_q[19]) begin
			mul_run_ms <= 8'd0;
		end else if (go_n[15]) begin
			mul_run_ms <= 8'hFF;
		end else if (mul_run_ms_en && mul_sr_ms0) begin
			mul_run_ms <= 8'd0;
		end
	end

	always @(posedge clk or negedge rst_s1_q[0]) begin
		if (!rst_s1_q[0]) begin
			mul_run_ctl <= 1'b0;
			mul_run_sr1 <= 1'b0;
			mul_run_ms_en <= 1'b0;
			mul_run_my0 <= 1'b0;
			mul_run_my1 <= 1'b0;
			mul_run_my2 <= 1'b0;
			idle_q      <= 1'b1;
		end else begin
			if (go_n[0]) begin
				mul_run_ctl <= 1'b1;
				mul_run_sr1 <= 1'b1;
				mul_run_ms_en <= 1'b1;
				mul_run_my0 <= 1'b1;
				mul_run_my1 <= 1'b1;
				mul_run_my2 <= 1'b1;
				idle_q      <= 1'b0;
			end else if (!add_n[0]) begin
				idle_q      <= 1'b0;
			end else begin
				if (mul_run_ctl && mul_last) begin
					mul_run_ctl <= 1'b0;
					mul_run_sr1 <= 1'b0;
					mul_run_ms_en <= 1'b0;
					mul_run_my0 <= 1'b0;
					mul_run_my1 <= 1'b0;
					mul_run_my2 <= 1'b0;
				end
				if (idle_next)
					idle_q <= 1'b1;
			end
		end
	end

	always @(posedge clk or negedge rst_s1_q[14]) begin
		if (!rst_s1_q[14]) begin
			mul_sr[7:0] <= 8'd0;
			mul_sr_ms0  <= 1'b0;
		end else if (go_n[1]) begin
			mul_sr[7:0] <= 8'd0;
			mul_sr_ms0  <= 1'b0;
		end else if (mul_run_ctl) begin
			mul_sr[7:0] <= mul_sr[8:1];
			mul_sr_ms0  <= mul_sr[1];
		end
	end

	always @(posedge clk or negedge rst_s1_q[16]) begin
		if (!rst_s1_q[16]) begin
			mul_sr[16:8] <= 9'd0;
		end else if (go_n[12]) begin
			mul_sr[16:8] <= 9'h100;
		end else if (mul_run_sr1) begin
			mul_sr[16:8] <= {1'b0, mul_sr[16:9]};
		end
	end

	always @(posedge clk or negedge rst_s1_q[1]) begin
		if (!rst_s1_q[1]) begin
			mul_pipe <= 8'd0;
		end else if (go_n[2]) begin
			mul_pipe <= 8'b00000001;
		end else if (!add_n[1]) begin
			mul_pipe <= 8'd0;
		end else begin
			mul_pipe[0]   <= mul_run_ctl && !mul_last;
			mul_pipe[7:1] <= mul_pipe[6:0];
		end
	end

	always @(posedge clk or negedge rst_s1_q[17]) begin
		if (!rst_s1_q[17]) begin
			add_hi_q <= 4'd0;
			c16_q    <= 1'b0;
		end else if (go_n[15]) begin
			add_hi_q <= 4'd0;
		end else if (!add_n[6]) begin
			add_hi_q <= 4'hF;
			c16_q    <= cs_co_lo;
		end else begin
			add_hi_q <= 4'd0;
		end
	end

	always @(posedge clk or negedge rst_s1_q[8]) begin
		if (!rst_s1_q[8]) begin
			d_hi_q[7:0] <= 8'd0;
		end else if (!add_n[4]) begin
			d_hi_q[7:0] <= d[23:16];
		end
	end

	always @(posedge clk or negedge rst_s1_q[9]) begin
		if (!rst_s1_q[9]) begin
			d_hi_q[HI_W-1:8] <= {(HI_W-8){1'b0}};
		end else if (!add_n[5]) begin
			d_hi_q[HI_W-1:8] <= d[W-1:24];
		end
	end

	always @(posedge clk or negedge rst_s1_q[2]) begin
		if (!rst_s1_q[2]) begin
			my_r[5:0] <= 6'd0;
		end else if (go_n[3]) begin
			my_r[5:0] <= y[5:0];
		end else if (mul_run_my0) begin
			my_r[5:0] <= my_r[6:1];
		end
	end

	always @(posedge clk or negedge rst_s1_q[10]) begin
		if (!rst_s1_q[10]) begin
			my_r[11:6] <= 6'd0;
		end else if (go_n[4]) begin
			my_r[11:6] <= y[11:6];
		end else if (mul_run_my1) begin
			my_r[11:6] <= my_r[12:7];
		end
	end

	always @(posedge clk or negedge rst_s1_q[18]) begin
		if (!rst_s1_q[18]) begin
			my_r[16:12] <= 5'd0;
		end else if (go_n[16]) begin
			my_r[16:12] <= y[16:12];
		end else if (mul_run_my2) begin
			my_r[16:12] <= {1'b0, my_r[16:13]};
		end
	end

	always @(posedge clk or negedge rst_s1_q[3]) begin
		if (!rst_s1_q[3]) ms_pipe[0][7:0] <= 8'd0;
		else if (go_n[5]) ms_pipe[0][7:0] <= s[7:0];
		else begin
			if (mul_run_ms[0]) ms_pipe[0][3:0] <= {ms_pipe[0][2:0], 1'b0};
			if (mul_run_ms[1]) ms_pipe[0][7:4] <= ms_pipe[0][6:3];
		end
	end

	always @(posedge clk or negedge rst_s1_q[11]) begin
		if (!rst_s1_q[11]) ms_pipe[0][15:8] <= 8'd0;
		else if (go_n[6]) ms_pipe[0][15:8] <= s[15:8];
		else begin
			if (mul_run_ms[2]) ms_pipe[0][11:8]  <= ms_pipe[0][10:7];
			if (mul_run_ms[3]) ms_pipe[0][15:12] <= ms_pipe[0][14:11];
		end
	end

	always @(posedge clk or negedge rst_s1_q[4]) begin
		if (!rst_s1_q[4]) ms_pipe[0][23:16] <= 8'd0;
		else if (go_n[7]) ms_pipe[0][23:16] <= s[23:16];
		else begin
			if (mul_run_ms[4]) ms_pipe[0][19:16] <= ms_pipe[0][18:15];
			if (mul_run_ms[5]) ms_pipe[0][23:20] <= ms_pipe[0][22:19];
		end
	end

	always @(posedge clk or negedge rst_s1_q[12]) begin
		if (!rst_s1_q[12]) ms_pipe[0][W-1:24] <= {(W-24){1'b0}};
		else if (go_n[13]) ms_pipe[0][W-1:24] <= s[W-1:24];
		else begin
			if (mul_run_ms[6]) ms_pipe[0][27:24]  <= ms_pipe[0][26:23];
			if (mul_run_ms[7]) ms_pipe[0][W-1:28] <= ms_pipe[0][W-2:27];
		end
	end

	always @(posedge clk or negedge rst_s1_q[5]) begin
		if (!rst_s1_q[5]) begin
			c_q      <= 7'd0;
			mul_en_d <= 7'd0;
		end else if (go_n[14]) begin
			c_q      <= 7'd0;
			mul_en_d <= 7'd0;
		end else begin
			c_q      <= c_w[6:0];
			mul_en_d <= {mul_en_d[5:0], mul_pipe[0] && my_r[0]};
		end
	end

	wire [7:0] r_q_d0 = go_n[8]  ? b[7:0]    : (!add_n[2] ? add_sum_lo[7:0]  : {sum_n[1], sum_n[0]});
	wire [7:0] r_q_d1 = go_n[9]  ? b[15:8]   : (!add_n[3] ? add_sum_lo[15:8] : {sum_n[3], sum_n[2]});
	wire [7:0] r_q_d2 = go_n[10] ? b[23:16]  : (add_hi_q[1] ? add_sum_hi[7:0]  : {sum_n[5], sum_n[4]});
	wire [W-25:0] r_q_d3 = go_n[11] ? b[W-1:24] : (add_hi_q[2] ? add_sum_hi[HI_W-1:8] : {sum_n7, sum_n[6]});

	always @(posedge clk or negedge rst_s1_q[6]) begin
		if (!rst_s1_q[6]) r_q[7:0] <= 8'd0;
		else r_q[7:0] <= r_q_d0;
	end

	always @(posedge clk or negedge rst_s1_q[13]) begin
		if (!rst_s1_q[13]) r_q[15:8] <= 8'd0;
		else r_q[15:8] <= r_q_d1;
	end

	always @(posedge clk or negedge rst_s1_q[7]) begin
		if (!rst_s1_q[7]) r_q[23:16] <= 8'd0;
		else r_q[23:16] <= r_q_d2;
	end

	always @(posedge clk or negedge rst_s1_q[15]) begin
		if (!rst_s1_q[15]) r_q[W-1:24] <= {(W-24){1'b0}};
		else r_q[W-1:24] <= r_q_d3;
	end

	integer kp;
	always @(posedge clk) begin
		for (kp = 1; kp < 8; kp = kp + 1) begin
			ms_pipe[kp] <= ms_pipe[kp-1];
		end
	end
	wire unused_ok = &{1'b0, cs_lo_co1, cs_hi_co1, cs_hi_co0[HI_N-1], cs_hi_p[HI_N-1], cs_hi_c[0], add_hi_q[3], c_w[7], go_n[15], rst_s1_q[19], rst_s1_q[15]};
endmodule

`default_nettype wire
