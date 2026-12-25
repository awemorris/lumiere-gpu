/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_div: a W-bit unsigned integer divider, one quotient bit per cycle.
 * Optimized with Non-Restoring division: uses am_addsub of W+2 bits.
 *
 * Eliminates the restoring multiplexer from the critical path: the adder/
 * subtractor result drives flip-flop inputs directly with no MUX delay.
 * Add/subtract control is decided by the sign bit of the previous remainder
 * register.
 *
 *   start (one cycle, while !busy) takes a (dividend) and b (divisor);
 *   busy is 1 for W cycles; then done pulses for one cycle with q = a / b
 *   and r = a % b, which hold until the next start.
 *
 * b = 0 gives q = all ones and r = a (as RISC-V's divu and remu). Signed
 * division is the caller's (the magnitudes here, the signs outside). rst_n
 * stops a division.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_div #(
	parameter W = 32,
	parameter CW = 6	/* clog2(W + 1): the step counter */
) (
	input wire clk,
	input wire rst_n,
	input wire start,
	input wire [W-1:0] a,
	input wire [W-1:0] b,
	output reg busy,
	output reg done,
	output wire [W-1:0] q,
	output wire [W-1:0] r
);
	/* synthesis syn_ramstyle = "registers", syn_srl_style = "registers" */
	reg [W+1:0] rem;	/* W+2 bits signed partial remainder */
	reg [W-1:0] quo;	/* the dividend's bits not yet used, then the quotient */
	reg [W-1:0] div;
	reg [CW-1:0] n;

	/*
	 * One non-restoring step:
	 * If previous remainder >= 0 (rem[W+1] == 0), subtract divisor (sub = 1).
	 * If previous remainder < 0 (rem[W+1] == 1), add divisor (sub = 0).
	 * Output feeds directly into flip-flop without restoring MUX on critical path.
	 */
	wire [W+1:0] trial = {rem[W:0], quo[W-1]};
	wire [W+1:0] next_rem;

`ifdef SYNTH_ASIC
	wire [W+1:0] rem_sub, rem_add;
	wire sub_bo_unused, add_co_unused;
	localparam integer SP_LO = (W + 2 > 18) ? 18 : (W + 2);
	localparam integer SP_HI = (W + 2 > 18) ? (W + 2 - 18) : 0;
	if (SP_HI > 0) begin : g_split_step
		wire sub_b0, add_c0, sub_b1, add_c1, sub_bh_unused, add_ch_unused;
		wire [SP_HI-1:0] sub_h0, sub_h1, add_h0, add_h1;
		am_sub #(.W(SP_LO)) u_step_sub_lo (.a(trial[SP_LO-1:0]), .b(div[SP_LO-1:0]), .bi(1'b0), .d(rem_sub[SP_LO-1:0]), .bo(sub_b0));
		am_sub #(.W(SP_HI)) u_step_sub_h0 (.a(trial[W+1:SP_LO]), .b({2'b00, div[W-1:SP_LO]}), .bi(1'b0), .d(sub_h0), .bo(sub_b1));
		am_sub #(.W(SP_HI)) u_step_sub_h1 (.a(trial[W+1:SP_LO]), .b({2'b00, div[W-1:SP_LO]}), .bi(1'b1), .d(sub_h1), .bo(sub_bh_unused));
		assign rem_sub[W+1:SP_LO] = sub_b0 ? sub_h1 : sub_h0;
		assign sub_bo_unused = sub_b1 ^ sub_bh_unused;

		am_add #(.W(SP_LO)) u_step_add_lo (.a(trial[SP_LO-1:0]), .b(div[SP_LO-1:0]), .ci(1'b0), .s(rem_add[SP_LO-1:0]), .co(add_c0));
		am_add #(.W(SP_HI)) u_step_add_h0 (.a(trial[W+1:SP_LO]), .b({2'b00, div[W-1:SP_LO]}), .ci(1'b0), .s(add_h0), .co(add_c1));
		am_add #(.W(SP_HI)) u_step_add_h1 (.a(trial[W+1:SP_LO]), .b({2'b00, div[W-1:SP_LO]}), .ci(1'b1), .s(add_h1), .co(add_ch_unused));
		assign rem_add[W+1:SP_LO] = add_c0 ? add_h1 : add_h0;
		assign add_co_unused = add_c1 ^ add_ch_unused;
	end else begin : g_full_step
		am_sub #(.W(W + 2)) u_step_sub (.a(trial), .b({2'b00, div}), .bi(1'b0), .d(rem_sub), .bo(sub_bo_unused));
		am_add #(.W(W + 2)) u_step_add (.a(trial), .b({2'b00, div}), .ci(1'b0), .s(rem_add), .co(add_co_unused));
	end
	assign next_rem = rem[W+1] ? rem_add : rem_sub;
	wire co_unused = sub_bo_unused ^ add_co_unused;
`else
	wire co_unused;
	am_addsub #(.W(W + 2)) step (
		.a(trial),
		.b({2'b00, div}),
		.sub(!rem[W+1]),
		.s(next_rem),
		.co(co_unused)
	);
`endif

	/* Step counter decrement */
	wire [CW-1:0] next_n;
	wire n_bo_unused;
	am_sub #(.W(CW)) u_n_dec (
		.a(n),
		.b({{(CW-1){1'b0}}, 1'b1}),
		.bi(1'b0),
		.d(next_n),
		.bo(n_bo_unused)
	);

	/* Final remainder correction if negative (rem[W+1] == 1) */
	wire [W-1:0] rem_corr;
	wire corr_co_unused;
	am_add #(.W(W)) u_rem_corr (
		.a(rem[W-1:0]),
		.b(div),
		.ci(1'b0),
		.s(rem_corr),
		.co(corr_co_unused)
	);

`ifdef SYNTH_ASIC
	localparam integer DIV_SLW = 6;
	localparam integer REM_NSL = (W + 2 + DIV_SLW - 1) / DIV_SLW;
	localparam integer QUO_NSL = (W + DIV_SLW - 1) / DIV_SLW;
	localparam integer W_NSL   = (W + DIV_SLW - 1) / DIV_SLW;

	(* keep = "true", dont_touch = "true" *) reg [REM_NSL-1:0] rem_sign_sl, busy_rem_sl, n_is_one_rem;
	(* keep = "true", dont_touch = "true" *) reg [QUO_NSL-1:0] busy_quo_sl, n_is_one_quo;
	(* keep = "true", dont_touch = "true" *) reg [W_NSL-1:0]   busy_div_sl, rem_sign_r_sl, n_is_one_div;
	(* keep = "true", dont_touch = "true" *) reg               rem_sign_q, n_is_one_ctl;

	wire n_is_one = n_is_one_ctl;
	wire n_is_two = (n == {{(CW-2){1'b0}}, 2'b10});
	wire next_n_is_one = (start && !busy) ? (W == 1) : (busy && n_is_two);
	wire next_rem_sign_q = rem_sign_q ? rem_add[W+1] : rem_sub[W+1];

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			busy         <= 1'b0;
			done         <= 1'b0;
			n            <= {CW{1'b0}};
			rem_sign_q   <= 1'b0;
			n_is_one_ctl <= 1'b0;
		end else begin
			done <= 1'b0;
			if (start && !busy) begin
				n            <= W[CW-1:0];
				busy         <= 1'b1;
				rem_sign_q   <= 1'b0;
				n_is_one_ctl <= (W == 1);
			end else if (busy) begin
				n            <= next_n;
				rem_sign_q   <= next_rem_sign_q;
				n_is_one_ctl <= next_n_is_one;
				if (n_is_one) begin
					busy <= 1'b0;
					done <= 1'b1;
				end
			end
		end
	end

	genvar gr, gq, gd, gw;
	generate
		for (gr = 0; gr < REM_NSL; gr = gr + 1) begin : g_rem_sl
			localparam integer LO = gr * DIV_SLW;
			localparam integer HI = ((gr + 1) * DIV_SLW > (W + 2)) ? (W + 1) : ((gr + 1) * DIV_SLW - 1);
			localparam integer SW = HI - LO + 1;
			wire [SW-1:0] nxt_rem_sl = rem_sign_sl[gr] ? rem_add[LO +: SW] : rem_sub[LO +: SW];
			wire next_sign_sl = rem_sign_sl[gr] ? rem_add[W+1] : rem_sub[W+1];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					busy_rem_sl[gr]  <= 1'b0;
					rem_sign_sl[gr]  <= 1'b0;
					n_is_one_rem[gr] <= 1'b0;
					rem[LO +: SW]    <= {SW{1'b0}};
				end else if (start && !busy_rem_sl[gr]) begin
					busy_rem_sl[gr]  <= 1'b1;
					rem_sign_sl[gr]  <= 1'b0;
					n_is_one_rem[gr] <= (W == 1);
					rem[LO +: SW]    <= {SW{1'b0}};
				end else if (busy_rem_sl[gr]) begin
					rem[LO +: SW]    <= nxt_rem_sl;
					rem_sign_sl[gr]  <= next_sign_sl;
					n_is_one_rem[gr] <= next_n_is_one;
					if (n_is_one_rem[gr])
						busy_rem_sl[gr] <= 1'b0;
				end
			end
		end

		wire [W-1:0] quo_shifted = {quo[W-2:0], !next_rem_sign_q};
		for (gq = 0; gq < QUO_NSL; gq = gq + 1) begin : g_quo_sl
			localparam integer LO = gq * DIV_SLW;
			localparam integer HI = ((gq + 1) * DIV_SLW > W) ? (W - 1) : ((gq + 1) * DIV_SLW - 1);
			localparam integer SW = HI - LO + 1;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					busy_quo_sl[gq]  <= 1'b0;
					n_is_one_quo[gq] <= 1'b0;
					quo[LO +: SW]    <= {SW{1'b0}};
				end else if (start && !busy_quo_sl[gq]) begin
					busy_quo_sl[gq]  <= 1'b1;
					n_is_one_quo[gq] <= (W == 1);
					quo[LO +: SW]    <= a[LO +: SW];
				end else if (busy_quo_sl[gq]) begin
					quo[LO +: SW]    <= quo_shifted[LO +: SW];
					n_is_one_quo[gq] <= next_n_is_one;
					if (n_is_one_quo[gq])
						busy_quo_sl[gq] <= 1'b0;
				end
			end
		end

		for (gd = 0; gd < W_NSL; gd = gd + 1) begin : g_div_sl
			localparam integer LO = gd * DIV_SLW;
			localparam integer HI = ((gd + 1) * DIV_SLW > W) ? (W - 1) : ((gd + 1) * DIV_SLW - 1);
			localparam integer SW = HI - LO + 1;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n) begin
					busy_div_sl[gd]  <= 1'b0;
					n_is_one_div[gd] <= 1'b0;
					div[LO +: SW]    <= {SW{1'b0}};
				end else if (start && !busy_div_sl[gd]) begin
					busy_div_sl[gd]  <= 1'b1;
					n_is_one_div[gd] <= (W == 1);
					div[LO +: SW]    <= b[LO +: SW];
				end else if (busy_div_sl[gd]) begin
					n_is_one_div[gd] <= next_n_is_one;
					if (n_is_one_div[gd])
						busy_div_sl[gd] <= 1'b0;
				end
			end
		end

		for (gw = 0; gw < W_NSL; gw = gw + 1) begin : g_r_sl
			localparam integer LO = gw * DIV_SLW;
			localparam integer HI = ((gw + 1) * DIV_SLW > W) ? (W - 1) : ((gw + 1) * DIV_SLW - 1);
			localparam integer SW = HI - LO + 1;
			wire next_sign_r = rem_sign_r_sl[gw] ? rem_add[W+1] : rem_sub[W+1];
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					rem_sign_r_sl[gw] <= 1'b0;
				else if (start && !busy_div_sl[gw])
					rem_sign_r_sl[gw] <= 1'b0;
				else if (busy_div_sl[gw])
					rem_sign_r_sl[gw] <= next_sign_r;
			end
			assign r[LO +: SW] = rem_sign_r_sl[gw] ? rem_corr[LO +: SW] : rem[LO +: SW];
		end
	endgenerate

	assign q = quo;
`else
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			busy <= 1'b0;
			done <= 1'b0;
			n    <= {CW{1'b0}};
			rem  <= {(W+2){1'b0}};
			quo  <= {W{1'b0}};
			div  <= {W{1'b0}};
		end else begin
			done <= 1'b0;
			if (start && !busy) begin
				rem  <= {(W+2){1'b0}};
				quo  <= a;
				div  <= b;
				n    <= W[CW-1:0];
				busy <= 1'b1;
			end else if (busy) begin
				rem <= next_rem;
				quo <= {quo[W-2:0], !next_rem[W+1]};
				n   <= next_n;
				if (n == {{(CW-1){1'b0}}, 1'b1}) begin
					busy <= 1'b0;
					done <= 1'b1;
				end
			end
		end
	end

	assign q = quo;
	assign r = rem[W+1] ? rem_corr : rem[W-1:0];
`endif

	wire unused_ok = &{1'b0, co_unused, n_bo_unused, corr_co_unused};
endmodule

`default_nettype wire
