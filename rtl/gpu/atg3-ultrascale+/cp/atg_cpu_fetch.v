/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_fetch: Instruction fetch (F1/F2) and 4-entry instruction queue for
 * the CP's RV32IM processor.
 *
 * F1 drives i_addr and i_en to a 2-cycle synchronous IMEM (BRAM array and
 * output register).  i_en depends only on fetch_en and the queue and in-flight
 * occupancy registers, never on d_ready.  D receives the instruction and PC
 * from the queue head when non-empty, or directly from i_rdata when empty.
 * redir_valid discards in-flight reads and queued entries and starts fetching
 * from redir_pc.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_fetch #(
	parameter [31:0] RESET_PC = 32'd0
) (
	input  wire        clk,
	input  wire        rst_n,
	/* Fetch enable (from a register such as !faulted or run) */
	input  wire        fetch_en,
	/* Redirect (from any pipeline stage) */
	input  wire        redir_valid,
	input  wire [31:0] redir_pc,
	/* IMEM port A (2-cycle synchronous read with output register) */
	output wire        i_en,
	output wire [31:0] i_addr,
	input  wire [31:0] i_rdata,
	/* Decode stage interface */
	output wire        d_valid,
	input  wire        d_ready,
	output wire [31:0] d_inst,
	output wire [31:0] d_pc
);
	reg [31:0] pc_f;
	(* equivalent_register_removal = "no", max_fanout = 8 *) reg [29:0] pc_io;
	reg        f2_v;
	reg        r_v;
	reg [2:0]  cnt;
	reg        q_vld;

	reg [31:0] f2_pc;
	reg [31:0] r_pc;
	reg [31:0] q_inst0, q_inst1, q_inst2, q_inst3;
	reg [31:0] q_pc0,   q_pc1,   q_pc2,   q_pc3;

	wire [29:0] pc_f_4_hi;
	wire        pc_f_co;
	am_add #(.W(30)) u_pc_add (
		.a(pc_f[31:2]), .b(30'd0), .ci(1'b1), .s(pc_f_4_hi), .co(pc_f_co)
	);
	wire [31:0] pc_f_4 = {pc_f_4_hi, pc_f[1:0]};

	/* Issue a read when cnt + f2_v + r_v <= 3 (all in-flight reads fit in the 4-entry queue). */
	wire can_fetch = !cnt[2] &&
		!(cnt[1] && ((cnt[0] && (f2_v || r_v)) || (f2_v && r_v)));
	(* max_fanout = 8 *) wire i_en_w = fetch_en && can_fetch;
	assign i_en   = i_en_w;
	assign i_addr = {pc_io, 2'b00};

	/* Decode output: queue head when non-empty, else BRAM output register. */
	assign d_valid = q_vld || r_v;
	assign d_inst  = q_vld ? q_inst0 : i_rdata;
	assign d_pc    = q_vld ? q_pc0   : r_pc;

	wire popq = q_vld && d_ready;
	wire push = r_v && (q_vld || !d_ready);

	reg [2:0] cnt_after_pop;
	always @(*) begin
		if (popq) begin
			case (cnt)
			3'd4:    cnt_after_pop = 3'd3;
			3'd3:    cnt_after_pop = 3'd2;
			3'd2:    cnt_after_pop = 3'd1;
			default: cnt_after_pop = 3'd0;
			endcase
		end else begin
			cnt_after_pop = cnt;
		end
	end

	reg [2:0] cnt_next;
	always @(*) begin
		if (push) begin
			case (cnt_after_pop)
			3'd0:    cnt_next = 3'd1;
			3'd1:    cnt_next = 3'd2;
			3'd2:    cnt_next = 3'd3;
			default: cnt_next = 3'd4;
			endcase
		end else begin
			cnt_next = cnt_after_pop;
		end
	end

	wire q0_push = push && (cnt_after_pop == 3'd0);
	wire q1_push = push && (cnt_after_pop == 3'd1);
	wire q2_push = push && (cnt_after_pop == 3'd2);
	wire q3_push = push && (cnt_after_pop == 3'd3);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			pc_f  <= RESET_PC;
			pc_io <= RESET_PC[31:2];
			f2_v  <= 1'b0;
			r_v   <= 1'b0;
			cnt   <= 3'd0;
			q_vld <= 1'b0;
		end else if (redir_valid) begin
			pc_f  <= redir_pc;
			pc_io <= redir_pc[31:2];
			f2_v  <= 1'b0;
			r_v   <= 1'b0;
			cnt   <= 3'd0;
			q_vld <= 1'b0;
		end else begin
			if (i_en_w) begin
				pc_f  <= pc_f_4;
				pc_io <= pc_f_4_hi;
			end
			f2_v  <= i_en_w;
			r_v   <= f2_v;
			cnt   <= cnt_next;
			q_vld <= (cnt_next != 3'd0);
		end
	end

	always @(posedge clk) begin
		if (i_en_w)
			f2_pc <= pc_f;
		if (f2_v)
			r_pc <= f2_pc;
		if (q0_push || popq) begin
			q_inst0 <= q0_push ? i_rdata : q_inst1;
			q_pc0   <= q0_push ? r_pc    : q_pc1;
		end
		if (q1_push || popq) begin
			q_inst1 <= q1_push ? i_rdata : q_inst2;
			q_pc1   <= q1_push ? r_pc    : q_pc2;
		end
		if (q2_push || popq) begin
			q_inst2 <= q2_push ? i_rdata : q_inst3;
			q_pc2   <= q2_push ? r_pc    : q_pc3;
		end
		if (q3_push) begin
			q_inst3 <= i_rdata;
			q_pc3   <= r_pc;
		end
	end

	wire unused_ok = &{1'b0, pc_f_co};
endmodule

`default_nettype wire
