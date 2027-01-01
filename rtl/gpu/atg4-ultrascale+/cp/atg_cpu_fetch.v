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
	output wire [31:0] d_pc,
	output wire        d_pc_out
);
	reg        redir_v_r;
	reg [31:0] redir_pc_r;
	(* extract_enable = "no" *) reg [31:0] pc_seq;
	reg        f2_v;
	reg        r_v;
	reg [2:0]  cnt;
	(* max_fanout = 16 *) reg        q_vld;
	(* extract_enable = "no", max_fanout = 4 *) reg [1:0]  rptr;
	(* extract_enable = "no" *) reg [1:0]  wptr;

	reg [31:0] f2_pc;
	reg [31:0] r_pc;
	reg [31:0] q_inst0, q_inst1, q_inst2, q_inst3;
	reg [31:0] q_pc0,   q_pc1,   q_pc2,   q_pc3;
	reg        f2_pc_out, r_pc_out;
	reg        q_pc0_out, q_pc1_out, q_pc2_out, q_pc3_out;

	wire [31:0] pc_f = redir_v_r ? redir_pc_r : pc_seq;

	wire [29:0] pc_f_4_hi;
	wire        pc_f_co;
	am_add #(.W(30)) u_pc_add (
		.a(pc_f[31:2]), .b(30'd0), .ci(1'b1), .s(pc_f_4_hi), .co(pc_f_co)
	);
	wire [31:0] pc_f_4 = {pc_f_4_hi, pc_f[1:0]};

	/* Issue a read when cnt + f2_v + r_v <= 3 (all in-flight reads fit in the 4-entry queue). */
	wire can_fetch = redir_v_r || (!cnt[2] &&
		!(cnt[1] && ((cnt[0] && (f2_v || r_v)) || (f2_v && r_v))));
	(* max_fanout = 8 *) wire i_en_w = fetch_en && can_fetch;
	assign i_en   = i_en_w;
	assign i_addr = {pc_f[31:2], 2'b00};

	/* Decode output: queue head when non-empty, else BRAM output register. */
	reg [31:0] q_head_inst;
	reg [31:0] q_head_pc;
	reg        q_head_pc_out;
	always @(*) begin
		case (rptr)
		2'd0: begin q_head_inst = q_inst0; q_head_pc = q_pc0; q_head_pc_out = q_pc0_out; end
		2'd1: begin q_head_inst = q_inst1; q_head_pc = q_pc1; q_head_pc_out = q_pc1_out; end
		2'd2: begin q_head_inst = q_inst2; q_head_pc = q_pc2; q_head_pc_out = q_pc2_out; end
		default: begin q_head_inst = q_inst3; q_head_pc = q_pc3; q_head_pc_out = q_pc3_out; end
		endcase
	end

	assign d_valid  = (q_vld || r_v) && !redir_v_r;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *) wire [31:0] d_inst_ku = q_vld ? q_head_inst : i_rdata;
	assign d_inst   = d_inst_ku;
`else
	assign d_inst   = q_vld ? q_head_inst : i_rdata;
`endif
	assign d_pc     = q_vld ? q_head_pc   : r_pc;
	assign d_pc_out = q_vld ? q_head_pc_out : r_pc_out;

	wire popq = q_vld && !redir_v_r && d_ready;
`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 8 *)
`endif
	wire push = r_v && !redir_v_r && (q_vld || !d_ready);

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

	wire [1:0] rptr_inc = {rptr[1] ^ rptr[0], ~rptr[0]};
	wire [1:0] wptr_inc = {wptr[1] ^ wptr[0], ~wptr[0]};

	/* Always write incoming IMEM words at wptr; pointers track active entries. */
	wire wr_q0 = r_v && (wptr == 2'd0);
	wire wr_q1 = r_v && (wptr == 2'd1);
	wire wr_q2 = r_v && (wptr == 2'd2);
	wire wr_q3 = r_v && (wptr == 2'd3);

	/* Next-state D muxes for pc_seq, rptr, and wptr. */
	wire [31:0] pc_seq_next = i_en_w ? pc_f_4 : pc_f;
	wire [1:0]  rptr_next   = redir_v_r ? 2'd0 : (popq ? rptr_inc : rptr);
	wire [1:0]  wptr_next   = redir_v_r ? 2'd0 : (push ? wptr_inc : wptr);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			redir_v_r  <= 1'b0;
			redir_pc_r <= 32'd0;
			pc_seq     <= RESET_PC;
			f2_v       <= 1'b0;
			r_v        <= 1'b0;
			cnt        <= 3'd0;
			q_vld      <= 1'b0;
			rptr       <= 2'd0;
			wptr       <= 2'd0;
		end else begin
			redir_v_r  <= redir_valid;
			redir_pc_r <= redir_pc;
			pc_seq     <= pc_seq_next;
			rptr       <= rptr_next;
			wptr       <= wptr_next;
			f2_v       <= i_en_w;
			if (redir_v_r) begin
				r_v   <= 1'b0;
				cnt   <= 3'd0;
				q_vld <= 1'b0;
			end else begin
				r_v   <= f2_v;
				cnt   <= cnt_next;
				q_vld <= (cnt_next != 3'd0);
			end
		end
	end

	always @(posedge clk) begin
		if (i_en_w) begin
			f2_pc     <= pc_f;
			f2_pc_out <= (pc_f[31:17] != 15'd0);
		end
		if (f2_v) begin
			r_pc     <= f2_pc;
			r_pc_out <= f2_pc_out;
		end
		if (wr_q0) begin
			q_inst0   <= i_rdata;
			q_pc0     <= r_pc;
			q_pc0_out <= r_pc_out;
		end
		if (wr_q1) begin
			q_inst1   <= i_rdata;
			q_pc1     <= r_pc;
			q_pc1_out <= r_pc_out;
		end
		if (wr_q2) begin
			q_inst2   <= i_rdata;
			q_pc2     <= r_pc;
			q_pc2_out <= r_pc_out;
		end
		if (wr_q3) begin
			q_inst3   <= i_rdata;
			q_pc3     <= r_pc;
			q_pc3_out <= r_pc_out;
		end
	end

	wire unused_ok = &{1'b0, pc_f_co};
endmodule

`default_nettype wire
