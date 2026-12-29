/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_ghci10_tb: verifies helper-lane behavior of plain loads (lw, ld.64)
 * and plain texf when GHCI_MINOR == 0 (CAP_LOAD_EXEC == 0) versus
 * GHCI_MINOR == 1 (CAP_LOAD_EXEC == 1) on a full atg_su.
 *
 * A fragment warp runs a 2x2 quad (EXEC = 4'b1111, coverage = 4'b0101, so
 * lanes 0 and 2 are live and lanes 1 and 3 are helper lanes):
 *   1. Saves per-lane values to scratch via sw.x, restores via plain lw,
 *      computes a quad horizontal derivative (qdx), and restores 64-bit
 *      pairs via plain ld.64.
 *   2. Fetches texels via plain texf and saves channel R via sw.x.
 *
 * With GHCI_MINOR == 0, helper lanes must receive the saved memory values,
 * valid qdx derivatives, and fetched texels (tx_mask == 4'b1111).
 * With GHCI_MINOR == 1, helper lanes must receive 0 on plain lw, ld.64,
 * and plain texf (tx_mask == 4'b0101).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_ghci10_run #(
	parameter GHCI_MINOR = 0
) (
	input wire clk,
	input wire go,
	output reg done,
	output reg [31:0] errs
);
	localparam NPHYS = 4;
	localparam NWARPS = 2;
	localparam WARP_W = 1;
	localparam GRP_W = 3;
	localparam NREGS = 32;
	localparam [31:0] CODE = 32'h0000_1000;
	localparam [31:0] DATA = 32'h0000_8000;

	/* Encoded GSI1 instructions. */
	localparam [63:0] INSN_SWX_R1   = 64'h0002000000102023; /* sw.x r1, 0(r0) */
	localparam [63:0] INSN_SWX_R11  = 64'h0002000000b02223; /* sw.x r11, 4(r0) */
	localparam [63:0] INSN_LW_R2    = 64'h0000000000002103; /* lw r2, 0(r0) */
	localparam [63:0] INSN_SWX_R2   = 64'h0002000004202023; /* sw.x r2, 64(r0) */
	localparam [63:0] INSN_QDX_R3   = 64'h00000000000161ab; /* qdx r3, r2 */
	localparam [63:0] INSN_SW_R3    = 64'h0000000006302023; /* sw r3, 96(r0) */
	localparam [63:0] INSN_TEXF_R8  = 64'h000000300002242b; /* texf r8, r4, zero, 0 */
	localparam [63:0] INSN_SWX_R8   = 64'h0002000008802023; /* sw.x r8, 128(r0) */
	localparam [63:0] INSN_LD64_R12 = 64'h0000000000003603; /* ld.64 r12, 0(r0) */
	localparam [63:0] INSN_SWX_R12  = 64'h000200000cc02023; /* sw.x r12, 192(r0) */
	localparam [63:0] INSN_SWX_R13  = 64'h000200000cd02223; /* sw.x r13, 196(r0) */
	localparam [63:0] INSN_END      = 64'h000000000000700b; /* end */

	reg rst_n = 1'b0;
	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg fl_req = 1'b0, fl_we = 1'b0, fl_go = 1'b0;
	reg [5:0] fl_reg = 6'd0;
	reg [4:0] fl_lane = 5'd0;
	reg [31:0] fl_data = 32'd0, fl_mask = 32'd0;
	reg [95:0] fl_info = 96'd0;
	wire fl_gnt;
	wire [WARP_W-1:0] fl_slot;

	wire tx_valid, tx_last, tr_ready;
	wire [3:0] tx_mask;
	wire [15:0] tx_tag;
	reg tr_valid = 1'b0;
	reg [15:0] tr_tag = 16'd0;
	reg [511:0] tr_data = 512'd0;
	reg tr_last = 1'b0;

	wire busy, fault;
	wire [7:0] fault_kind;
	wire [63:0] fault_addr;

	wire i_req_valid, i_req_ready, i_req_write, i_rsp_valid, i_rsp_write, i_rsp_error;
	wire [26:0] i_req_line;
	wire [31:0] i_req_be;
	wire [255:0] i_req_wdata, i_rsp_rdata;
	wire [7:0] i_req_tag, i_rsp_tag;

	wire d_req_valid, d_req_ready, d_req_write, d_rsp_valid, d_rsp_write, d_rsp_error;
	wire [26:0] d_req_line;
	wire [31:0] d_req_be;
	wire [255:0] d_req_wdata, d_rsp_rdata;
	wire [7:0] d_req_tag, d_rsp_tag;

	atg_su #(
		.NPHYS(NPHYS), .NWARPS(NWARPS), .NREGS(NREGS), .GRP_W(GRP_W),
		.PACKED(0), .SUBGROUP(1), .HAS_SFU(0), .LDS_BYTES(1024),
		.VARY_WORDS(16), .GHCI_MINOR(GHCI_MINOR)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .d_rsp_nocache(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.scrub(1'b0), .scrub_busy(),
		.cs_kick(1'b0), .cs_mesh(1'b0), .lc_kick(1'b0), .inv(4'd0),
		.vl_req(1'b0), .vl_gnt(), .vl_slot(), .vl_ptbase(), .vl_avail(),
		.vl_we(1'b0), .vl_reg(6'd0), .vl_lane(5'd0), .vl_data(32'd0), .vl_go(1'b0),
		.vl_mask(32'd0), .vl_go_ptbase(8'd0),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(fl_slot), .fl_avail(),
		.fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane), .fl_data(fl_data),
		.fl_pw_we(1'b0), .fl_pw_addr(12'd0), .fl_pw_data(32'd0),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.pt_rd(1'b0), .pt_idx(8'd0), .pt_word(7'd0), .pt_rdata(),
		.pt_free(1'b0), .pt_free_idx(8'd0), .pt_done(),
		.pt_exp_valid(), .pt_exp_ready(1'b1), .pt_exp_end(), .pt_exp_blk(),
		.pt_exp_grp(), .pt_exp_word(), .pt_exp_mask(), .pt_exp_data(),
		.tx_valid(tx_valid), .tx_ready(1'b1), .tx_op(), .tx_slot(),
		.tx_samp_slot(), .tx_vs(), .tx_cs(), .tx_mask(tx_mask),
		.tx_coord(), .tx_off(), .tx_tag(tx_tag), .tx_last(tx_last),
		.tr_valid(tr_valid), .tr_ready(tr_ready), .tr_tag(tr_tag), .tr_data(tr_data),
		.tr_last(tr_last),
		.ex_valid(), .ex_ready(1'b1), .ex_seq(), .ex_xy(), .ex_mask(), .ex_color(),
		.ex_color1(), .ex_has_src1(), .ex_depth(), .ex_last(), .ex_next(16'd0), .ex_aux(),
		.mesh_valid(), .mesh_ready(1'b1), .mesh_tri(), .mesh_last(), .mesh_id(),
		.d_req_valid(d_req_valid), .d_req_ready(d_req_ready), .d_req_write(d_req_write),
		.d_req_line(d_req_line), .d_req_be(d_req_be), .d_req_wdata(d_req_wdata),
		.d_req_tag(d_req_tag), .d_rsp_valid(d_rsp_valid), .d_rsp_write(d_rsp_write),
		.d_rsp_tag(d_rsp_tag), .d_rsp_rdata(d_rsp_rdata), .d_rsp_error(d_rsp_error),
		.i_req_valid(i_req_valid), .i_req_ready(i_req_ready), .i_req_write(i_req_write),
		.i_req_line(i_req_line), .i_req_be(i_req_be), .i_req_wdata(i_req_wdata),
		.i_req_tag(i_req_tag), .i_rsp_valid(i_rsp_valid), .i_rsp_write(i_rsp_write),
		.i_rsp_tag(i_rsp_tag), .i_rsp_rdata(i_rsp_rdata), .i_rsp_error(i_rsp_error),
		.at_valid(), .at_stage(), .at_ready(1'b1), .at_op(),
		.at_addr(), .at_a(), .at_b(), .at_rsp_valid(1'b0),
		.at_old(32'd0), .at_error(1'b0),
		.busy(busy), .fault(fault), .fault_kind(fault_kind), .fault_addr(fault_addr),
		.fault_stage(), .fault_wr(), .fsm()
	);

	amb_mem #(.MEM_WORDS(16384), .SEED(11)) dmem (
		.clk(clk), .rst_n(rst_n), .req_valid(d_req_valid), .req_ready(d_req_ready),
		.req_write(d_req_write), .req_line(d_req_line), .req_be(d_req_be),
		.req_wdata(d_req_wdata), .req_tag(d_req_tag), .rsp_valid(d_rsp_valid),
		.rsp_write(d_rsp_write), .rsp_tag(d_rsp_tag), .rsp_rdata(d_rsp_rdata),
		.rsp_error(d_rsp_error)
	);

	amb_mem #(.MEM_WORDS(16384), .SEED(13)) imem (
		.clk(clk), .rst_n(rst_n), .req_valid(i_req_valid), .req_ready(i_req_ready),
		.req_write(i_req_write), .req_line(i_req_line), .req_be(i_req_be),
		.req_wdata(i_req_wdata), .req_tag(i_req_tag), .rsp_valid(i_rsp_valid),
		.rsp_write(i_rsp_write), .rsp_tag(i_rsp_tag), .rsp_rdata(i_rsp_rdata),
		.rsp_error(i_rsp_error)
	);

	/* TU responder: returns distinct values for requested lanes only. */
	integer ntex, tql, tqc;
	reg [3:0] cap_tx_mask;
	reg fault_seen;
	reg [511:0] tr_ans;

	always @(posedge clk) begin
		if (!rst_n) begin
			tr_valid <= 1'b0;
			tr_tag <= 16'd0;
			tr_data <= 512'd0;
			tr_last <= 1'b0;
			ntex <= 0;
			cap_tx_mask <= 4'd0;
			fault_seen <= 1'b0;
		end else begin
			if (fault)
				fault_seen <= 1'b1;
			if (tx_valid) begin
				ntex <= ntex + 1;
				cap_tx_mask <= tx_mask;
				tr_ans = 512'd0;
				for (tql = 0; tql < 4; tql = tql + 1)
					for (tqc = 0; tqc < 4; tqc = tqc + 1)
						if (tx_mask[tql])
							tr_ans[tql * 128 + tqc * 32 +: 32] =
								32'h5A00_0000 | (tqc << 16) | tql;
				tr_valid <= 1'b1;
				tr_tag <= tx_tag;
				tr_last <= tx_last;
				tr_data <= tr_ans;
			end else if (tr_valid && tr_ready) begin
				tr_valid <= 1'b0;
			end
		end
	end

	task write_state;
		input [8:0] idx;
		input [31:0] v;
		begin
			@(negedge clk);
			st_we = 1'b1;
			st_idx = idx;
			st_wdata = v;
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	task poke_insn;
		input integer idx;
		input [63:0] w;
		begin
			imem.poke(CODE + idx * 8, w[31:0]);
			imem.poke(CODE + idx * 8 + 4, w[63:32]);
		end
	endtask

	task write_fs_reg;
		input [5:0] r;
		input [4:0] ln;
		input [31:0] val;
		begin
			@(negedge clk);
			fl_we = 1'b1;
			fl_reg = r;
			fl_lane = ln;
			fl_data = val;
			@(posedge clk);
			@(negedge clk);
			fl_we = 1'b0;
		end
	endtask

	integer i, ln, t;
	reg [31:0] init_r1 [0:3];
	reg [31:0] init_r11 [0:3];
	reg [31:0] got, want;
	reg [3:0] want_tx_mask;

	initial begin
		done = 1'b0;
		errs = 32'd0;
		init_r1[0] = 32'h3F80_0000; /* 1.0f (live) */
		init_r1[1] = 32'h4040_0000; /* 3.0f (helper) */
		init_r1[2] = 32'h4000_0000; /* 2.0f (live) */
		init_r1[3] = 32'h40C0_0000; /* 6.0f (helper) */
		init_r11[0] = 32'h1111_0000;
		init_r11[1] = 32'h2222_0001;
		init_r11[2] = 32'h3333_0002;
		init_r11[3] = 32'h4444_0003;

		wait (go);
		rst_n = 1'b0;
		for (i = 0; i < 64; i = i + 1)
			poke_insn(i, INSN_END);
		for (i = 0; i < 128; i = i + 1)
			dmem.poke(DATA + i * 4, 32'hA5A5A5A5);

		poke_insn(0,  INSN_SWX_R1);
		poke_insn(1,  INSN_SWX_R11);
		poke_insn(2,  INSN_LW_R2);
		poke_insn(3,  INSN_SWX_R2);
		poke_insn(4,  INSN_QDX_R3);
		poke_insn(5,  INSN_SW_R3);
		poke_insn(6,  INSN_TEXF_R8);
		poke_insn(7,  INSN_SWX_R8);
		poke_insn(8,  INSN_LD64_R12);
		poke_insn(9,  INSN_SWX_R12);
		poke_insn(10, INSN_SWX_R13);
		poke_insn(11, INSN_END);

		repeat (4) @(negedge clk);
		rst_n = 1'b1;
		repeat (4) @(negedge clk);
		write_state(9'h192, CODE);
		write_state(9'h191, (NREGS << 8) | NREGS);
		write_state(9'h196, 32'd0);
		write_state(9'h198, 32'd0);
		repeat (4) @(negedge clk);

		@(negedge clk);
		fl_req = 1'b1;
		while (!fl_gnt) @(negedge clk);
		@(posedge clk);
		@(negedge clk);
		fl_req = 1'b0;

		/* 8-byte aligned per-lane addresses so both lw and ld.64 are aligned. */
		for (ln = 0; ln < 4; ln = ln + 1) begin
			write_fs_reg(6'd0,  ln[4:0], DATA + ln * 8);
			write_fs_reg(6'd1,  ln[4:0], init_r1[ln]);
			write_fs_reg(6'd4,  ln[4:0], ln);
			write_fs_reg(6'd5,  ln[4:0], 32'd1);
			write_fs_reg(6'd11, ln[4:0], init_r11[ln]);
		end

		@(negedge clk);
		fl_mask = 32'h0000_000F;
		fl_info = {47'd0, 1'b1, 16'd0, 32'h0000_0005}; /* lanes 0,2 live; lanes 1,3 helper */
		fl_go = 1'b1;
		@(posedge clk);
		@(negedge clk);
		fl_go = 1'b0;

		t = 0;
		while ((busy || t < 20) && t < 4000) begin
			@(negedge clk);
			t = t + 1;
		end

		if (busy || fault_seen) begin
			$display("FAIL atg_su_ghci10(minor=%0d): busy=%b fault=%b kind=%0d addr=%h",
				GHCI_MINOR, busy, fault_seen, fault_kind, fault_addr);
			errs = errs + 1;
		end else begin
			/* Check plain lw results for all 4 lanes. */
			for (ln = 0; ln < 4; ln = ln + 1) begin
				got = dmem.peek(DATA + 64 + ln * 8);
				want = (GHCI_MINOR == 0 || ln == 0 || ln == 2) ? init_r1[ln] : 32'd0;
				if (got !== want) begin
					$display("FAIL atg_su_ghci10(minor=%0d) lw lane %0d: got %h want %h",
						GHCI_MINOR, ln, got, want);
					errs = errs + 1;
				end
			end

			/* Check qdx horizontal derivatives on live lanes 0 and 2. */
			got = dmem.peek(DATA + 96 + 0 * 8);
			want = (GHCI_MINOR == 0) ? 32'h4000_0000 : 32'hBF80_0000; /* 2.0f vs -1.0f */
			if (got !== want) begin
				$display("FAIL atg_su_ghci10(minor=%0d) qdx lane 0: got %h want %h",
					GHCI_MINOR, got, want);
				errs = errs + 1;
			end
			got = dmem.peek(DATA + 96 + 2 * 8);
			want = (GHCI_MINOR == 0) ? 32'h4080_0000 : 32'hC000_0000; /* 4.0f vs -2.0f */
			if (got !== want) begin
				$display("FAIL atg_su_ghci10(minor=%0d) qdx lane 2: got %h want %h",
					GHCI_MINOR, got, want);
				errs = errs + 1;
			end

			/* Check plain texf mask and fetched channel R for all 4 lanes. */
			want_tx_mask = (GHCI_MINOR == 0) ? 4'hF : 4'h5;
			if (ntex !== 1 || cap_tx_mask !== want_tx_mask) begin
				$display("FAIL atg_su_ghci10(minor=%0d) texf req: ntex=%0d mask=%h want 1/%h",
					GHCI_MINOR, ntex, cap_tx_mask, want_tx_mask);
				errs = errs + 1;
			end
			for (ln = 0; ln < 4; ln = ln + 1) begin
				got = dmem.peek(DATA + 128 + ln * 8);
				want = (GHCI_MINOR == 0 || ln == 0 || ln == 2) ? (32'h5A00_0000 | ln) : 32'd0;
				if (got !== want) begin
					$display("FAIL atg_su_ghci10(minor=%0d) texf lane %0d: got %h want %h",
						GHCI_MINOR, ln, got, want);
					errs = errs + 1;
				end
			end

			/* Check plain ld.64 results for all 4 lanes. */
			for (ln = 0; ln < 4; ln = ln + 1) begin
				got = dmem.peek(DATA + 192 + ln * 8);
				want = (GHCI_MINOR == 0 || ln == 0 || ln == 2) ? init_r1[ln] : 32'd0;
				if (got !== want) begin
					$display("FAIL atg_su_ghci10(minor=%0d) ld64.lo lane %0d: got %h want %h",
						GHCI_MINOR, ln, got, want);
					errs = errs + 1;
				end
				got = dmem.peek(DATA + 196 + ln * 8);
				want = (GHCI_MINOR == 0 || ln == 0 || ln == 2) ? init_r11[ln] : 32'd0;
				if (got !== want) begin
					$display("FAIL atg_su_ghci10(minor=%0d) ld64.hi lane %0d: got %h want %h",
						GHCI_MINOR, ln, got, want);
					errs = errs + 1;
				end
			end
		end

		done = 1'b1;
	end
endmodule

module atg_su_ghci10_tb;
	reg clk = 1'b0;
	always #5 clk = ~clk;

	reg go_v10 = 1'b0, go_v11 = 1'b0;
	wire done_v10, done_v11;
	wire [31:0] err_v10, err_v11;

	atg_su_ghci10_run #(.GHCI_MINOR(0)) u_v10 (
		.clk(clk), .go(go_v10), .done(done_v10), .errs(err_v10)
	);
	atg_su_ghci10_run #(.GHCI_MINOR(1)) u_v11 (
		.clk(clk), .go(go_v11), .done(done_v11), .errs(err_v11)
	);

	initial begin
		go_v10 = 1'b1;
		wait (done_v10);
		go_v11 = 1'b1;
		wait (done_v11);
		if (err_v10 == 0 && err_v11 == 0)
			$display("PASS atg_su_ghci10");
		else
			$display("FAIL atg_su_ghci10: minor0=%0d minor1=%0d", err_v10, err_v11);
		$finish;
	end

	initial begin
		#20000000;
		$display("FAIL atg_su_ghci10: global timeout");
		$finish;
	end
endmodule

`default_nettype wire
