/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_tex_rmode_tb: verifies register-mode (.idx) texture instructions
 * combined with .3 and .c forms (three operand passes per lane group:
 * base coordinates, extra coordinates, and register indices), together with
 * two-pass controls (2D texl.idx and sd.64.a64), on a full atg_su.
 *
 * Scenes:
 *   0  texl.3.idx     (VS, 2 quads / 8 lanes)
 *   1  texl.c.idx     (VS, 2 quads / 8 lanes)
 *   2  texl.3.c.idx   (VS, 2 quads / 8 lanes)
 *   3  texb.3.idx     (FS, 2 quads / 8 lanes)
 *   4  texf.3.idx     (VS, 2 quads / 8 lanes)
 *   5  texl.idx       (VS, 2 quads / 8 lanes, 2D control)
 *   6  sd.64.a64      (VS, 2 lane groups / 8 lanes, extra-pass store control)
 *
 *   7-10  texl.idx with texture / sampler slots 15, 16, 0x1000 around the
 *       range limit of 16
 *
 * For each texture scene, checks completion without fault or timeout, exact
 * quad count sent to the TU, tx_op, tx_slot, tx_samp_slot, tx_slot_oob (a
 * slot of 16 or more, on the cycle of tx_valid), tx_mask, tx_last,
 * per-lane tx_coord words, returned texel values stored to memory, and warp
 * slot release (confirmed by launching a follow-up warp without reset).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_tex_rmode_tb;
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	localparam NPHYS = 4;
	localparam NWARPS = 4;
	localparam WARP_W = 2;
	localparam G = 32 / NPHYS;
	localparam GRP_W = 3;
	localparam NREGS = 32;
	localparam ADDR_W = 40;
	localparam LA_W = ADDR_W - 5;
	localparam [31:0] CODE = 32'h0000_1000;
	localparam [31:0] CODE2 = 32'h0000_1400;
	localparam [31:0] DATA = 32'h0000_8000;
	localparam MAXTEX = 16;

	/* Encoded GSI1 instructions. */
	localparam [63:0] INSN_TEXL_3_IDX   = 64'h002a01804040042b; /* texl.3.idx r8, r0, r4, r5, samp(r6) */
	localparam [63:0] INSN_TEXL_C_IDX   = 64'h002a01800240042b; /* texl.c.idx r8, r0, r4, r5, samp(r6) */
	localparam [63:0] INSN_TEXL_3_C_IDX = 64'h002a01804240042b; /* texl.3.c.idx r8, r0, r4, r5, samp(r6) */
	localparam [63:0] INSN_TEXB_3_IDX   = 64'h002a01804040142b; /* texb.3.idx r8, r0, r4, r5, samp(r6) */
	localparam [63:0] INSN_TEXF_3_IDX   = 64'h002a00004040242b; /* texf.3.idx r8, r0, r4, r5 */
	localparam [63:0] INSN_TEXL_IDX     = 64'h002a01800040042b; /* texl.idx r8, r0, r4, r5, samp(r6) */
	localparam [63:0] INSN_SD64_A64     = 64'h0004000000203023; /* sd.64.a64 r2, 0(r0) */
	localparam [63:0] INSN_SW_R8        = 64'h000000000083a023; /* sw r8, 0(r7) */
	localparam [63:0] INSN_SW_R9        = 64'h000000000293a023; /* sw r9, 32(r7) */
	localparam [63:0] INSN_SW_R10       = 64'h0000000004a3a023; /* sw r10, 64(r7) */
	localparam [63:0] INSN_SW_R11       = 64'h0000000006b3a023; /* sw r11, 96(r7) */
	localparam [63:0] INSN_END          = 64'h000000000000700b; /* end */

	reg clk = 1'b0;
	always #5 clk = ~clk;

	reg rst_n = 1'b0;
	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg vl_req = 1'b0, vl_we = 1'b0, vl_go = 1'b0;
	reg [5:0] vl_reg = 6'd0;
	reg [4:0] vl_lane = 5'd0;
	reg [31:0] vl_data = 32'd0, vl_mask = 32'd0;
	wire vl_gnt, vl_avail;
	wire [WARP_W-1:0] vl_slot;
	wire [7:0] vl_ptbase;

	reg fl_req = 1'b0, fl_we = 1'b0, fl_go = 1'b0;
	reg [5:0] fl_reg = 6'd0;
	reg [4:0] fl_lane = 5'd0;
	reg [31:0] fl_data = 32'd0, fl_mask = 32'd0;
	reg [95:0] fl_info = 96'd0;
	wire fl_gnt, fl_avail;
	wire [WARP_W-1:0] fl_slot;

	wire tx_valid, tx_vs, tx_cs, tx_last, tr_ready;
	wire [7:0] tx_op;
	wire [15:0] tx_slot, tx_samp_slot, tx_tag;
	wire [1:0] tx_slot_oob;
	wire [3:0] tx_mask;
	wire [639:0] tx_coord;
	wire [11:0] tx_off;
	reg tr_valid = 1'b0;
	reg [15:0] tr_tag = 16'd0;
	reg [511:0] tr_data = 512'd0;
	reg tr_last = 1'b0;

	wire busy, fault, fault_wr;
	wire [7:0] fault_kind;
	wire [63:0] fault_addr;
	wire [3:0] fault_stage;

	wire i_req_valid, i_req_ready, i_req_write, i_rsp_valid, i_rsp_write, i_rsp_error;
	wire [LA_W-1:0] i_req_line;
	wire [31:0] i_req_be;
	wire [255:0] i_req_wdata, i_rsp_rdata;
	wire [7:0] i_req_tag, i_rsp_tag;

	wire d_req_valid, d_req_ready, d_req_write, d_rsp_valid, d_rsp_write, d_rsp_error;
	wire [LA_W-1:0] d_req_line;
	wire [31:0] d_req_be;
	wire [255:0] d_req_wdata, d_rsp_rdata;
	wire [7:0] d_req_tag, d_rsp_tag;

	wire at_valid, at_ready, at_rsp_valid, at_error;
	wire [1:0] at_stage;
	wire [3:0] at_op;
	wire [ADDR_W-3:0] at_addr;
	wire [31:0] at_a, at_b, at_old;

	wire a_req_valid, a_req_ready, a_req_write, a_rsp_valid;
	wire [LA_W-1:0] a_req_line;
	wire [31:0] a_req_be;
	wire [255:0] a_req_wdata;
	wire [7:0] a_req_tag;

	wire [1:0] x_rsp_valid;
	wire x_rsp_write, x_rsp_error;
	wire [255:0] x_rsp_rdata;
	wire [7:0] x_rsp_tag;

	wire m_req_valid, m_req_ready, m_req_write, m_rsp_valid, m_rsp_write, m_rsp_error;
	wire [LA_W-1:0] m_req_line;
	wire [31:0] m_req_be;
	wire [255:0] m_req_wdata, m_rsp_rdata;
	wire [7:0] m_req_tag, m_rsp_tag;

	atg_su #(
		.NPHYS(NPHYS), .NWARPS(NWARPS), .NREGS(NREGS), .GRP_W(GRP_W),
		.PACKED(1), .SUBGROUP(1), .HAS_SFU(1), .LDS_BYTES(1024),
		.VARY_WORDS(16), .PT_ENTRIES(256), .ADDR_W(ADDR_W), .GHCI_MINOR(1)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .d_rsp_nocache(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.scrub(1'b0), .scrub_busy(),
		.cs_kick(1'b0), .cs_mesh(1'b0), .lc_kick(1'b0), .inv(4'd0),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_slot(vl_slot), .vl_ptbase(vl_ptbase), .vl_avail(vl_avail),
		.vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane), .vl_data(vl_data), .vl_go(vl_go),
		.vl_mask(vl_mask), .vl_go_ptbase(8'd0),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(fl_slot), .fl_avail(fl_avail),
		.fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane), .fl_data(fl_data),
		.fl_pw_we(1'b0), .fl_pw_addr(12'd0), .fl_pw_data(32'd0),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.pt_rd(1'b0), .pt_idx(8'd0), .pt_word(7'd0), .pt_rdata(),
		.pt_free(1'b0), .pt_free_idx(8'd0), .pt_done(),
		.pt_exp_valid(), .pt_exp_ready(1'b1), .pt_exp_end(), .pt_exp_blk(),
		.pt_exp_grp(), .pt_exp_word(), .pt_exp_mask(), .pt_exp_data(),
		.tx_valid(tx_valid), .tx_ready(1'b1), .tx_op(tx_op), .tx_slot(tx_slot),
		.tx_samp_slot(tx_samp_slot), .tx_slot_oob(tx_slot_oob), .tx_vs(tx_vs), .tx_cs(tx_cs),
		.tx_mask(tx_mask),
		.tx_coord(tx_coord), .tx_off(tx_off), .tx_tag(tx_tag), .tx_last(tx_last),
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
		.at_valid(at_valid), .at_stage(at_stage), .at_ready(at_ready), .at_op(at_op),
		.at_addr(at_addr), .at_a(at_a), .at_b(at_b), .at_rsp_valid(at_rsp_valid),
		.at_old(at_old), .at_error(at_error),
		.busy(busy), .fault(fault), .fault_kind(fault_kind), .fault_addr(fault_addr),
		.fault_stage(fault_stage), .fault_wr(fault_wr), .fsm()
	);

	atg_mc_atom #(.ADDR_W(ADDR_W), .NATOM(1), .AW(1)) atom (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .at_stage(at_stage),
		.at_valid(at_valid), .at_ready(at_ready), .at_op(at_op), .at_addr(at_addr),
		.at_a(at_a), .at_b(at_b), .at_rsp_valid(at_rsp_valid), .at_old(at_old),
		.at_error(at_error), .busy(),
		.req_valid(a_req_valid), .req_ready(a_req_ready), .req_write(a_req_write),
		.req_line(a_req_line), .req_be(a_req_be), .req_wdata(a_req_wdata),
		.req_tag(a_req_tag), .rsp_valid(a_rsp_valid), .rsp_write(x_rsp_write),
		.rsp_tag(x_rsp_tag), .rsp_rdata(x_rsp_rdata), .rsp_error(x_rsp_error)
	);

	am_amb_mux #(.ADDR_W(ADDR_W), .N(2), .ID_W(1)) dmux (
		.clk(clk), .rst_n(rst_n),
		.i_req_valid({a_req_valid, d_req_valid}), .i_req_ready({a_req_ready, d_req_ready}),
		.i_req_write({a_req_write, d_req_write}), .i_req_line({a_req_line, d_req_line}),
		.i_req_be({a_req_be, d_req_be}), .i_req_wdata({a_req_wdata, d_req_wdata}),
		.i_req_tag({a_req_tag, d_req_tag}), .i_rsp_valid(x_rsp_valid),
		.i_rsp_write(x_rsp_write), .i_rsp_tag(x_rsp_tag), .i_rsp_rdata(x_rsp_rdata),
		.i_rsp_error(x_rsp_error),
		.o_req_valid(m_req_valid), .o_req_ready(m_req_ready), .o_req_write(m_req_write),
		.o_req_line(m_req_line), .o_req_be(m_req_be), .o_req_wdata(m_req_wdata),
		.o_req_tag(m_req_tag), .o_rsp_valid(m_rsp_valid), .o_rsp_write(m_rsp_write),
		.o_rsp_tag(m_rsp_tag), .o_rsp_rdata(m_rsp_rdata), .o_rsp_error(m_rsp_error)
	);
	assign d_rsp_valid = x_rsp_valid[0];
	assign a_rsp_valid = x_rsp_valid[1];
	assign d_rsp_write = x_rsp_write;
	assign d_rsp_tag = x_rsp_tag;
	assign d_rsp_rdata = x_rsp_rdata;
	assign d_rsp_error = x_rsp_error;

	amb_mem #(.ADDR_W(ADDR_W), .MEM_WORDS(16384), .SEED(7)) dmem (
		.clk(clk), .rst_n(rst_n), .req_valid(m_req_valid), .req_ready(m_req_ready),
		.req_write(m_req_write), .req_line(m_req_line), .req_be(m_req_be),
		.req_wdata(m_req_wdata), .req_tag(m_req_tag), .rsp_valid(m_rsp_valid),
		.rsp_write(m_rsp_write), .rsp_tag(m_rsp_tag), .rsp_rdata(m_rsp_rdata),
		.rsp_error(m_rsp_error)
	);

	amb_mem #(.ADDR_W(ADDR_W), .MEM_WORDS(16384), .SEED(3)) imem (
		.clk(clk), .rst_n(rst_n), .req_valid(i_req_valid), .req_ready(i_req_ready),
		.req_write(i_req_write), .req_line(i_req_line), .req_be(i_req_be),
		.req_wdata(i_req_wdata), .req_tag(i_req_tag), .rsp_valid(i_rsp_valid),
		.rsp_write(i_rsp_write), .rsp_tag(i_rsp_tag), .rsp_rdata(i_rsp_rdata),
		.rsp_error(i_rsp_error)
	);

	/* Capture TU requests and answer them in order. */
	integer ntex, tq_head, tq_tail, tql, tqc;
	reg [7:0] cap_op [0:MAXTEX-1];
	reg [15:0] cap_slot [0:MAXTEX-1];
	reg [15:0] cap_samp [0:MAXTEX-1];
	reg [1:0] cap_oob [0:MAXTEX-1];
	reg [3:0] cap_mask [0:MAXTEX-1];
	reg cap_last [0:MAXTEX-1];
	reg [2:0] cap_quad [0:MAXTEX-1];
	reg [639:0] cap_coord [0:MAXTEX-1];
	reg [15:0] trq_tag [0:MAXTEX-1];
	reg trq_last [0:MAXTEX-1];
	reg [511:0] trq_data [0:MAXTEX-1];
	reg [511:0] tr_ans;
	reg fault_seen;

	always @(posedge clk) begin
		if (!rst_n) begin
			tr_valid <= 1'b0;
			tr_tag <= 16'd0;
			tr_data <= 512'd0;
			tr_last <= 1'b0;
			ntex <= 0;
			tq_head <= 0;
			tq_tail <= 0;
			fault_seen <= 1'b0;
		end else begin
			if (fault)
				fault_seen <= 1'b1;
			if (tx_valid) begin
				if (ntex < MAXTEX) begin
					cap_op[ntex] <= tx_op;
					cap_slot[ntex] <= tx_slot;
					cap_samp[ntex] <= tx_samp_slot;
					cap_oob[ntex] <= tx_slot_oob;
					cap_mask[ntex] <= tx_mask;
					cap_last[ntex] <= tx_last;
					cap_quad[ntex] <= tx_tag[9:7];
					cap_coord[ntex] <= tx_coord;
				end
				ntex <= ntex + 1;
				tr_ans = 512'd0;
				for (tql = 0; tql < 4; tql = tql + 1)
					for (tqc = 0; tqc < 4; tqc = tqc + 1)
						tr_ans[tql * 128 + tqc * 32 +: 32] =
							32'h5A000000 | (tqc << 16) | {27'd0, tx_tag[9:7], tql[1:0]};
				trq_tag[tq_tail % MAXTEX] <= tx_tag;
				trq_last[tq_tail % MAXTEX] <= tx_last;
				trq_data[tq_tail % MAXTEX] <= tr_ans;
				tq_tail <= tq_tail + 1;
			end
			if (tr_valid && tr_ready) begin
				tr_valid <= 1'b0;
			end else if (!tr_valid && tq_head != tq_tail) begin
				tr_valid <= 1'b1;
				tr_tag <= trq_tag[tq_head % MAXTEX];
				tr_last <= trq_last[tq_head % MAXTEX];
				tr_data <= trq_data[tq_head % MAXTEX];
				tq_head <= tq_head + 1;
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
		input [31:0] base;
		input integer idx;
		input [63:0] w;
		begin
			imem.poke(base + idx * 8, w[31:0]);
			imem.poke(base + idx * 8 + 4, w[63:32]);
		end
	endtask

	task reset_scene;
		integer i;
		begin
			rst_n = 1'b0;
			st_we = 1'b0;
			vl_req = 1'b0; vl_we = 1'b0; vl_go = 1'b0;
			fl_req = 1'b0; fl_we = 1'b0; fl_go = 1'b0;
			for (i = 0; i < 64; i = i + 1) begin
				poke_insn(CODE, i, INSN_END);
				poke_insn(CODE2, i, INSN_END);
			end
			for (i = 0; i < 128; i = i + 1)
				dmem.poke(DATA + i * 4, 32'hA5A5A5A5);
			repeat (4) @(negedge clk);
			rst_n = 1'b1;
			repeat (4) @(negedge clk);
			write_state(9'h190, CODE);
			write_state(9'h192, CODE);
			write_state(9'h191, (NREGS << 8) | NREGS);
			write_state(9'h196, 32'd0);
			write_state(9'h198, 32'd0);
			repeat (4) @(negedge clk);
		end
	endtask

	task write_vs_reg;
		input [5:0] r;
		input [4:0] ln;
		input [31:0] val;
		begin
			@(negedge clk);
			vl_we = 1'b1;
			vl_reg = r;
			vl_lane = ln;
			vl_data = val;
			@(posedge clk);
			@(negedge clk);
			vl_we = 1'b0;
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

	integer errs;

	/* Verify a warp slot is released by running a short follow-up warp without reset. */
	task check_warp_release;
		input [8*24-1:0] name;
		input is_fs;
		input [WARP_W-1:0] orig_slot;
		integer t;
		reg [WARP_W-1:0] next_slot;
		begin
			if (is_fs)
				write_state(9'h192, CODE2);
			else
				write_state(9'h190, CODE2);
			@(negedge clk);
			if (is_fs) begin
				fl_req = 1'b1;
				t = 0;
				while (!fl_gnt && t < 200) begin
					@(negedge clk);
					t = t + 1;
				end
				next_slot = fl_slot;
				@(posedge clk);
				@(negedge clk);
				fl_req = 1'b0;
				if (t >= 200) begin
					$display("FAIL atg_su_tex_rmode.%0s: follow-up FS warp grant timed out", name);
					errs = errs + 1;
				end else begin
					fl_mask = 32'h0000_000F;
					fl_info = {47'd0, 1'b1, 16'd0, 32'h0000_000F};
					fl_go = 1'b1;
					@(posedge clk);
					@(negedge clk);
					fl_go = 1'b0;
				end
			end else begin
				vl_req = 1'b1;
				t = 0;
				while (!vl_gnt && t < 200) begin
					@(negedge clk);
					t = t + 1;
				end
				next_slot = vl_slot;
				@(posedge clk);
				@(negedge clk);
				vl_req = 1'b0;
				if (t >= 200) begin
					$display("FAIL atg_su_tex_rmode.%0s: follow-up VS warp grant timed out", name);
					errs = errs + 1;
				end else begin
					vl_mask = 32'h0000_000F;
					vl_go = 1'b1;
					@(posedge clk);
					@(negedge clk);
					vl_go = 1'b0;
				end
			end
			t = 0;
			while ((busy || t < 8) && t < 2000) begin
				@(negedge clk);
				t = t + 1;
			end
			if (busy || fault_seen) begin
				$display("FAIL atg_su_tex_rmode.%0s: follow-up warp did not finish cleanly (busy=%b fault=%b slot=%0d orig=%0d)",
					name, busy, fault_seen, next_slot, orig_slot);
				errs = errs + 1;
			end
			if ((is_fs && !fl_avail) || (!is_fs && !vl_avail)) begin
				$display("FAIL atg_su_tex_rmode.%0s: warp availability not restored after release", name);
				errs = errs + 1;
			end
		end
	endtask

	task run_tex_scene;
		input [8*24-1:0] name;
		input is_fs;
		input [63:0] tex_insn;
		input [7:0] exp_op;
		input chk_samp;
		input has_w;
		input has_dref;
		input [2:0] dref_reg;
		input [15:0] slot_v;
		input [15:0] samp_v;
		input [1:0] exp_oob;	/* {sampler slot >= 16, texture slot >= 16} */
		integer ln, q, c, t;
		reg [WARP_W-1:0] s0;
		reg [31:0] got, want;
		begin
			reset_scene;
			poke_insn(CODE, 0, tex_insn);
			poke_insn(CODE, 1, INSN_SW_R8);
			poke_insn(CODE, 2, INSN_SW_R9);
			poke_insn(CODE, 3, INSN_SW_R10);
			poke_insn(CODE, 4, INSN_SW_R11);
			poke_insn(CODE, 5, INSN_END);

			/* Grant warp and load 8 lanes (2 quads) of coordinates, indices, and store addresses. */
			@(negedge clk);
			if (is_fs) begin
				fl_req = 1'b1;
				while (!fl_gnt) @(negedge clk);
				s0 = fl_slot;
				@(posedge clk);
				@(negedge clk);
				fl_req = 1'b0;
			end else begin
				vl_req = 1'b1;
				while (!vl_gnt) @(negedge clk);
				s0 = vl_slot;
				@(posedge clk);
				@(negedge clk);
				vl_req = 1'b0;
			end

			for (ln = 0; ln < 8; ln = ln + 1) begin
				if (is_fs) begin
					write_fs_reg(6'd0, ln[4:0], 32'h3E80_0000 + ln);
					write_fs_reg(6'd1, ln[4:0], 32'h3F00_0000 + ln);
					write_fs_reg(6'd2, ln[4:0], 32'h3F40_0000 + ln);
					write_fs_reg(6'd3, ln[4:0], 32'h3F80_0000 + ln);
					write_fs_reg(6'd4, ln[4:0], 32'h3D00_0000 + ln);
					write_fs_reg(6'd5, ln[4:0], {16'd0, slot_v});
					write_fs_reg(6'd6, ln[4:0], {16'd0, samp_v});
					write_fs_reg(6'd7, ln[4:0], DATA + ln * 4);
				end else begin
					write_vs_reg(6'd0, ln[4:0], 32'h3E80_0000 + ln);
					write_vs_reg(6'd1, ln[4:0], 32'h3F00_0000 + ln);
					write_vs_reg(6'd2, ln[4:0], 32'h3F40_0000 + ln);
					write_vs_reg(6'd3, ln[4:0], 32'h3F80_0000 + ln);
					write_vs_reg(6'd4, ln[4:0], 32'h3D00_0000 + ln);
					write_vs_reg(6'd5, ln[4:0], {16'd0, slot_v});
					write_vs_reg(6'd6, ln[4:0], {16'd0, samp_v});
					write_vs_reg(6'd7, ln[4:0], DATA + ln * 4);
				end
			end

			@(negedge clk);
			if (is_fs) begin
				fl_mask = 32'h0000_00FF;
				fl_info = {47'd0, 1'b1, 16'd0, 32'h0000_00FF};
				fl_go = 1'b1;
				@(posedge clk);
				@(negedge clk);
				fl_go = 1'b0;
			end else begin
				vl_mask = 32'h0000_00FF;
				vl_go = 1'b1;
				@(posedge clk);
				@(negedge clk);
				vl_go = 1'b0;
			end

			t = 0;
			while ((busy || t < 20) && t < 4000) begin
				@(negedge clk);
				t = t + 1;
			end

			if (busy) begin
				$display("FAIL atg_su_tex_rmode.%0s: hung (busy after %0d cycles, ntex=%0d)", name, t, ntex);
				errs = errs + 1;
			end else if (fault_seen) begin
				$display("FAIL atg_su_tex_rmode.%0s: unexpected fault kind=%0d addr=%h", name, fault_kind, fault_addr);
				errs = errs + 1;
			end else begin
				if (ntex !== 2) begin
					$display("FAIL atg_su_tex_rmode.%0s: ntex=%0d want 2", name, ntex);
					errs = errs + 1;
				end
				for (q = 0; q < 2 && q < ntex; q = q + 1) begin
					if (cap_op[q] !== exp_op || cap_slot[q] !== slot_v ||
					    (chk_samp && cap_samp[q] !== samp_v) ||
					    cap_mask[q] !== 4'hF || cap_quad[q] !== q[2:0] ||
					    cap_last[q] !== (q == 1)) begin
						$display("FAIL atg_su_tex_rmode.%0s q%0d: op=%h(want %h) slot=%h samp=%h mask=%h quad=%0d last=%b",
							name, q, cap_op[q], exp_op, cap_slot[q], cap_samp[q],
							cap_mask[q], cap_quad[q], cap_last[q]);
						errs = errs + 1;
					end
					if (cap_oob[q][0] !== exp_oob[0] || (chk_samp && cap_oob[q][1] !== exp_oob[1]) ||
					    cap_oob[q] !== {|cap_samp[q][15:4], |cap_slot[q][15:4]}) begin
						$display("FAIL atg_su_tex_rmode.%0s q%0d: slot %h samp %h: oob=%b want %b",
							name, q, slot_v, samp_v, cap_oob[q], exp_oob);
						errs = errs + 1;
					end
					for (ln = 0; ln < 4; ln = ln + 1) begin
						/* u, v, lod/bias */
						if (cap_coord[q][ln*160 + 0*32 +: 32] !== (32'h3E80_0000 + q * 4 + ln) ||
						    cap_coord[q][ln*160 + 1*32 +: 32] !== (32'h3F00_0000 + q * 4 + ln) ||
						    cap_coord[q][ln*160 + 2*32 +: 32] !== (32'h3D00_0000 + q * 4 + ln)) begin
							$display("FAIL atg_su_tex_rmode.%0s q%0d l%0d u/v/lod: got %h/%h/%h",
								name, q, ln,
								cap_coord[q][ln*160 + 0*32 +: 32],
								cap_coord[q][ln*160 + 1*32 +: 32],
								cap_coord[q][ln*160 + 2*32 +: 32]);
							errs = errs + 1;
						end
						if (has_dref) begin
							want = (dref_reg == 3'd3 ? 32'h3F80_0000 : 32'h3F40_0000) + q * 4 + ln;
							got = cap_coord[q][ln*160 + 3*32 +: 32];
							if (got !== want) begin
								$display("FAIL atg_su_tex_rmode.%0s q%0d l%0d dref: got %h want %h",
									name, q, ln, got, want);
								errs = errs + 1;
							end
						end
						if (has_w) begin
							want = 32'h3F40_0000 + q * 4 + ln;
							got = cap_coord[q][ln*160 + 4*32 +: 32];
							if (got !== want) begin
								$display("FAIL atg_su_tex_rmode.%0s q%0d l%0d w: got %h want %h",
									name, q, ln, got, want);
								errs = errs + 1;
							end
						end
					end
				end
				for (c = 0; c < 4; c = c + 1) begin
					for (ln = 0; ln < 8; ln = ln + 1) begin
						got = dmem.peek(DATA + c * 32 + ln * 4);
						want = 32'h5A00_0000 | (c << 16) | ln;
						if (got !== want) begin
							$display("FAIL atg_su_tex_rmode.%0s ret c%0d l%0d: got %h want %h",
								name, c, ln, got, want);
							errs = errs + 1;
						end
					end
				end
				check_warp_release(name, is_fs, s0);
			end
		end
	endtask

	task run_sd64_a64_scene;
		integer ln, t;
		reg [WARP_W-1:0] s0;
		reg [31:0] got_lo, got_hi, want_lo, want_hi;
		begin
			reset_scene;
			poke_insn(CODE, 0, INSN_SD64_A64);
			poke_insn(CODE, 1, INSN_END);

			@(negedge clk);
			vl_req = 1'b1;
			while (!vl_gnt) @(negedge clk);
			s0 = vl_slot;
			@(posedge clk);
			@(negedge clk);
			vl_req = 1'b0;

			for (ln = 0; ln < 8; ln = ln + 1) begin
				write_vs_reg(6'd0, ln[4:0], DATA + ln * 8);
				write_vs_reg(6'd1, ln[4:0], 32'd0);
				write_vs_reg(6'd2, ln[4:0], 32'h1122_3300 + ln);
				write_vs_reg(6'd3, ln[4:0], 32'h5566_7700 + ln);
			end

			@(negedge clk);
			vl_mask = 32'h0000_00FF;
			vl_go = 1'b1;
			@(posedge clk);
			@(negedge clk);
			vl_go = 1'b0;

			t = 0;
			while ((busy || t < 20) && t < 4000) begin
				@(negedge clk);
				t = t + 1;
			end

			if (busy || fault_seen) begin
				$display("FAIL atg_su_tex_rmode.sd64_a64: busy=%b fault=%b kind=%0d",
					busy, fault_seen, fault_kind);
				errs = errs + 1;
			end else begin
				for (ln = 0; ln < 8; ln = ln + 1) begin
					got_lo = dmem.peek(DATA + ln * 8);
					got_hi = dmem.peek(DATA + ln * 8 + 4);
					want_lo = 32'h1122_3300 + ln;
					want_hi = 32'h5566_7700 + ln;
					if (got_lo !== want_lo || got_hi !== want_hi) begin
						$display("FAIL atg_su_tex_rmode.sd64_a64 l%0d: got %h/%h want %h/%h",
							ln, got_lo, got_hi, want_lo, want_hi);
						errs = errs + 1;
					end
				end
				check_warp_release("sd64_a64", 1'b0, s0);
			end
		end
	endtask

	initial begin
		errs = 0;
		/* texture slot 0x2003 and sampler slot 0x4005 are both 16 or more */
		run_tex_scene("texl_3_idx",   1'b0, INSN_TEXL_3_IDX,   8'h00, 1'b1, 1'b1, 1'b0, 3'd2,
			16'h2003, 16'h4005, 2'b11);
		run_tex_scene("texl_c_idx",   1'b0, INSN_TEXL_C_IDX,   8'h04, 1'b1, 1'b0, 1'b1, 3'd2,
			16'h2003, 16'h4005, 2'b11);
		run_tex_scene("texl_3_c_idx", 1'b0, INSN_TEXL_3_C_IDX, 8'h04, 1'b1, 1'b1, 1'b1, 3'd3,
			16'h2003, 16'h4005, 2'b11);
		run_tex_scene("texb_3_idx",   1'b1, INSN_TEXB_3_IDX,   8'h01, 1'b1, 1'b1, 1'b0, 3'd2,
			16'h2003, 16'h4005, 2'b11);
		/* a texf has no sampler: only the texture slot's bit is checked */
		run_tex_scene("texf_3_idx",   1'b0, INSN_TEXF_3_IDX,   8'h02, 1'b0, 1'b1, 1'b0, 3'd2,
			16'h2003, 16'h4005, 2'b01);
		run_tex_scene("texl_idx_2d",  1'b0, INSN_TEXL_IDX,     8'h00, 1'b1, 1'b0, 1'b0, 3'd2,
			16'h2003, 16'h4005, 2'b11);
		run_tex_scene("idx_15_15",    1'b0, INSN_TEXL_IDX,     8'h00, 1'b1, 1'b0, 1'b0, 3'd2,
			16'd15, 16'd15, 2'b00);
		run_tex_scene("idx_16_16",    1'b0, INSN_TEXL_IDX,     8'h00, 1'b1, 1'b0, 1'b0, 3'd2,
			16'd16, 16'd16, 2'b11);
		run_tex_scene("idx_1000_15",  1'b0, INSN_TEXL_IDX,     8'h00, 1'b1, 1'b0, 1'b0, 3'd2,
			16'h1000, 16'd15, 2'b01);
		run_tex_scene("idx_15_16",    1'b0, INSN_TEXL_IDX,     8'h00, 1'b1, 1'b0, 1'b0, 3'd2,
			16'd15, 16'd16, 2'b10);
		run_sd64_a64_scene;

		if (errs == 0)
			$display("PASS atg_su_tex_rmode");
		else
			$display("FAIL atg_su_tex_rmode: %0d errors", errs);
		$finish;
	end

	initial begin
		#20000000;
		$display("FAIL atg_su_tex_rmode: global timeout");
		$finish;
	end
endmodule

`default_nettype wire
