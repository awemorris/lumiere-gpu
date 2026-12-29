/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_packh_mod_tb: source modifiers on a full atg_su.  packh takes two
 * fp32 sources, so its n and a modifiers act on bit 31 only and bit 15 of the
 * source passes; a packed fp16 operation (fadd2) applies them to bits 31 and
 * 15.  Both are checked with register operands and with constant operands.
 *
 * 0x3F808000 is 1 + 2^-8 (fp16 0x3C04).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_packh_mod_tb;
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

	localparam [63:0] INSN_PACKH_R    = 64'h000009000073745b; /* packh r8, -r6, |r7| */
	localparam [63:0] INSN_PACKH_C    = 64'h00000928001074db; /* packh r9, -c0, |c1| */
	localparam [63:0] INSN_PACKH_R2   = 64'h0000060000c5f55b; /* packh r10, |r11|, -r12 */
	localparam [63:0] INSN_FADD2_R    = 64'h0000010000f706db; /* fadd2 r13, -r14, r15 */
	localparam [63:0] INSN_FADD2_C    = 64'h000001280031085b; /* fadd2 r16, -c2, c3 */
	localparam [63:0] INSN_SW_R8      = 64'h000000000082a023; /* sw r8, 0(r5) */
	localparam [63:0] INSN_SW_R9      = 64'h000000000092a823; /* sw r9, 16(r5) */
	localparam [63:0] INSN_SW_R10     = 64'h0000000002a2a023; /* sw r10, 32(r5) */
	localparam [63:0] INSN_SW_R13     = 64'h0000000002d2a823; /* sw r13, 48(r5) */
	localparam [63:0] INSN_SW_R16     = 64'h000000000502a023; /* sw r16, 64(r5) */
	localparam [63:0] INSN_END        = 64'h000000000000700b; /* end */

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
		.tx_samp_slot(tx_samp_slot), .tx_vs(tx_vs), .tx_cs(tx_cs), .tx_mask(tx_mask),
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

	integer errs;
	reg fault_seen;
	always @(posedge clk) begin
		if (!rst_n)
			fault_seen <= 1'b0;
		else if (fault)
			fault_seen <= 1'b1;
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

	task write_const;
		input [31:0] offset;
		input [31:0] v;
		begin
			write_state(9'h1EF, offset);
			write_state(9'h1F0, v);
		end
	endtask

	task check_word;
		input [8*12-1:0] name;
		input [31:0] offset;
		input [31:0] want;
		integer ln;
		reg [31:0] got;
		begin
			for (ln = 0; ln < 4; ln = ln + 1) begin
				got = dmem.peek(DATA + offset + ln * 4);
				if (got !== want) begin
					$display("FAIL atg_su_packh_mod.%0s l%0d: got %h want %h", name, ln, got, want);
					errs = errs + 1;
				end
			end
		end
	endtask

	integer i, t;

	initial begin
		errs = 0;
		reset_scene;
		write_const(32'd0, 32'h3F80_8000);
		write_const(32'd1, 32'h3F80_8000);
		write_const(32'd2, 32'h3C00_3C00);
		write_const(32'd3, 32'h0000_0000);
		poke_insn(CODE, 0, INSN_PACKH_R);
		poke_insn(CODE, 1, INSN_PACKH_C);
		poke_insn(CODE, 2, INSN_PACKH_R2);
		poke_insn(CODE, 3, INSN_FADD2_R);
		poke_insn(CODE, 4, INSN_FADD2_C);
		poke_insn(CODE, 5, INSN_SW_R8);
		poke_insn(CODE, 6, INSN_SW_R9);
		poke_insn(CODE, 7, INSN_SW_R10);
		poke_insn(CODE, 8, INSN_SW_R13);
		poke_insn(CODE, 9, INSN_SW_R16);
		poke_insn(CODE, 10, INSN_END);

		@(negedge clk);
		vl_req = 1'b1;
		while (!vl_gnt) @(negedge clk);
		@(posedge clk);
		@(negedge clk);
		vl_req = 1'b0;
		for (i = 0; i < 4; i = i + 1) begin
			write_vs_reg(6'd5, i[4:0], DATA + i * 4);
			write_vs_reg(6'd6, i[4:0], 32'h3F80_8000);
			write_vs_reg(6'd7, i[4:0], 32'h3F80_8000);
			write_vs_reg(6'd11, i[4:0], 32'hBF80_8000);
			write_vs_reg(6'd12, i[4:0], 32'hBF80_8000);
			write_vs_reg(6'd14, i[4:0], 32'h3C00_3C00);
			write_vs_reg(6'd15, i[4:0], 32'h0000_0000);
		end
		@(negedge clk);
		vl_mask = 32'h0000_000F;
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
			$display("FAIL atg_su_packh_mod: busy=%b fault=%b kind=%0d", busy, fault_seen, fault_kind);
			errs = errs + 1;
		end else begin
			check_word("packh_reg", 32'd0, 32'h3C04_BC04);
			check_word("packh_const", 32'd16, 32'h3C04_BC04);
			check_word("packh_reg2", 32'd32, 32'h3C04_3C04);
			check_word("fadd2_reg", 32'd48, 32'hBC00_BC00);
			check_word("fadd2_const", 32'd64, 32'hBC00_BC00);
		end

		if (errs == 0)
			$display("PASS atg_su_packh_mod");
		else
			$display("FAIL atg_su_packh_mod: %0d errors", errs);
		$finish;
	end

	initial begin
		#2000000;
		$display("FAIL atg_su_packh_mod: global timeout");
		$finish;
	end
endmodule

`default_nettype wire
