/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_frand_tb: minimal single-SU testbench running only program 3
 * (sim/tb/su/frand) to reproduce and verify the atg_su_sched warp/pc
 * mismatch bug (default NPHYS=16, SEED=2; override NPHYS=4 to test KC705).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_frand_tb #(
	parameter NPHYS = 16,
	parameter SEED = 2
);
	localparam G = 32 / NPHYS;
	localparam GRP_W = G > 1 ? $clog2(G) : 1;
	localparam NREGS = 32;
	localparam DATA = 32'h8000;
	localparam DWORDS = 4096;

	reg clk = 1'b0;
	always #5 clk = !clk;

	reg rst_n = 1'b0;
	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg cs_kick = 1'b0;
	reg lc_kick = 1'b0;

	wire i_req_valid, i_req_ready, i_req_write, i_rsp_valid, i_rsp_write, i_rsp_error;
	wire [26:0] i_req_line;
	wire [31:0] i_req_be;
	wire [255:0] i_req_wdata, i_rsp_rdata;
	wire [7:0] i_req_tag, i_rsp_tag;
	wire busy, fault;
	wire [63:0] fault_addr;

	wire d_req_valid, d_req_ready, d_req_write, d_rsp_valid, d_rsp_write, d_rsp_error;
	wire [26:0] d_req_line;
	wire [31:0] d_req_be;
	wire [255:0] d_req_wdata, d_rsp_rdata;
	wire [7:0] d_req_tag, d_rsp_tag;

	wire at_valid, at_ready, at_rsp_valid, at_error;
	wire [3:0] at_op;
	wire [29:0] at_addr;
	wire [31:0] at_a, at_b, at_old;

	wire a_req_valid, a_req_ready, a_req_write, a_rsp_valid, m_rsp_write;
	wire [26:0] a_req_line;
	wire [31:0] a_req_be;
	wire [255:0] a_req_wdata, m_rsp_rdata;
	wire [7:0] a_req_tag, m_rsp_tag;
	wire [1:0] x_rsp_valid;
	wire m_req_valid, m_req_ready, m_req_write, m_rsp_valid, m_rsp_error;
	wire [26:0] m_req_line;
	wire [31:0] m_req_be;
	wire [255:0] m_req_wdata, x_rsp_rdata;
	wire [7:0] m_req_tag, x_rsp_tag;
	wire x_rsp_write, x_rsp_error;

	atg_su #(.NPHYS(NPHYS), .NWARPS(4), .GRP_W(GRP_W), .NREGS(NREGS), .SUBGROUP(1),
		.PACKED(0), .HAS_SFU(1), .HAS_SA(0), .HAS_MESH(0), .LDS_BYTES(4096)) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0), .d_rsp_nocache(1'b0), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.scrub(1'b0), .scrub_busy(),
		.cs_kick(cs_kick), .cs_mesh(1'b0), .lc_kick(lc_kick), .inv(4'd0),
		.vl_req(1'b0), .vl_gnt(), .vl_slot(), .vl_ptbase(), .vl_avail(), .vl_we(1'b0), .vl_reg(6'd0),
		.vl_lane(5'd0), .vl_data(32'd0), .vl_go(1'b0), .vl_mask(32'd0), .vl_go_ptbase(8'd0),
		.fl_req(1'b0), .fl_gnt(), .fl_slot(), .fl_avail(), .fl_we(1'b0), .fl_reg(6'd0), .fl_lane(5'd0),
		.fl_data(32'd0), .fl_pw_we(1'b0), .fl_pw_addr(12'd0), .fl_pw_data(32'd0),
		.fl_go(1'b0), .fl_mask(32'd0), .fl_info(96'd0),
		.pt_rd(1'b0), .pt_idx(8'd0), .pt_word(7'd0), .pt_rdata(), .pt_free(1'b0),
		.pt_free_idx(8'd0), .pt_done(),
		.pt_exp_valid(), .pt_exp_ready(1'b1), .pt_exp_end(), .pt_exp_blk(),
		.pt_exp_grp(), .pt_exp_word(), .pt_exp_mask(), .pt_exp_data(),
		.tx_valid(), .tx_ready(1'b1), .tx_op(), .tx_slot(), .tx_samp_slot(), .tx_vs(), .tx_cs(),
		.tx_mask(), .tx_coord(), .tx_off(), .tx_tag(), .tx_last(),
		.tr_valid(1'b0), .tr_ready(), .tr_tag(16'd0), .tr_data(512'd0), .tr_last(1'b0),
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
		.at_valid(at_valid), .at_stage(), .at_ready(at_ready), .at_op(at_op), .at_addr(at_addr),
		.at_a(at_a), .at_b(at_b), .at_rsp_valid(at_rsp_valid), .at_old(at_old),
		.at_error(at_error),
		.sa_push_valid(), .sa_push_ready(1'b1), .sa_push_data(), .sa_pop_valid(1'b0),
		.sa_pop_ready(), .sa_pop_data({(NPHYS*32){1'b0}}), .sa_ctl_valid(), .sa_ctl_data(),
		.sa_qstat(32'd0), .sa_stat(32'd0), .sa_qtag(32'd0),
		.busy(busy), .fault(fault), .fault_kind(), .fault_addr(fault_addr),
		.fault_stage(), .fault_wr(), .fsm()
	);

	atg_mc_atom #(.NATOM(1), .AW(1)) atom (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.at_valid(at_valid), .at_stage(2'd0), .at_ready(at_ready), .at_op(at_op), .at_addr(at_addr),
		.at_a(at_a), .at_b(at_b), .at_rsp_valid(at_rsp_valid), .at_old(at_old),
		.at_error(at_error), .busy(),
		.req_valid(a_req_valid), .req_ready(a_req_ready), .req_write(a_req_write),
		.req_line(a_req_line), .req_be(a_req_be), .req_wdata(a_req_wdata),
		.req_tag(a_req_tag), .rsp_valid(a_rsp_valid), .rsp_write(x_rsp_write),
		.rsp_tag(x_rsp_tag), .rsp_rdata(x_rsp_rdata), .rsp_error(x_rsp_error)
	);

	am_amb_mux #(.N(2), .ID_W(1)) dmux (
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

	amb_mem #(.MEM_WORDS(16384), .SEED(SEED + 10)) dmem (
		.clk(clk), .rst_n(rst_n), .req_valid(m_req_valid), .req_ready(m_req_ready),
		.req_write(m_req_write), .req_line(m_req_line), .req_be(m_req_be),
		.req_wdata(m_req_wdata), .req_tag(m_req_tag), .rsp_valid(m_rsp_valid),
		.rsp_write(m_rsp_write), .rsp_tag(m_rsp_tag), .rsp_rdata(m_rsp_rdata),
		.rsp_error(m_rsp_error)
	);

	amb_mem #(.MEM_WORDS(16384), .SEED(SEED)) mem (
		.clk(clk), .rst_n(rst_n), .req_valid(i_req_valid), .req_ready(i_req_ready),
		.req_write(i_req_write), .req_line(i_req_line), .req_be(i_req_be),
		.req_wdata(i_req_wdata), .req_tag(i_req_tag), .rsp_valid(i_rsp_valid),
		.rsp_write(i_rsp_write), .rsp_tag(i_rsp_tag), .rsp_rdata(i_rsp_rdata),
		.rsp_error(i_rsp_error)
	);

	reg [31:0] code [0:4095];
	reg [32:0] exp [0:4*NREGS*32-1];
	reg [31:0] dat [0:DWORDS-1];
	reg [31:0] mexp [0:DWORDS-1];
	integer lane_err [0:NPHYS-1];
	integer f_bad;
	event check;

	always @(posedge clk) begin
		if (fault) begin
			$display("FAIL atg_su_frand NPHYS %0d: ISA fault at pc %0d", NPHYS, fault_addr);
			f_bad = f_bad + 1;
		end
	end

	genvar gl;
	generate
		for (gl = 0; gl < NPHYS; gl = gl + 1) begin : cmp
			integer s, r, g, a, e;
			always @(check) begin
				lane_err[gl] = 0;
				for (s = 0; s < 4; s = s + 1)
					for (r = 0; r < NREGS; r = r + 1)
						for (g = 0; g < G; g = g + 1) begin
							a = (s * NREGS + r) * G + g;
							e = (s * NREGS + r) * 32 + g * NPHYS + gl;
							if (exp[e][32] && dut.rf.lane[gl].m1[a] !== exp[e][31:0]) begin
								if (lane_err[gl] < 3)
									$display("FAIL atg_su_frand NPHYS %0d slot %0d r%0d lane %0d: %h want %h",
										NPHYS, s, r, g * NPHYS + gl,
										dut.rf.lane[gl].m1[a], exp[e][31:0]);
								lane_err[gl] = lane_err[gl] + 1;
							end
						end
			end
		end
	endgenerate

	task state;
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

	integer i, t, l, errs, merr;
	initial begin
		f_bad = 0;
		errs = 0;
		for (i = 0; i < 4096; i = i + 1)
			code[i] = 32'd0;
		$readmemh("sim/tb/su/frand.hex", code);
		$readmemh("sim/tb/su/frand.exp", exp);
		$readmemh("sim/tb/su/frand.dat", dat);
		$readmemh("sim/tb/su/frand.mexp", mexp);

		rst_n = 1'b0;
		for (i = 0; i < 4096; i = i + 1)
			mem.poke(32'h1000 + 4 * i, code[i]);
		for (i = 0; i < DWORDS; i = i + 1) begin
			mem.poke(DATA + 4 * i, dat[i]);
			dmem.poke(DATA + 4 * i, dat[i]);
		end
		repeat (3) @(negedge clk);
		rst_n = 1'b1;

		/* LOAD_CONST: region 0, first 512 words */
		state(9'h1EC, 0);
		state(9'h1ED, DATA);
		state(9'h1EE, 512);
		@(negedge clk);
		lc_kick = 1'b1;
		@(negedge clk);
		lc_kick = 1'b0;
		t = 0;
		while (busy && t < 10000) begin
			@(negedge clk);
			t = t + 1;
		end

		/* Dispatch frand (128 lanes, 1 workgroup) */
		state(9'h194, 32'h1000);
		state(9'h199, {8'd0, 8'd1, 8'd1, 8'd128});
		state(9'h1E9, 32'd1);
		state(9'h1EA, 32'd1);
		state(9'h1EB, 32'd1);
		@(negedge clk);
		cs_kick = 1'b1;
		@(negedge clk);
		cs_kick = 1'b0;

		t = 0;
		while ((busy || t < 4) && t < 1000000) begin
			@(negedge clk);
			t = t + 1;
		end
		if (busy) begin
			$display("FAIL atg_su_frand NPHYS %0d: still busy after %0d cycles", NPHYS, t);
			errs = errs + 1;
		end

		-> check;
		#1;
		for (l = 0; l < NPHYS; l = l + 1)
			errs = errs + lane_err[l];
		merr = 0;
		for (i = 0; i < DWORDS; i = i + 1)
			if (dmem.peek(DATA + 4 * i) !== mexp[i]) begin
				if (merr < 3)
					$display("FAIL atg_su_frand NPHYS %0d: memory %h: %h want %h",
						NPHYS, DATA + 4 * i, dmem.peek(DATA + 4 * i), mexp[i]);
				merr = merr + 1;
			end
		errs = errs + merr + f_bad;
		$display("atg_su_frand NPHYS %0d: %0d cycles, %0d errors", NPHYS, t, errs);
		if (errs == 0)
			$display("PASS atg_su_frand");
		else
			$display("FAIL atg_su_frand");
		$finish;
	end

	initial begin
		#50000000;
		$display("FAIL atg_su_frand timeout");
		$finish;
	end
endmodule

`default_nettype wire
