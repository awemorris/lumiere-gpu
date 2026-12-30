`timescale 1ns/1ps
`default_nettype none

module atg_su_opd_pipe_tb;
`include "atg_su_uop.vh"

	localparam NPHYS = 4;
	localparam NWARPS = 4;
	localparam WARP_W = 2;
	localparam G = 32 / NPHYS;
	localparam GRP_W = 3;
	localparam [GRP_W-1:0] GRP_MAX = 3'd7;
	localparam SBE_W = 2;
	localparam UOP_W = ATG_UOP_W;
	localparam DW = NPHYS * 32;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg sess_abort = 1'b0;
	always #5 clk = !clk;

	reg [159:0] w_info [0:NWARPS-1];
	reg [47:0]  w_ext  [0:NWARPS-1];
	reg [31:0]  w_exec [0:NWARPS-1];
	reg [31:0]  w_kill [0:NWARPS-1];
	reg [NWARPS*GRP_W-1:0] exec_last_grp = 0;
	reg [NWARPS-1:0]       exec_pend = 0;

	reg [31:0] rf_mem [0:NWARPS-1][0:G-1][0:63][0:NPHYS-1];
	reg [31:0] cb_mem [0:31];

	reg i_valid = 1'b0;
	wire i_ready;
	reg [WARP_W-1:0] i_warp = 0;
	reg [15:0] i_pc = 0;
	reg [UOP_W-1:0] i_uop = 0;
	reg [SBE_W:0] i_sbe = 0;

	wire r_en, r_oe;
	wire [WARP_W-1:0] r_warp;
	wire [GRP_W-1:0] r_grp;
	wire [11:0] r_regs;
	reg [2*DW-1:0] rf_s1, rf_s2;

	wire cr_en;
	wire [14:0] cr_idx;
	reg [95:0] cr_data;

	wire [WARP_W-1:0] a_q_warp, q_warp;
	wire x_valid, x_last, x_end_out;
	wire [WARP_W-1:0] x_warp;
	wire [GRP_W-1:0] x_grp;
	wire [SBE_W:0] x_sbe;
	wire [15:0] x_pc;
	wire [UOP_W-1:0] x_uop;
	wire [DW-1:0] x_a, x_b, x_c;
	wire [2*NPHYS-1:0] x_mask;
	wire [31:0] x_info;
	reg [15:0] unit_ready = 16'hFFFF;

	integer rl;
	always @(posedge clk) begin
		if (r_en) begin
			for (rl = 0; rl < NPHYS; rl = rl + 1) begin
				rf_s1[rl*32 +: 32]      <= rf_mem[r_warp][r_grp][r_regs[5:0]][rl];
				rf_s1[DW + rl*32 +: 32] <= rf_mem[r_warp][r_grp][r_regs[11:6]][rl];
			end
		end
		if (r_oe)
			rf_s2 <= rf_s1;
		if (cr_en)
			cr_data <= {cb_mem[cr_idx[14:10]], cb_mem[cr_idx[9:5]], cb_mem[cr_idx[4:0]]};
	end

	atg_su_opd #(
		.NPHYS(NPHYS), .WARP_W(WARP_W), .NWARPS(NWARPS), .GRP_W(GRP_W),
		.SBE_W(SBE_W), .UOP_W(UOP_W), .WARP_BASE(0), .REG_IO(1), .SKIP_EMPTY(1)
	) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort), .view_idx(5'd0),
		.i_valid(i_valid), .i_ready(i_ready), .i_warp(i_warp), .i_pc(i_pc),
		.i_uop(i_uop), .i_sbe(i_sbe),
		.r_en(r_en), .r_en_rep(), .r_oe(r_oe), .r_warp(r_warp), .r_grp(r_grp), .r_regs(r_regs), .r_data(rf_s2),
		.cr_en(cr_en), .cr_idx(cr_idx), .cr_data(cr_data),
		.a_q_warp(a_q_warp), .a_q_warp_rep(), .q_warp(q_warp),
		.q_info(w_info[a_q_warp]), .q_ext(w_ext[a_q_warp]),
		.q_exec(w_exec[q_warp]), .q_killed(w_kill[q_warp]),
		.q_exec_all({w_exec[3], w_exec[2], w_exec[1], w_exec[0]}),
		.q_killed_all({w_kill[3], w_kill[2], w_kill[1], w_kill[0]}),
		.exec_last_grp(exec_last_grp), .exec_pend(exec_pend),
		.x_valid(x_valid), .x_warp(x_warp), .x_grp(x_grp), .x_last(x_last), .x_sbe(x_sbe),
		.x_pc(x_pc), .x_uop(x_uop), .x_uop_pt(), .x_uop_rep(), .x_uop_lds(),
		.x_a(x_a), .x_b(x_b), .x_c(x_c), .x_mask(x_mask), .x_info(x_info),
		.unit_ready(unit_ready),
		.vl_sys_we(1'b0), .vl_sys_sel(1'b0), .vl_sys_warp(2'd0),
		.vl_sys_lane(5'd0), .vl_sys_data(32'd0),
		.fwd_alu_ex3_valid(1'b0), .fwd_alu_ex3_warp(2'd0), .fwd_alu_ex3_grp(3'd0), .fwd_alu_ex3_rd(7'd0),
		.fwd_alu_ex4_valid(1'b0), .fwd_alu_ex4_warp(2'd0), .fwd_alu_ex4_grp(3'd0), .fwd_alu_ex4_rd(7'd0),
		.fwd_alu_ex4_data({DW{1'b0}}), .fwd_alu_ex4_lanes({NPHYS{1'b0}}),
		.fwd_alu_ex5_valid(1'b0), .fwd_alu_ex5_warp(2'd0), .fwd_alu_ex5_grp(3'd0), .fwd_alu_ex5_rd(7'd0),
		.fwd_alu_ex5_data({DW{1'b0}}), .fwd_alu_ex5_lanes({NPHYS{1'b0}}),
		.fwd_fpu_ex4_valid(1'b0), .fwd_fpu_ex4_warp(2'd0), .fwd_fpu_ex4_grp(3'd0), .fwd_fpu_ex4_rd(7'd0),
		.fwd_fpu_ex4_data({DW{1'b0}}), .fwd_fpu_ex4_lanes({NPHYS{1'b0}}),
		.fwd_fpu_ex5_valid(1'b0), .fwd_fpu_ex5_warp(2'd0), .fwd_fpu_ex5_grp(3'd0), .fwd_fpu_ex5_rd(7'd0),
		.fwd_fpu_ex5_data({DW{1'b0}}), .fwd_fpu_ex5_lanes({NPHYS{1'b0}}),
		.fwd_wb_valid(1'b0), .fwd_wb_warp(2'd0), .fwd_wb_grp(3'd0), .fwd_wb_rd(7'd0),
		.fwd_wb_data({DW{1'b0}}), .fwd_wb_lanes({NPHYS{1'b0}}),
		.x_end_out(x_end_out)
	);

	function [UOP_W-1:0] mk_uop;
		input [3:0] unit;
		input [7:0] op;
		input [6:0] rs1, rs2, rs3;
		input use3;
		reg [UOP_W-1:0] u;
		begin
			u = {UOP_W{1'b0}};
			u[ATG_UOP_UNIT +: 4] = unit;
			u[ATG_UOP_OP   +: 8] = op;
			u[ATG_UOP_RS1  +: 7] = rs1;
			u[ATG_UOP_RS2  +: 7] = rs2;
			u[ATG_UOP_RS3  +: 7] = rs3;
			u[ATG_UOP_USE3]      = use3;
			mk_uop = u;
		end
	endfunction

	integer errors, w, g, r, l, cyc, beats, seed;
	reg [DW-1:0] exp_a, exp_b, exp_c;

	task run_check_2op;
		input [WARP_W-1:0] tw;
		input [6:0] r1, r2;
		input integer stall_mode; /* 0=none, 1=alt1, 2=long, 3=rand */
		input integer max_cyc_expect;
		integer issued, done, st_r, c;
		begin
			issued = 0; done = 0; beats = 0; c = 0;
			while (!done && c < 400) begin
				@(negedge clk);
				if (stall_mode == 0) unit_ready = 16'hFFFF;
				else if (stall_mode == 1) unit_ready = c[0] ? 16'h0000 : 16'hFFFF;
				else if (stall_mode == 2) unit_ready = (c >= 4 && c <= 12) ? 16'h0000 : 16'hFFFF;
				else begin st_r = $random(seed); unit_ready = st_r[0] ? 16'h0000 : 16'hFFFF; end

				if (!issued) begin
					i_valid = 1'b1; i_warp = tw; i_pc = 16'h0100; i_sbe = 3'd1;
					i_uop = mk_uop(ATG_UNIT_ALU, 8'h01, r1, r2, 7'd0, 1'b0);
				end else begin
					i_valid = 1'b0;
				end

				#1;
				if (i_valid && i_ready) issued = 1;
				if (x_valid && unit_ready[ATG_UNIT_ALU]) begin
					for (l = 0; l < NPHYS; l = l + 1) begin
						exp_a[l*32 +: 32] = rf_mem[tw][beats][r1[5:0]][l];
						exp_b[l*32 +: 32] = rf_mem[tw][beats][r2[5:0]][l];
					end
					if (x_warp !== tw || x_grp !== beats[GRP_W-1:0] || x_a !== exp_a || x_b !== exp_b) begin
						$display("FAIL 2op mode=%0d beat=%0d got_a=%032x want_a=%032x got_b=%032x want_b=%032x",
							stall_mode, beats, x_a, exp_a, x_b, exp_b);
						errors = errors + 1;
					end
					beats = beats + 1;
					if (x_last) done = 1;
				end
				@(posedge clk);
				c = c + 1;
			end
			@(negedge clk);
			i_valid = 1'b0; unit_ready = 16'hFFFF;
			if (!done || beats != G) begin
				$display("FAIL 2op mode=%0d beats=%0d done=%0d", stall_mode, beats, done);
				errors = errors + 1;
			end
			if (max_cyc_expect > 0 && c > max_cyc_expect) begin
				$display("FAIL 2op mode=%0d cycles=%0d > %0d", stall_mode, c, max_cyc_expect);
				errors = errors + 1;
			end
		end
	endtask

	task run_check_3op;
		input [WARP_W-1:0] tw;
		input [6:0] r1, r2, r3;
		input integer stall_mode;
		input integer max_cyc_expect;
		integer issued, done, st_r, c;
		begin
			issued = 0; done = 0; beats = 0; c = 0;
			while (!done && c < 400) begin
				@(negedge clk);
				if (stall_mode == 0) unit_ready = 16'hFFFF;
				else if (stall_mode == 1) unit_ready = c[0] ? 16'h0000 : 16'hFFFF;
				else if (stall_mode == 2) unit_ready = (c >= 5 && c <= 14) ? 16'h0000 : 16'hFFFF;
				else begin st_r = $random(seed); unit_ready = st_r[0] ? 16'h0000 : 16'hFFFF; end

				if (!issued) begin
					i_valid = 1'b1; i_warp = tw; i_pc = 16'h0200; i_sbe = 3'd2;
					i_uop = mk_uop(ATG_UNIT_FPU, 8'h03, r1, r2, r3, 1'b1);
				end else begin
					i_valid = 1'b0;
				end

				#1;
				if (i_valid && i_ready) issued = 1;
				if (x_valid && unit_ready[ATG_UNIT_FPU]) begin
					for (l = 0; l < NPHYS; l = l + 1) begin
						exp_a[l*32 +: 32] = rf_mem[tw][beats][r1[5:0]][l];
						exp_b[l*32 +: 32] = rf_mem[tw][beats][r2[5:0]][l];
						exp_c[l*32 +: 32] = rf_mem[tw][beats][r3[5:0]][l];
					end
					if (x_warp !== tw || x_grp !== beats[GRP_W-1:0] || x_a !== exp_a || x_b !== exp_b || x_c !== exp_c) begin
						$display("FAIL 3op mode=%0d beat=%0d", stall_mode, beats);
						errors = errors + 1;
					end
					beats = beats + 1;
					if (x_last) done = 1;
				end
				@(posedge clk);
				c = c + 1;
			end
			@(negedge clk);
			i_valid = 1'b0; unit_ready = 16'hFFFF;
			if (!done || beats != G) begin
				$display("FAIL 3op mode=%0d beats=%0d done=%0d", stall_mode, beats, done);
				errors = errors + 1;
			end
			if (max_cyc_expect > 0 && c > max_cyc_expect) begin
				$display("FAIL 3op mode=%0d cycles=%0d > %0d", stall_mode, c, max_cyc_expect);
				errors = errors + 1;
			end
		end
	endtask

	initial begin
		errors = 0;
		seed = 32'h1234_5678;
		for (w = 0; w < NWARPS; w = w + 1) begin
			w_info[w] = {96'd0, 8'd0, w[1:0], 1'b1, 16'h0001, 32'hFFFF_FFFF};
			w_ext[w]  = {32'd0, 8'd4, 8'd4};
			w_exec[w] = 32'hFFFF_FFFF;
			w_kill[w] = 32'd0;
			exec_last_grp[w*GRP_W +: GRP_W] = GRP_MAX;
			for (g = 0; g < G; g = g + 1)
				for (r = 0; r < 64; r = r + 1)
					for (l = 0; l < NPHYS; l = l + 1)
						rf_mem[w][g][r][l] = {w[3:0], g[3:0], r[7:0], l[3:0], 12'h5A0 ^ r[11:0]};
		end
		for (r = 0; r < 32; r = r + 1)
			cb_mem[r] = 32'hC000_0000 | r;

		repeat (3) @(negedge clk);
		rst_n = 1'b1;
		repeat (2) @(negedge clk);

		/* 2-op: no stall (<= 11 cycles total, 1 group/cycle), alt1, long, rand */
		run_check_2op(2'd0, 7'd1, 7'd2, 0, 11);
		run_check_2op(2'd1, 7'd3, 7'd4, 1, 0);
		run_check_2op(2'd2, 7'd5, 7'd6, 2, 0);
		run_check_2op(2'd3, 7'd7, 7'd8, 3, 0);

		/* 3-op: no stall (<= 19 cycles total, 2 cycles/group), alt1, long, rand */
		run_check_3op(2'd0, 7'd10, 7'd11, 7'd12, 0, 19);
		run_check_3op(2'd1, 7'd13, 7'd14, 7'd15, 1, 0);
		run_check_3op(2'd2, 7'd16, 7'd17, 7'd18, 2, 0);
		run_check_3op(2'd3, 7'd19, 7'd20, 7'd21, 3, 0);

		/* sess_abort mid-flight + clean recovery */
		@(negedge clk);
		i_valid = 1'b1; i_warp = 2'd0; i_pc = 16'h0300; i_sbe = 3'd0;
		i_uop = mk_uop(ATG_UNIT_ALU, 8'h01, 7'd109, 7'd1, 7'd0, 1'b0);
		repeat (3) @(negedge clk);
		sess_abort = 1'b1;
		@(negedge clk);
		sess_abort = 1'b0; i_valid = 1'b0;
		repeat (2) @(negedge clk);
		if (x_valid) begin
			$display("FAIL sess_abort x_valid remained high");
			errors = errors + 1;
		end
		run_check_2op(2'd2, 7'd22, 7'd23, 1, 0);

		if (errors == 0) begin
			$display("PASS atg_su_opd_pipe");
			$finish;
		end else begin
			$display("FAIL atg_su_opd_pipe errors=%0d", errors);
			$fatal(1);
		end
	end

	initial begin
		#2000000;
		$display("FAIL atg_su_opd_pipe timeout");
		$fatal(1);
	end
endmodule

`default_nettype wire
