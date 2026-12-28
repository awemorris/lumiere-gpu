/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_frag_eds_tb: self-checking early-DS testbench for atg_rx_frag in
 * both 4x MSAA and 1x modes, verifying exact per-sample clamped depth values
 * across positive and negative viewport Z scales.  Then a pipeline with
 * fs_centroid on the 1x instance: the centroid's registers hold the centre's.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_frag_eds_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg t_load = 1'b0;
	reg [767:0] t_tri = 768'd0;
	reg fq_valid = 1'b0;
	reg fq_end = 1'b0;
	reg [31:0] fq_xy = 32'd0;
	reg [15:0] fq_scov = 16'hFFFF;
	reg [3:0] fq_ccov = 4'hF;

	wire ms_fqr, ms_edsv, x1_fqr, x1_edsv;
	wire [511:0] ms_sdepth, x1_sdepth;
	wire x1_we, x1_go;
	wire ms_we, ms_go, ms_pw_we;
	wire [5:0] ms_reg;
	wire [4:0] ms_lane;
	wire [31:0] ms_data, ms_pw_data;
	wire [11:0] ms_pw_addr;
	wire [5:0] x1_reg;
	wire [4:0] x1_lane;
	wire [31:0] x1_data;
	reg ms_rsp_v = 1'b0;
	reg x1_rsp_v = 1'b0;
	always @(posedge clk) begin
		ms_rsp_v <= ms_edsv;
		x1_rsp_v <= x1_edsv;
	end

	atg_rx_frag #(.ENABLE_MSAA(1), .ENABLE_EARLY_DS(1)) dut_ms (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.t_load(t_load), .t_tri(t_tri),
		.t_prim_id(32'd0), .t_layer(32'd0), .t_vp_idx(32'd0),
		.fq_valid(fq_valid), .fq_ready(ms_fqr), .fq_xy(fq_xy),
		.fq_scov(fq_scov), .fq_ccov(fq_ccov), .fq_end(fq_end),
		.busy(),
		.pt_rd(), .pt_idx(), .pt_word(), .pt_rdata(32'd0),
		.pt_busy(), .c_pt_busy(1'b0),
		.fl_req(), .fl_gnt(1'b1), .fl_we(ms_we), .fl_reg(ms_reg), .fl_lane(ms_lane), .fl_data(ms_data),
		.fl_pw_we(ms_pw_we), .fl_pw_addr(ms_pw_addr), .fl_pw_data(ms_pw_data),
		.fl_go(ms_go), .fl_mask(), .fl_info(),
		.eds_req_valid(ms_edsv), .eds_req_ready(1'b1), .eds_req_xy(),
		.eds_req_smask(), .eds_req_sdepth(ms_sdepth), .eds_req_front(), .eds_req_layer(),
		.eds_rsp_valid(ms_rsp_v), .eds_rsp_smask(16'd0),
		.sq_req(), .sq_seq(16'd0)
	);

	atg_rx_frag #(.ENABLE_MSAA(0), .ENABLE_EARLY_DS(1)) dut_1x (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.t_load(t_load), .t_tri(t_tri),
		.t_prim_id(32'd0), .t_layer(32'd0), .t_vp_idx(32'd0),
		.fq_valid(fq_valid), .fq_ready(x1_fqr), .fq_xy(fq_xy),
		.fq_scov(fq_scov), .fq_ccov(fq_ccov), .fq_end(fq_end),
		.busy(),
		.pt_rd(), .pt_idx(), .pt_word(), .pt_rdata(32'd0),
		.pt_busy(), .c_pt_busy(1'b0),
		.fl_req(), .fl_gnt(1'b1), .fl_we(x1_we), .fl_reg(x1_reg), .fl_lane(x1_lane), .fl_data(x1_data),
		.fl_pw_we(), .fl_pw_addr(), .fl_pw_data(),
		.fl_go(x1_go), .fl_mask(), .fl_info(),
		.eds_req_valid(x1_edsv), .eds_req_ready(1'b1), .eds_req_xy(),
		.eds_req_smask(), .eds_req_sdepth(x1_sdepth), .eds_req_front(), .eds_req_layer(),
		.eds_rsp_valid(x1_rsp_v), .eds_rsp_smask(16'd0),
		.sq_req(), .sq_seq(16'd0)
	);

	integer errs = 0;
	reg [511:0] cap_ms, cap_1x;
	reg got_ms, got_1x;

	always @(posedge clk) begin
		if (ms_edsv) begin
			cap_ms <= ms_sdepth;
			got_ms <= 1'b1;
		end
		if (x1_edsv) begin
			cap_1x <= x1_sdepth;
			got_1x <= 1'b1;
		end
	end

	task wr_st(input [8:0] idx, input [31:0] val);
		begin
			@(negedge clk); st_we = 1'b1; st_idx = idx; st_wdata = val;
			@(posedge clk);
			@(negedge clk); st_we = 1'b0;
		end
	endtask

	task run_case(
		input [31:0] z_a, input [31:0] z_b, input [31:0] z_c,
		input [511:0] exp_ms, input [511:0] exp_1x, input [255:0] label
	);
		integer to;
		begin
			got_ms = 1'b0;
			got_1x = 1'b0;
			t_tri = 768'd0;
			t_tri[352 + 0  +: 32] = z_a;
			t_tri[352 + 32 +: 32] = z_b;
			t_tri[352 + 64 +: 32] = z_c;
			t_tri[352 + 160 +: 32] = 32'h3F80_0000;
			@(negedge clk); t_load = 1'b1;
			@(posedge clk);
			@(negedge clk); t_load = 1'b0;
			@(negedge clk); fq_valid = 1'b1; fq_end = 1'b0; fq_xy = {16'd2, 16'd2};
			to = 0;
			@(posedge clk); while ((!ms_fqr || !x1_fqr) && to < 200) begin @(posedge clk); to = to + 1; end
			@(negedge clk); fq_valid = 1'b0;
			to = 0;
			while ((!got_ms || !got_1x) && to < 300) begin @(posedge clk); to = to + 1; end
			@(posedge clk);
			@(negedge clk); fq_valid = 1'b1; fq_end = 1'b1;
			to = 0;
			@(posedge clk); while ((!ms_fqr || !x1_fqr) && to < 200) begin @(posedge clk); to = to + 1; end
			@(negedge clk); fq_valid = 1'b0;
			repeat (5) @(posedge clk);

			if (!got_ms || cap_ms !== exp_ms) begin
				$display("FAIL %0s ms: got=%h exp=%h", label, cap_ms, exp_ms);
				errs = errs + 1;
			end
			if (!got_1x || cap_1x !== exp_1x) begin
				$display("FAIL %0s 1x: got=%h exp=%h", label, cap_1x, exp_1x);
				errs = errs + 1;
			end
		end
	endtask

	/* The 1x instance's registers of the first quad's lanes. */
	reg [31:0] x1_r [0:63];
	reg x1_seen_go;
	always @(posedge clk) begin
		if (x1_we && x1_lane[4:2] == 3'd0 && x1_reg < 6'd16)
			x1_r[{x1_reg[3:0], x1_lane[1:0]}] <= x1_data;
		if (x1_go)
			x1_seen_go <= 1'b1;
	end

	task run_centroid;
		integer to, k;
		begin
			for (k = 0; k < 64; k = k + 1)
				x1_r[k] = 32'hDEADBEEF;
			x1_seen_go = 1'b0;
			t_tri = 768'd0;
			t_tri[352 + 0  +: 32] = 32'h3D80_0000;
			t_tri[352 + 160 +: 32] = 32'h3F80_0000;
			t_tri[352 + 192 +: 32] = 32'h3D80_0000;
			t_tri[352 + 320 +: 32] = 32'h3D80_0000;
			@(negedge clk); t_load = 1'b1;
			@(negedge clk); t_load = 1'b0;
			fq_scov = 16'h1111;
			@(negedge clk); fq_valid = 1'b1; fq_end = 1'b0;
			to = 0;
			@(posedge clk); while (!x1_fqr && to < 200) begin @(posedge clk); to = to + 1; end
			@(negedge clk); fq_end = 1'b1;
			to = 0;
			@(posedge clk); while (!x1_fqr && to < 200) begin @(posedge clk); to = to + 1; end
			@(negedge clk); fq_valid = 1'b0;
			to = 0;
			while (!x1_seen_go && to < 2000) begin @(posedge clk); to = to + 1; end
			for (k = 0; k < 12; k = k + 1)
				if (!x1_seen_go || x1_r[28 + k] !== x1_r[k] || x1_r[k] === 32'hDEADBEEF) begin
					$display("FAIL centroid 1x: r%0d lane %0d got=%h exp=%h go %b", 7 + k / 4, k % 4,
						x1_r[28 + k], x1_r[k], x1_seen_go);
					errs = errs + 1;
				end
		end
	endtask

	/* The 4x instance: r3 of lane 0 of each quad, and the sample offsets. */
	reg [31:0] ms_z [0:7];
	reg [31:0] ms_d [0:3];
	reg ms_seen_go;
	always @(posedge clk) begin
		if (ms_we && ms_reg == 6'd3 && ms_lane[1:0] == 2'd0)
			ms_z[ms_lane[4:2]] <= ms_data;
		if (ms_pw_we && ms_pw_addr[11:2] == 10'h3FE)
			ms_d[ms_pw_addr[1:0]] <= ms_pw_data;
		if (ms_go)
			ms_seen_go <= 1'b1;
	end

	/* z = x / 8 + 1/2.  The depth of a sample is r3 + its offset: r3 is the
	 * center's with offsets, or with sample shading the sample's without. */
	task run_late(input shading, input [255:0] label);
		integer to, k;
		reg [31:0] want;
		begin
			for (k = 0; k < 8; k = k + 1)
				ms_z[k] = 32'hDEADBEEF;
			for (k = 0; k < 4; k = k + 1)
				ms_d[k] = 32'hDEADBEEF;
			ms_seen_go = 1'b0;
			t_tri = 768'd0;
			t_tri[352 + 0  +: 32] = 32'h3E00_0000;
			t_tri[352 + 64 +: 32] = 32'h3F00_0000;
			t_tri[352 + 160 +: 32] = 32'h3F80_0000;
			fq_scov = 16'hFFFF;
			fq_xy = 32'd0;
			@(negedge clk); t_load = 1'b1;
			@(negedge clk); t_load = 1'b0;
			@(negedge clk); fq_valid = 1'b1; fq_end = 1'b0;
			to = 0;
			@(posedge clk); while (!ms_fqr && to < 2000) begin @(posedge clk); to = to + 1; end
			@(negedge clk); fq_end = 1'b1;
			to = 0;
			@(posedge clk); while (!ms_fqr && to < 2000) begin @(posedge clk); to = to + 1; end
			@(negedge clk); fq_valid = 1'b0;
			to = 0;
			while (!ms_seen_go && to < 2000) begin @(posedge clk); to = to + 1; end
			repeat (5) @(posedge clk);
			for (k = 0; k < 4; k = k + 1) begin
				/* (x - 1/2) / 8 = -1/64, 3/64, -3/64, 1/64 */
				case (k)
				0: want = shading ? 32'h3EF8_0000 : 32'hBC80_0000;
				1: want = shading ? 32'h3F0C_0000 : 32'h3D40_0000;
				2: want = shading ? 32'h3EE8_0000 : 32'hBD40_0000;
				default: want = shading ? 32'h3F04_0000 : 32'h3C80_0000;
				endcase
				if (!ms_seen_go || ms_z[shading ? k : 0] !== (shading ? want : 32'h3F00_0000) ||
				    ms_d[k] !== (shading ? 32'd0 : want)) begin
					$display("FAIL %0s: sample %0d r3=%h offset=%h go %b", label, k,
						ms_z[shading ? k : 0], ms_d[k], ms_seen_go);
					errs = errs + 1;
				end
			end
		end
	endtask

	reg [511:0] exp_ms_w, exp_1x_w;

	initial begin
		#35 rst_n = 1'b1;
		repeat (3) @(posedge clk);

		wr_st(9'h02C, 32'd1);
		wr_st(9'h059, 32'd1);
		wr_st(9'h05E, 32'd2);

		/* Case 1: vzs=+0.5, vzo=+0.25 -> [0.25, 0.75] */
		wr_st(9'h054, 32'h3F00_0000);
		wr_st(9'h055, 32'h3E80_0000);
		repeat (10) @(posedge clk);
		exp_ms_w = {
			32'h3F40_0000, 32'h3F40_0000, 32'h3F40_0000, 32'h3F40_0000,
			32'h3F3D_0000, 32'h3F33_0000, 32'h3F3D_0000, 32'h3F33_0000,
			32'h3F40_0000, 32'h3F3B_0000, 32'h3F40_0000, 32'h3F3B_0000,
			32'h3F35_0000, 32'h3F2B_0000, 32'h3F35_0000, 32'h3F2B_0000
		};
		exp_1x_w = {
			32'd0, 32'd0, 32'd0, 32'h3F40_0000,
			32'd0, 32'd0, 32'd0, 32'h3F38_0000,
			32'd0, 32'd0, 32'd0, 32'h3F40_0000,
			32'd0, 32'd0, 32'd0, 32'h3F30_0000
		};
		run_case(32'h3D80_0000, 32'h3D00_0000, 32'h3F00_0000, exp_ms_w, exp_1x_w, "pos_vzs");

		/* Case 2: vzs=-0.5, vzo=+0.875 -> [0.375, 0.875] */
		wr_st(9'h054, 32'hBF00_0000);
		wr_st(9'h055, 32'h3F60_0000);
		repeat (10) @(posedge clk);
		exp_ms_w = {
			32'h3F4E_0000, 32'h3F42_0000, 32'h3F5E_0000, 32'h3F52_0000,
			32'h3F2E_0000, 32'h3F22_0000, 32'h3F3E_0000, 32'h3F32_0000,
			32'h3F5E_0000, 32'h3F52_0000, 32'h3F60_0000, 32'h3F60_0000,
			32'h3F3E_0000, 32'h3F32_0000, 32'h3F4E_0000, 32'h3F42_0000
		};
		exp_1x_w = {
			32'd0, 32'd0, 32'd0, 32'h3F50_0000,
			32'd0, 32'd0, 32'd0, 32'h3F30_0000,
			32'd0, 32'd0, 32'd0, 32'h3F60_0000,
			32'd0, 32'd0, 32'd0, 32'h3F40_0000
		};
		run_case(32'h3E00_0000, 32'hBD80_0000, 32'h3F20_0000, exp_ms_w, exp_1x_w, "neg_vzs");

		/* Case 3: vzs=+0.25, vzo=+0.125 -> [0.125, 0.375] */
		wr_st(9'h054, 32'h3E80_0000);
		wr_st(9'h055, 32'h3E00_0000);
		repeat (10) @(posedge clk);
		exp_ms_w = {
			32'h3EC0_0000, 32'h3EC0_0000, 32'h3EC0_0000, 32'h3EC0_0000,
			32'h3EC0_0000, 32'h3EBF_0000, 32'h3EC0_0000, 32'h3EB9_0000,
			32'h3EBF_0000, 32'h3EB7_0000, 32'h3EB9_0000, 32'h3EB1_0000,
			32'h3EB7_0000, 32'h3EAF_0000, 32'h3EB1_0000, 32'h3EA9_0000
		};
		exp_1x_w = {
			32'd0, 32'd0, 32'd0, 32'h3EC0_0000,
			32'd0, 32'd0, 32'd0, 32'h3EC0_0000,
			32'd0, 32'd0, 32'd0, 32'h3EB8_0000,
			32'd0, 32'd0, 32'd0, 32'h3EB0_0000
		};
		run_case(32'h3C80_0000, 32'h3D00_0000, 32'h3E80_0000, exp_ms_w, exp_1x_w, "small_range");

		/* One sample with fs_centroid: r7-r9 are written and equal r0-r2. */
		wr_st(9'h02C, 32'd0);
		wr_st(9'h05E, 32'h10);
		repeat (10) @(posedge clk);
		run_centroid;

		wr_st(9'h05E, 32'h02);
		repeat (10) @(posedge clk);
		run_late(1'b0, "late 4x");
		wr_st(9'h05E, 32'h22);
		repeat (10) @(posedge clk);
		run_late(1'b1, "late 4x sample shading");

		if (errs == 0)
			$display("PASS atg_rx_frag_eds");
		else
			$display("FAIL atg_rx_frag_eds (errs=%0d)", errs);
		$finish;
	end
endmodule

`default_nettype wire
