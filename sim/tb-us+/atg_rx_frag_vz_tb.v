/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_frag_vz_tb: verifies viewport depth range (zmin/zmax) tracking in
 * atg_rx_frag across back-to-back VIEWPORT+4/+5 writes (normal and reversed
 * depth ranges) and sess_abort pulses at 0..6 cycles after viewport writes.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_frag_vz_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg sess_abort = 1'b0;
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

	wire fqr, edsv;
	wire [511:0] sdepth;
	reg eds_rsp_v = 1'b0;
	always @(posedge clk)
		eds_rsp_v <= edsv;

	atg_rx_frag #(.ENABLE_MSAA(1), .ENABLE_EARLY_DS(1)) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.t_load(t_load), .t_tri(t_tri),
		.t_prim_id(32'd0), .t_layer(32'd0), .t_vp_idx(32'd0),
		.fq_valid(fq_valid), .fq_ready(fqr), .fq_xy(fq_xy),
		.fq_scov(fq_scov), .fq_ccov(fq_ccov), .fq_end(fq_end),
		.busy(),
		.pt_rd(), .pt_idx(), .pt_word(), .pt_rdata(32'd0),
		.pt_busy(), .c_pt_busy(1'b0),
		.fl_req(), .fl_gnt(1'b1), .fl_we(), .fl_reg(), .fl_lane(), .fl_data(),
		.fl_pw_we(), .fl_pw_addr(), .fl_pw_data(),
		.fl_go(), .fl_mask(), .fl_info(),
		.eds_req_valid(edsv), .eds_req_ready(1'b1), .eds_req_xy(),
		.eds_req_smask(), .eds_req_sdepth(sdepth), .eds_req_front(), .eds_req_layer(),
		.eds_rsp_valid(eds_rsp_v), .eds_rsp_smask(16'd0),
		.sq_req(), .sq_seq(16'd0)
	);

	integer errs = 0;

	task wr_st(input [8:0] idx, input [31:0] val);
		begin
			@(negedge clk); st_we = 1'b1; st_idx = idx; st_wdata = val;
			@(posedge clk);
			@(negedge clk); st_we = 1'b0;
		end
	endtask

	task wr_vp_b2b(input [31:0] vzs_v, input [31:0] vzo_v);
		begin
			@(negedge clk); st_we = 1'b1; st_idx = 9'h054; st_wdata = vzs_v;
			@(posedge clk);
			@(negedge clk); st_we = 1'b1; st_idx = 9'h055; st_wdata = vzo_v;
			@(posedge clk);
			@(negedge clk); st_we = 1'b0;
		end
	endtask

	task run_draw_and_check(input [31:0] exp_zmin, input [31:0] exp_zmax, input [255:0] label);
		integer to;
		reg [511:0] cap_sdepth;
		begin
			t_tri = 768'd0;
			t_tri[352 + 0  +: 32] = 32'h3F80_0000;
			t_tri[352 + 32 +: 32] = 32'h4000_0000;
			t_tri[352 + 64 +: 32] = 32'h42F6_0000;
			t_tri[352 + 160 +: 32] = 32'h3F80_0000;
			@(negedge clk); t_load = 1'b1;
			@(posedge clk);
			@(negedge clk); t_load = 1'b0;
			@(negedge clk); fq_valid = 1'b1; fq_end = 1'b0; fq_xy = {16'd4, 16'd4};
			to = 0;
			@(posedge clk); while (!fqr && to < 200) begin @(posedge clk); to = to + 1; end
			@(negedge clk); fq_valid = 1'b0;
			to = 0;
			while (!edsv && to < 300) begin @(posedge clk); to = to + 1; end
			if (!edsv) begin
				$display("FAIL %0s: timeout waiting for eds_req_valid", label);
				errs = errs + 1;
			end else begin
				cap_sdepth = sdepth;
				@(posedge clk);
				@(negedge clk); fq_valid = 1'b1; fq_end = 1'b1;
				to = 0;
				@(posedge clk); while (!fqr && to < 200) begin @(posedge clk); to = to + 1; end
				@(negedge clk); fq_valid = 1'b0;
				repeat (5) @(posedge clk);
				if (dut.zmin !== exp_zmin || dut.zmax !== exp_zmax) begin
					$display("FAIL %0s: zmin=%h zmax=%h exp=(%h,%h)",
						label, dut.zmin, dut.zmax, exp_zmin, exp_zmax);
					errs = errs + 1;
				end else if (cap_sdepth !== {16{exp_zmax}}) begin
					$display("FAIL %0s: sdepth[31:0]=%h exp=%h",
						label, cap_sdepth[31:0], exp_zmax);
					errs = errs + 1;
				end
			end
		end
	endtask

	integer d;

	initial begin
		#35 rst_n = 1'b1;
		repeat (3) @(posedge clk);

		wr_st(9'h02C, 32'd1);
		wr_st(9'h059, 32'd1);
		wr_st(9'h05E, 32'd2);

		/* Back-to-back VIEWPORT+4/+5 writes: normal and reversed ranges */
		wr_vp_b2b(32'h3F00_0000, 32'h3E80_0000);
		repeat (12) @(posedge clk);
		run_draw_and_check(32'h3E80_0000, 32'h3F40_0000, "b2b_norm_0.25_0.75");

		wr_vp_b2b(32'hBF00_0000, 32'h3F60_0000);
		repeat (12) @(posedge clk);
		run_draw_and_check(32'h3EC0_0000, 32'h3F60_0000, "b2b_rev_0.375_0.875");

		wr_vp_b2b(32'h3F00_0000, 32'h3E00_0000);
		repeat (12) @(posedge clk);
		run_draw_and_check(32'h3E00_0000, 32'h3F20_0000, "b2b_norm_0.125_0.625");

		/* sess_abort at 0..6 cycles after back-to-back writes */
		for (d = 0; d <= 6; d = d + 1) begin
			if (d[0] == 1'b0)
				wr_vp_b2b(32'h3F00_0000, 32'h3E80_0000);
			else
				wr_vp_b2b(32'hBF00_0000, 32'h3F60_0000);
			if (d > 0) repeat (d) @(posedge clk);
			@(negedge clk); sess_abort = 1'b1;
			repeat (2) @(posedge clk);
			@(negedge clk); sess_abort = 1'b0;
			repeat (12) @(posedge clk);
			if (d[0] == 1'b0)
				run_draw_and_check(32'h3E80_0000, 32'h3F40_0000, "abort_even_0.25_0.75");
			else
				run_draw_and_check(32'h3EC0_0000, 32'h3F60_0000, "abort_odd_0.375_0.875");
		end

		if (errs == 0)
			$display("PASS atg_rx_frag_vz");
		else
			$display("FAIL atg_rx_frag_vz (errs=%0d)", errs);
		$finish;
	end
endmodule

`default_nettype wire
