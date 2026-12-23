`timescale 1ns / 1ps
`default_nettype none

module tb_dc_crtc_eval;
	reg clk;
	reg rst_n;
	reg [11:0] h;
	reg [11:0] v;
	reg [97:0] cfg;
	wire [4:0] out;

	atg_dc_crtc_eval_core dut (
		.clk(clk),
		.rst_n(rst_n),
		.h(h),
		.v(v),
		.cfg(cfg),
		.out(out)
	);

	initial clk = 1'b0;
	always #5 clk = ~clk;

	function [97:0] pack_cfg;
		input [11:0] h_active;
		input [11:0] h_fp;
		input [11:0] h_sync;
		input [11:0] h_bp;
		input [11:0] v_active;
		input [11:0] v_fp;
		input [11:0] v_sync;
		input [11:0] v_bp;
		input        hsync_pol;
		input        vsync_pol;
		begin
			pack_cfg = {
				h_active, h_fp, h_sync, h_bp,
				v_active, v_fp, v_sync, v_bp,
				hsync_pol, vsync_pol
			};
		end
	endfunction

	integer errors;
	integer tests;

	task check_pt;
		input [11:0] test_h;
		input [11:0] test_v;
		input [97:0] test_cfg;
		input [4:0]  expected;
		begin
			@(negedge clk);
			h = test_h;
			v = test_v;
			cfg = test_cfg;
			// 3-cycle pipeline latency (input flop -> stage1 flop -> output flop)
			repeat (3) @(posedge clk);
			#1;
			if (out !== expected) begin
				$display("FAIL: h=%0d v=%0d got=%b expected=%b", test_h, test_v, out, expected);
				errors = errors + 1;
			end
			tests = tests + 1;
		end
	endtask

	reg [97:0] vga_cfg;
	reg [97:0] pos_cfg;

	initial begin
		errors = 0;
		tests = 0;
		rst_n = 1'b0;
		h = 12'd0;
		v = 12'd0;
		vga_cfg = pack_cfg(12'd640, 12'd16, 12'd96, 12'd48, 12'd480, 12'd10, 12'd2, 12'd33, 1'b0, 1'b0);
		pos_cfg = pack_cfg(12'd640, 12'd16, 12'd96, 12'd48, 12'd480, 12'd10, 12'd2, 12'd33, 1'b1, 1'b1);
		cfg = vga_cfg;
		repeat (4) @(negedge clk);
		rst_n = 1'b1;

		// out = {de, hs, vs, vsync_start, frame_wrap}
		// Active pixel (0, 0), neg polarity => de=1, hs=1, vs=1, vsync_start=0, frame_wrap=0
		check_pt(12'd0,   12'd0,   vga_cfg, 5'b11100);
		// Last active pixel (639, 479)
		check_pt(12'd639, 12'd479, vga_cfg, 5'b11100);
		// HSYNC start (656, 0) neg pol => de=0, hs=0, vs=1
		check_pt(12'd656, 12'd0,   vga_cfg, 5'b00100);
		// HSYNC end (752, 0) neg pol => de=0, hs=1, vs=1
		check_pt(12'd752, 12'd0,   vga_cfg, 5'b01100);
		// VSYNC start (0, 490) neg pol => de=0, hs=1, vs=0, vsync_start=1
		check_pt(12'd0,   12'd490, vga_cfg, 5'b01010);
		// Frame wrap (799, 524) neg pol => de=0, hs=1, vs=1, vsync_start=0, frame_wrap=1
		check_pt(12'd799, 12'd524, vga_cfg, 5'b01101);
		// Positive polarity inside both syncs (660, 491) => de=0, hs=1, vs=1
		check_pt(12'd660, 12'd491, pos_cfg, 5'b01100);
		// Positive polarity active (100, 100) => de=1, hs=0, vs=0
		check_pt(12'd100, 12'd100, pos_cfg, 5'b10000);

		if (errors == 0) begin
			$display("PASS: tb_dc_crtc_eval (%0d tests, 0 errors)", tests);
		end else begin
			$display("FAIL: tb_dc_crtc_eval (%0d tests, %0d errors)", tests, errors);
			$fatal(1);
		end
		$finish;
	end
endmodule
`default_nettype wire
