`timescale 1ns / 1ps
`default_nettype none

module atg_rop_wb_nonidle_tb;
	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg d_valid = 1'b0;
	reg [31:0] d_xy = 32'd0;
	reg [3:0] d_mask = 4'd0;
	reg [511:0] d_color = 512'd0;
	wire d_ready, b_valid, b_rvalid, busy;
	wire [511:0] b_src;
	wire [127:0] b_dst, b_pix;
	wire [3:0] b_mask;
	wire [2:0] b_rt;
	wire req_valid, req_ready, req_write, rsp_valid, rsp_write, rsp_error;
	wire [26:0] req_line;
	wire [31:0] req_be;
	wire [255:0] req_wdata, rsp_rdata;
	wire [7:0] req_tag, rsp_tag;

	atg_rop_wb dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.d_valid(d_valid), .d_ready(d_ready), .d_xy(d_xy),
		.d_smask({3'd0, d_mask[3], 3'd0, d_mask[2], 3'd0, d_mask[1], 3'd0, d_mask[0]}),
		.d_color(d_color), .d_src1(512'd0), .d_rt(3'd0), .d_layer(12'd0), .d_nocol(1'b0),
		.b_valid(b_valid), .b_src(b_src), .b_dst(b_dst), .b_mask(b_mask), .b_rt(b_rt),
		.b_rvalid(b_rvalid), .b_pix(b_pix), .busy(busy),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error)
	);

	atg_rop_blend #(.DST_LATE(1)) blend (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.b_valid(b_valid), .b_src(b_src), .b_src1(512'd0), .b_has_src1(1'b0),
		.b_dst(b_dst), .b_mask(b_mask), .b_rt(b_rt),
		.b_rvalid(b_rvalid), .b_pix(b_pix)
	);

	amb_mem #(.MEM_WORDS(8192), .SEED(7)) mem (
		.clk(clk), .rst_n(rst_n),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(rsp_write), .rsp_tag(rsp_tag),
		.rsp_rdata(rsp_rdata), .rsp_error(rsp_error)
	);

	/* Board-config instance (64B line, MRT=1, MSAA=0, FBLEND=0, PACK=0) */
	reg ku_st_we = 1'b0;
	reg [8:0] ku_st_idx = 9'd0;
	reg [31:0] ku_st_wdata = 32'd0;
	reg ku_d_valid = 1'b0;
	reg [31:0] ku_d_xy = 32'd0;
	reg [3:0] ku_d_mask = 4'd0;
	reg [511:0] ku_d_color = 512'd0;
	wire ku_d_ready, ku_b_valid, ku_b_rvalid, ku_busy;
	wire [511:0] ku_b_src;
	wire [127:0] ku_b_dst, ku_b_pix;
	wire [3:0] ku_b_mask;
	wire [2:0] ku_b_rt;
	wire ku_req_valid, ku_req_ready, ku_req_write, ku_rsp_valid, ku_rsp_write, ku_rsp_error;
	wire [25:0] ku_req_line;
	wire [63:0] ku_req_be;
	wire [511:0] ku_req_wdata, ku_rsp_rdata;
	wire [7:0] ku_req_tag, ku_rsp_tag;

	atg_rop_wb #(
		.LINE_BYTES(64), .LINE_SHIFT(6), .MRT_COUNT(1),
		.ENABLE_MSAA(0), .ENABLE_FBLEND(0), .ENABLE_PACK(0), .ENABLE_RGB565(0)
	) dut_ku (
		.clk(clk), .rst_n(rst_n), .sess_abort(1'b0),
		.st_we(ku_st_we), .st_idx(ku_st_idx), .st_wdata(ku_st_wdata),
		.d_valid(ku_d_valid), .d_ready(ku_d_ready), .d_xy(ku_d_xy),
		.d_smask({3'd0, ku_d_mask[3], 3'd0, ku_d_mask[2], 3'd0, ku_d_mask[1], 3'd0, ku_d_mask[0]}),
		.d_color(ku_d_color), .d_src1(512'd0), .d_rt(3'd0), .d_layer(12'd0), .d_nocol(1'b0),
		.b_valid(ku_b_valid), .b_src(ku_b_src), .b_dst(ku_b_dst), .b_mask(ku_b_mask), .b_rt(ku_b_rt),
		.b_rvalid(ku_b_rvalid), .b_pix(ku_b_pix), .busy(ku_busy),
		.req_valid(ku_req_valid), .req_ready(ku_req_ready), .req_write(ku_req_write),
		.req_line(ku_req_line), .req_be(ku_req_be), .req_wdata(ku_req_wdata), .req_tag(ku_req_tag),
		.rsp_valid(ku_rsp_valid), .rsp_write(ku_rsp_write), .rsp_tag(ku_rsp_tag),
		.rsp_rdata(ku_rsp_rdata), .rsp_error(ku_rsp_error)
	);

	atg_rop_blend #(.MRT_COUNT(1), .DST_LATE(1), .ENABLE_RGB565(0)) blend_ku (
		.clk(clk), .rst_n(rst_n), .st_we(ku_st_we), .st_idx(ku_st_idx), .st_wdata(ku_st_wdata),
		.b_valid(ku_b_valid), .b_src(ku_b_src), .b_src1(512'd0), .b_has_src1(1'b0),
		.b_dst(ku_b_dst), .b_mask(ku_b_mask), .b_rt(ku_b_rt),
		.b_rvalid(ku_b_rvalid), .b_pix(ku_b_pix)
	);

	amb_mem #(.LINE_BYTES(64), .LINE_SHIFT(6), .MEM_WORDS(8192), .SEED(13)) mem_ku (
		.clk(clk), .rst_n(rst_n),
		.req_valid(ku_req_valid), .req_ready(ku_req_ready), .req_write(ku_req_write),
		.req_line(ku_req_line), .req_be(ku_req_be), .req_wdata(ku_req_wdata), .req_tag(ku_req_tag),
		.rsp_valid(ku_rsp_valid), .rsp_write(ku_rsp_write), .rsp_tag(ku_rsp_tag),
		.rsp_rdata(ku_rsp_rdata), .rsp_error(ku_rsp_error)
	);

	localparam [31:0] RT_BASE = 32'h2000;
	localparam [31:0] STRIDE  = 32'h0080; /* 32 pixels * 4B = 128B */
	localparam [31:0] BG_PIX  = 32'hFF302010;
	localparam [31:0] F_ZERO  = 32'h00000000;
	localparam [31:0] F_ONE   = 32'h3F800000;

	/* Pack 4 identical RGBA fp32 pixels into 512b quad color */
	function [511:0] pack_quad;
		input [31:0] r, g, b, a;
		reg [127:0] p;
		begin
			p = {a, b, g, r};
			pack_quad = {p, p, p, p};
		end
	endfunction

	task st_put;
		input [8:0] idx;
		input [31:0] val;
		begin
			st_we <= 1'b1;
			st_idx <= idx;
			st_wdata <= val;
			@(posedge clk);
			st_we <= 1'b0;
		end
	endtask

	task wait_idle;
		integer t;
		begin
			t = 0;
			@(posedge clk);
			while (busy && t < 5000) begin
				@(posedge clk);
				t = t + 1;
			end
			if (busy) begin
				$display("FAIL atg_rop_wb_nonidle: drain timeout");
				$fatal(1);
			end
		end
	endtask

	task send_quad;
		input [15:0] x;
		input [15:0] y;
		input [3:0] mask;
		input [511:0] col;
		begin
			d_valid <= 1'b1;
			d_xy <= {y, x};
			d_mask <= mask;
			d_color <= col;
			@(posedge clk);
			while (!d_ready)
				@(posedge clk);
			d_valid <= 1'b0;
		end
	endtask

	task ku_st_put;
		input [8:0] idx;
		input [31:0] val;
		begin
			ku_st_we <= 1'b1;
			ku_st_idx <= idx;
			ku_st_wdata <= val;
			@(posedge clk);
			ku_st_we <= 1'b0;
		end
	endtask

	task ku_wait_idle;
		integer t;
		begin
			t = 0;
			@(posedge clk);
			while (ku_busy && t < 5000) begin
				@(posedge clk);
				t = t + 1;
			end
			if (ku_busy) begin
				$display("FAIL atg_rop_wb_nonidle.ku_cfg: drain timeout");
				$fatal(1);
			end
		end
	endtask

	task ku_send_quad;
		input [15:0] x;
		input [15:0] y;
		input [3:0] mask;
		input [511:0] col;
		begin
			ku_d_valid <= 1'b1;
			ku_d_xy <= {y, x};
			ku_d_mask <= mask;
			ku_d_color <= col;
			@(posedge clk);
			while (!ku_d_ready)
				@(posedge clk);
			ku_d_valid <= 1'b0;
		end
	endtask

	integer mode, gap, px, err_mode, errors;
	reg [31:0] got0, got1, got2, got3;
	reg [31:0] exp_q1, exp_q2;

	initial begin
		errors = 0;
		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);

		st_put(9'h070, RT_BASE);
		st_put(9'h071, STRIDE);
		st_put(9'h07D, 32'h00000020); /* RGBA8 */
		st_put(9'h07B, 32'h00000000);

		/*
		 * mode 0: partial write mask (RGB only, wm=4'h7, bl=0)
		 * mode 1: source-over blend (wm=4'hF, bl=24'h0710ed, alpha=1.0)
		 * mode 2: opaque write (wm=4'hF, bl=0)
		 */
		for (mode = 0; mode < 3; mode = mode + 1) begin
			err_mode = 0;
			if (mode == 0) begin
				st_put(9'h07A, 32'h00000000);
				st_put(9'h07C, 32'h00000007);
				exp_q1 = 32'hFF0000FF; /* R=FF, G=00, B=00, A preserved from BG */
				exp_q2 = 32'hFFFF0000; /* R=00, G=00, B=FF, A preserved from BG */
			end else if (mode == 1) begin
				st_put(9'h07A, 32'h000710ED); /* source-over blend */
				st_put(9'h07C, 32'h0000000F);
				exp_q1 = 32'hFF0000FF;
				exp_q2 = 32'hFFFF0000;
			end else begin
				st_put(9'h07A, 32'h00000000);
				st_put(9'h07C, 32'h0000000F);
				exp_q1 = 32'hFF0000FF;
				exp_q2 = 32'hFFFF0000;
			end

			for (gap = 8; gap <= 14; gap = gap + 1) begin
				/* Clear rows 0..3 to BG_PIX */
				for (px = 0; px < 128; px = px + 1)
					mem.poke(RT_BASE + px * 4, BG_PIX);

				/* Prime cache on rows 0..1: full 2x2 quad at (0,0), red */
				send_quad(16'd0, 16'd0, 4'b1111, pack_quad(F_ONE, F_ZERO, F_ZERO, F_ONE));

				/* Wait until blend issue (b_valid), then wait 'gap' cycles (hits S_BWAIT/S_BCOMMIT -> S_IDLE) */
				while (!b_valid)
					@(posedge clk);
				repeat (gap) @(posedge clk);
				send_quad(16'd0, 16'd2, 4'b1111, pack_quad(F_ZERO, F_ZERO, F_ONE, F_ONE));

				wait_idle();

				got0 = mem.peek(RT_BASE + 0 * 4);
				got1 = mem.peek(RT_BASE + 1 * 4);
				got2 = mem.peek(RT_BASE + 64 * 4);
				got3 = mem.peek(RT_BASE + 65 * 4);

				if (got0 !== exp_q1 || got1 !== exp_q1 || got2 !== exp_q2 || got3 !== exp_q2) begin
					if (err_mode < 4)
						$display("FAIL mode=%0d gap=%0d: (0,0)=%08x (1,0)=%08x want=%08x | (0,2)=%08x (1,2)=%08x want=%08x",
							mode, gap, got0, got1, exp_q1, got2, got3, exp_q2);
					err_mode = err_mode + 1;
				end
			end

			if (err_mode == 0)
				$display("PASS atg_rop_wb_nonidle.mode%0d", mode);
			else
				$display("FAIL atg_rop_wb_nonidle.mode%0d mismatches=%0d", mode, err_mode);
			errors = errors + err_mode;
		end

		/* Board-config test on dut_ku: non-idle hit/miss + blend + MS_CTRL ignored */
		begin : blk_ku_cfg
			integer err_ku, ms_val;
			err_ku = 0;
			ku_st_put(9'h070, RT_BASE);
			ku_st_put(9'h071, STRIDE);
			ku_st_put(9'h07D, 32'h00000020); /* RGBA8 */
			ku_st_put(9'h07B, 32'h00000000);
			for (ms_val = 0; ms_val <= 2; ms_val = ms_val + 1) begin
				ku_st_put(9'h05E, ms_val);
				for (mode = 0; mode < 3; mode = mode + 1) begin
					if (mode == 0) begin
						ku_st_put(9'h07A, 32'h00000000);
						ku_st_put(9'h07C, 32'h00000007);
						exp_q1 = 32'hFF0000FF;
						exp_q2 = 32'hFFFF0000;
					end else if (mode == 1) begin
						ku_st_put(9'h07A, 32'h000710ED);
						ku_st_put(9'h07C, 32'h0000000F);
						exp_q1 = 32'hFF0000FF;
						exp_q2 = 32'hFFFF0000;
					end else begin
						ku_st_put(9'h07A, 32'h00000000);
						ku_st_put(9'h07C, 32'h0000000F);
						exp_q1 = 32'hFF0000FF;
						exp_q2 = 32'hFFFF0000;
					end
					for (px = 0; px < 128; px = px + 1)
						mem_ku.poke(RT_BASE + px * 4, BG_PIX);
					ku_send_quad(16'd0, 16'd0, 4'b1111, pack_quad(F_ONE, F_ZERO, F_ZERO, F_ONE));
					while (!ku_b_valid)
						@(posedge clk);
					repeat (10) @(posedge clk);
					ku_send_quad(16'd0, 16'd2, 4'b1111, pack_quad(F_ZERO, F_ZERO, F_ONE, F_ONE));
					ku_wait_idle();
					got0 = mem_ku.peek(RT_BASE + 0 * 4);
					got1 = mem_ku.peek(RT_BASE + 1 * 4);
					got2 = mem_ku.peek(RT_BASE + 64 * 4);
					got3 = mem_ku.peek(RT_BASE + 65 * 4);
					if (got0 !== exp_q1 || got1 !== exp_q1 || got2 !== exp_q2 || got3 !== exp_q2) begin
						if (err_ku < 4)
							$display("FAIL ku_cfg ms=%0d mode=%0d: %08x %08x want %08x | %08x %08x want %08x",
								ms_val, mode, got0, got1, exp_q1, got2, got3, exp_q2);
						err_ku = err_ku + 1;
					end
				end
			end

			/* Exercise all 4 board u8 formats (BGRA8, RG8, R8) + invalid 8'h00 drop on dut_ku */
			ku_st_put(9'h05E, 32'd0);
			ku_st_put(9'h07A, 32'h00000000);
			ku_st_put(9'h07C, 32'h0000000F);

			/* BGRA8 (8'h28): R=1.0(FF), G=0.5(80), B=0.0(00), A=1.0(FF) -> 32'hFFFF8000 */
			ku_st_put(9'h07D, 32'h00000028);
			for (px = 0; px < 128; px = px + 1)
				mem_ku.poke(RT_BASE + px * 4, BG_PIX);
			ku_send_quad(16'd0, 16'd0, 4'b1111, pack_quad(F_ONE, 32'h3F000000, F_ZERO, F_ONE));
			ku_wait_idle();
			if (mem_ku.peek(RT_BASE + 0) !== 32'hFFFF8000 || mem_ku.peek(RT_BASE + 4) !== 32'hFFFF8000) begin
				$display("FAIL ku_cfg BGRA8: %08x %08x", mem_ku.peek(RT_BASE + 0), mem_ku.peek(RT_BASE + 4));
				err_ku = err_ku + 1;
			end

			/* RG8 (8'h18): 2B/px, (0,0) and (1,0) share word 0 -> 32'h80FF80FF */
			ku_st_put(9'h07D, 32'h00000018);
			for (px = 0; px < 128; px = px + 1)
				mem_ku.poke(RT_BASE + px * 4, BG_PIX);
			ku_send_quad(16'd0, 16'd0, 4'b1111, pack_quad(F_ONE, 32'h3F000000, F_ZERO, F_ONE));
			ku_wait_idle();
			if (mem_ku.peek(RT_BASE + 0) !== 32'h80FF80FF) begin
				$display("FAIL ku_cfg RG8: %08x", mem_ku.peek(RT_BASE + 0));
				err_ku = err_ku + 1;
			end

			/* R8 (8'h10): 1B/px, (0,0) and (1,0) write bytes 0..1 of word 0 -> 32'hFF30FFFF */
			ku_st_put(9'h07D, 32'h00000010);
			for (px = 0; px < 128; px = px + 1)
				mem_ku.poke(RT_BASE + px * 4, BG_PIX);
			ku_send_quad(16'd0, 16'd0, 4'b1111, pack_quad(F_ONE, 32'h3F000000, F_ZERO, F_ONE));
			ku_wait_idle();
			if (mem_ku.peek(RT_BASE + 0) !== 32'hFF30FFFF) begin
				$display("FAIL ku_cfg R8: %08x", mem_ku.peek(RT_BASE + 0));
				err_ku = err_ku + 1;
			end

			/* Unsupported/empty format (8'h00): dropped, memory untouched */
			ku_st_put(9'h07D, 32'h00000000);
			for (px = 0; px < 128; px = px + 1)
				mem_ku.poke(RT_BASE + px * 4, BG_PIX);
			ku_send_quad(16'd0, 16'd0, 4'b1111, pack_quad(F_ONE, 32'h3F000000, F_ZERO, F_ONE));
			ku_wait_idle();
			if (mem_ku.peek(RT_BASE + 0) !== BG_PIX) begin
				$display("FAIL ku_cfg drop 8'h00: %08x", mem_ku.peek(RT_BASE + 0));
				err_ku = err_ku + 1;
			end

			if (err_ku == 0)
				$display("PASS atg_rop_wb_nonidle.ku_cfg");
			else
				$display("FAIL atg_rop_wb_nonidle.ku_cfg mismatches=%0d", err_ku);
			errors = errors + err_ku;
		end

		if (errors == 0) begin
			$display("PASS atg_rop_wb_nonidle");
			$finish;
		end else begin
			$display("FAIL atg_rop_wb_nonidle errors=%0d", errors);
			$fatal(1);
		end
	end

	initial begin
		#5000000;
		$display("FAIL atg_rop_wb_nonidle timeout");
		$fatal(1);
	end
endmodule

`default_nettype wire
