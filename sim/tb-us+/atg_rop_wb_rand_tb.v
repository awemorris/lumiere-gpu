`timescale 1ns / 1ps
`default_nettype none

module atg_rop_wb_rand_tb;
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

	amb_mem #(.MEM_WORDS(8192), .SEED(19)) mem (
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

	amb_mem #(.LINE_BYTES(64), .LINE_SHIFT(6), .MEM_WORDS(8192), .SEED(23)) mem_ku (
		.clk(clk), .rst_n(rst_n),
		.req_valid(ku_req_valid), .req_ready(ku_req_ready), .req_write(ku_req_write),
		.req_line(ku_req_line), .req_be(ku_req_be), .req_wdata(ku_req_wdata), .req_tag(ku_req_tag),
		.rsp_valid(ku_rsp_valid), .rsp_write(ku_rsp_write), .rsp_tag(ku_rsp_tag),
		.rsp_rdata(ku_rsp_rdata), .rsp_error(ku_rsp_error)
	);

	localparam [31:0] RT_BASE = 32'h2000;
	localparam [31:0] STRIDE  = 32'h0080; /* 32 pixels * 4B = 128B */
	localparam [31:0] F_ZERO  = 32'h00000000;
	localparam [31:0] F_ONE   = 32'h3F800000;

	/* Exact fp32 value for byte 0x00 or 0xFF */
	function [31:0] bit_to_fp32;
		input b;
		begin
			bit_to_fp32 = b ? F_ONE : F_ZERO;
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
			while (busy && t < 10000) begin
				@(posedge clk);
				t = t + 1;
			end
			if (busy) begin
				$display("FAIL atg_rop_wb_rand: drain timeout");
				$fatal(1);
			end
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
			while (ku_busy && t < 10000) begin
				@(posedge clk);
				t = t + 1;
			end
			if (ku_busy) begin
				$display("FAIL atg_rop_wb_rand.ku_cfg: drain timeout");
				$fatal(1);
			end
		end
	endtask

	reg [31:0] ref_fb [0:511];
	integer seed, run, q, i, p, px, py, idx, gap, err_run, errors;
	reg [3:0] wm;
	reg blend_en;
	reg [15:0] qx, qy;
	reg [3:0] qm;
	reg [511:0] qcol;
	reg [31:0] rval, old_p, new_p, got_p;
	reg r_b, g_b, b_b, a_b;

	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 32'h1357_2468;
		errors = 0;

		repeat (3) @(posedge clk);
		rst_n <= 1'b1;
		@(posedge clk);

		st_put(9'h070, RT_BASE);
		st_put(9'h071, STRIDE);
		st_put(9'h07D, 32'h00000020); /* RGBA8 */
		st_put(9'h07B, 32'h00000000);
		ku_st_put(9'h070, RT_BASE);
		ku_st_put(9'h071, STRIDE);
		ku_st_put(9'h07D, 32'h00000020); /* RGBA8 */
		ku_st_put(9'h07B, 32'h00000000);

		/*
		 * run 0: plain write (wm=4'hF, blend=0)
		 * run 1: partial write mask RGB (wm=4'h7, blend=0)
		 * run 2: partial write mask RBA (wm=4'hD, blend=0)
		 * run 3: source-over blend (wm=4'hF, bl=24'h0710ed, alpha in {0.0, 1.0})
		 * run 4: source-over blend + partial write mask (wm=4'h7, bl=24'h0710ed, alpha in {0.0, 1.0})
		 */
		for (run = 0; run < 5; run = run + 1) begin
			err_run = 0;
			case (run)
			0: begin wm = 4'hF; blend_en = 1'b0; end
			1: begin wm = 4'h7; blend_en = 1'b0; end
			2: begin wm = 4'hD; blend_en = 1'b0; end
			3: begin wm = 4'hF; blend_en = 1'b1; end
			default: begin wm = 4'h7; blend_en = 1'b1; end
			endcase

			st_put(9'h07A, blend_en ? 32'h000710ED : 32'h00000000);
			st_put(9'h07C, {28'd0, wm});
			ku_st_put(9'h07A, blend_en ? 32'h000710ED : 32'h00000000);
			ku_st_put(9'h07C, {28'd0, wm});

			/* Initialize 32x16 framebuffer */
			for (i = 0; i < 512; i = i + 1) begin
				rval = $random(seed);
				ref_fb[i] = rval;
				mem.poke(RT_BASE + i * 4, rval);
				mem_ku.poke(RT_BASE + i * 4, rval);
			end

			for (q = 0; q < 40; q = q + 1) begin
				rval = $random(seed);
				qx = {11'd0, rval[3:0], 1'b0}; /* even X in [0..30] */
				qy = {12'd0, rval[6:4], 1'b0}; /* even Y in [0..14] */
				qm = (rval[11] || rval[12]) ? 4'b1111 : rval[10:7];
				if (qm == 4'd0)
					qm = 4'b1111;

				qcol = 512'd0;
				for (p = 0; p < 4; p = p + 1) begin
					rval = $random(seed);
					r_b = rval[0];
					g_b = rval[1];
					b_b = rval[2];
					a_b = blend_en ? rval[3] : rval[4];
					qcol[p*128 + 0  +: 32] = bit_to_fp32(r_b);
					qcol[p*128 + 32 +: 32] = bit_to_fp32(g_b);
					qcol[p*128 + 64 +: 32] = bit_to_fp32(b_b);
					qcol[p*128 + 96 +: 32] = bit_to_fp32(a_b);

					if (qm[p]) begin
						px = qx + (p & 1);
						py = qy + ((p >> 1) & 1);
						idx = py * 32 + px;
						old_p = ref_fb[idx];
						if (blend_en && !a_b) begin
							new_p = old_p;
						end else begin
							new_p[7:0]   = wm[0] ? (r_b ? 8'hFF : 8'h00) : old_p[7:0];
							new_p[15:8]  = wm[1] ? (g_b ? 8'hFF : 8'h00) : old_p[15:8];
							new_p[23:16] = wm[2] ? (b_b ? 8'hFF : 8'h00) : old_p[23:16];
							new_p[31:24] = wm[3] ? (a_b ? 8'hFF : 8'h00) : old_p[31:24];
						end
						ref_fb[idx] = new_p;
					end
				end

				d_valid <= 1'b1;
				d_xy <= {qy, qx};
				d_mask <= qm;
				d_color <= qcol;
				@(posedge clk);
				while (!d_ready)
					@(posedge clk);
				d_valid <= 1'b0;

				ku_d_valid <= 1'b1;
				ku_d_xy <= {qy, qx};
				ku_d_mask <= qm;
				ku_d_color <= qcol;
				@(posedge clk);
				while (!ku_d_ready)
					@(posedge clk);
				ku_d_valid <= 1'b0;

				rval = $random(seed);
				if (rval[8] || rval[9]) begin
					gap = 0;
					while (!b_valid && !ku_b_valid && gap < 120) begin
						@(posedge clk);
						gap = gap + 1;
					end
					repeat (9 + rval[0]) @(posedge clk);
				end else begin
					gap = rval[4:0];
					repeat (gap) @(posedge clk);
				end
			end

			wait_idle();
			ku_wait_idle();

			for (i = 0; i < 512; i = i + 1) begin
				got_p = mem.peek(RT_BASE + i * 4);
				if (got_p !== ref_fb[i]) begin
					if (err_run < 6)
						$display("FAIL run=%0d pix=(%0d,%0d): got=%08x want=%08x",
							run, i & 31, i >> 5, got_p, ref_fb[i]);
					err_run = err_run + 1;
				end
				got_p = mem_ku.peek(RT_BASE + i * 4);
				if (got_p !== ref_fb[i]) begin
					if (err_run < 6)
						$display("FAIL ku_cfg run=%0d pix=(%0d,%0d): got=%08x want=%08x",
							run, i & 31, i >> 5, got_p, ref_fb[i]);
					err_run = err_run + 1;
				end
			end

			if (err_run == 0)
				$display("PASS atg_rop_wb_rand.run%0d", run);
			else
				$display("FAIL atg_rop_wb_rand.run%0d mismatches=%0d", run, err_run);
			errors = errors + err_run;
		end

		if (errors == 0) begin
			$display("PASS atg_rop_wb_rand");
			$finish;
		end else begin
			$display("FAIL atg_rop_wb_rand errors=%0d", errors);
			$fatal(1);
		end
	end

	initial begin
		#20000000;
		$display("FAIL atg_rop_wb_rand timeout");
		$fatal(1);
	end
endmodule

`default_nettype wire
