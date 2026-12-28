/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rx_abort_tb: asserts sess_abort at every stage of atg_rx_frag (FIFO
 * fill, DZ, BARYC, BARY, result RAM write, WS_ALLOC, WS_RUN COPY+WR, WS_GO,
 * Early-DS), checks that all valid/reservation counters return to 0 and all
 * outputs go idle, then runs a full multi-warp draw and verifies exact output.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rx_abort_tb;
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg sel = 1'b0; /* 0: ENABLE_MSAA=1, 1: ENABLE_MSAA=0 */
	reg sess_abort = 1'b0;
	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg t_load = 1'b0;
	reg [767:0] t_tri = 768'd0;
	reg fq_valid = 1'b0;
	reg [31:0] fq_xy = 32'd0;
	reg [15:0] fq_scov = 16'd0;
	reg [3:0] fq_ccov = 4'd0;
	reg fq_end = 1'b0;
	reg fl_gnt = 1'b0;
	reg [31:0] pt_rdata = 32'd0;
	reg [15:0] seq = 16'd1;
	reg eds_req_ready = 1'b0;
	reg eds_rsp_valid = 1'b0;
	reg [15:0] eds_rsp_smask = 16'd0;

	wire [1:0] fq_ready_o, busy_o, pt_rd_o, pt_busy_o;
	wire [1:0] fl_req_o, fl_we_o, fl_pw_we_o, fl_go_o, sq_req_o, eds_req_valid_o;
	wire [7:0] pt_idx_o [0:1];
	wire [6:0] pt_word_o [0:1];
	wire [5:0] fl_reg_o [0:1];
	wire [4:0] fl_lane_o [0:1];
	wire [31:0] fl_data_o [0:1], fl_pw_data_o [0:1], fl_mask_o [0:1];
	wire [11:0] fl_pw_addr_o [0:1];
	wire [95:0] fl_info_o [0:1];

	atg_rx_frag #(.ENABLE_MSAA(1), .ENABLE_EARLY_DS(1)) dut_ms (
		.clk(clk), .rst_n(rst_n),
		.st_we(st_we && !sel), .st_idx(st_idx), .st_wdata(st_wdata),
		.sess_abort(sess_abort && !sel),
		.t_load(t_load && !sel), .t_tri(t_tri),
		.t_prim_id(32'h000000A5), .t_layer(32'd3), .t_vp_idx(32'd1),
		.fq_valid(fq_valid && !sel), .fq_ready(fq_ready_o[0]),
		.fq_xy(fq_xy), .fq_scov(fq_scov), .fq_ccov(fq_ccov), .fq_end(fq_end),
		.busy(busy_o[0]),
		.pt_rd(pt_rd_o[0]), .pt_idx(pt_idx_o[0]), .pt_word(pt_word_o[0]), .pt_rdata(pt_rdata),
		.pt_busy(pt_busy_o[0]), .c_pt_busy(1'b0),
		.fl_req(fl_req_o[0]), .fl_gnt(fl_gnt && !sel),
		.fl_we(fl_we_o[0]), .fl_reg(fl_reg_o[0]), .fl_lane(fl_lane_o[0]), .fl_data(fl_data_o[0]),
		.fl_pw_we(fl_pw_we_o[0]), .fl_pw_addr(fl_pw_addr_o[0]), .fl_pw_data(fl_pw_data_o[0]),
		.fl_go(fl_go_o[0]), .fl_mask(fl_mask_o[0]), .fl_info(fl_info_o[0]),
		.eds_req_valid(eds_req_valid_o[0]), .eds_req_ready(eds_req_ready && !sel),
		.eds_req_xy(), .eds_req_smask(), .eds_req_sdepth(), .eds_req_front(), .eds_req_layer(),
		.eds_rsp_valid(eds_rsp_valid && !sel), .eds_rsp_smask(eds_rsp_smask),
		.sq_req(sq_req_o[0]), .sq_seq(seq)
	);

	atg_rx_frag #(.ENABLE_MSAA(0), .ENABLE_EARLY_DS(1)) dut_1x (
		.clk(clk), .rst_n(rst_n),
		.st_we(st_we && sel), .st_idx(st_idx), .st_wdata(st_wdata),
		.sess_abort(sess_abort && sel),
		.t_load(t_load && sel), .t_tri(t_tri),
		.t_prim_id(32'h000000A5), .t_layer(32'd3), .t_vp_idx(32'd1),
		.fq_valid(fq_valid && sel), .fq_ready(fq_ready_o[1]),
		.fq_xy(fq_xy), .fq_scov(fq_scov), .fq_ccov(fq_ccov), .fq_end(fq_end),
		.busy(busy_o[1]),
		.pt_rd(pt_rd_o[1]), .pt_idx(pt_idx_o[1]), .pt_word(pt_word_o[1]), .pt_rdata(pt_rdata),
		.pt_busy(pt_busy_o[1]), .c_pt_busy(1'b0),
		.fl_req(fl_req_o[1]), .fl_gnt(fl_gnt && sel),
		.fl_we(fl_we_o[1]), .fl_reg(fl_reg_o[1]), .fl_lane(fl_lane_o[1]), .fl_data(fl_data_o[1]),
		.fl_pw_we(fl_pw_we_o[1]), .fl_pw_addr(fl_pw_addr_o[1]), .fl_pw_data(fl_pw_data_o[1]),
		.fl_go(fl_go_o[1]), .fl_mask(fl_mask_o[1]), .fl_info(fl_info_o[1]),
		.eds_req_valid(eds_req_valid_o[1]), .eds_req_ready(eds_req_ready && sel),
		.eds_req_xy(), .eds_req_smask(), .eds_req_sdepth(), .eds_req_front(), .eds_req_layer(),
		.eds_rsp_valid(eds_rsp_valid && sel), .eds_rsp_smask(eds_rsp_smask),
		.sq_req(sq_req_o[1]), .sq_seq(seq)
	);

	wire fq_ready = fq_ready_o[sel];
	wire busy = busy_o[sel];
	wire pt_rd = pt_rd_o[sel];
	wire [7:0] pt_idx = pt_idx_o[sel];
	wire [6:0] pt_word = pt_word_o[sel];
	wire pt_busy = pt_busy_o[sel];
	wire fl_req = fl_req_o[sel];
	wire fl_we = fl_we_o[sel];
	wire [5:0] fl_reg = fl_reg_o[sel];
	wire [4:0] fl_lane = fl_lane_o[sel];
	wire [31:0] fl_data = fl_data_o[sel];
	wire fl_pw_we = fl_pw_we_o[sel];
	wire [11:0] fl_pw_addr = fl_pw_addr_o[sel];
	wire [31:0] fl_pw_data = fl_pw_data_o[sel];
	wire fl_go = fl_go_o[sel];
	wire [31:0] fl_mask = fl_mask_o[sel];
	wire [95:0] fl_info = fl_info_o[sel];
	wire eds_req_valid = eds_req_valid_o[sel];
	wire sq_req = sq_req_o[sel];

	reg [31:0] pt_p1, pt_p2;
	always @(posedge clk) begin
		pt_p1 <= {pt_idx, 1'b0, pt_word, 16'h5A5A};
		pt_p2 <= pt_p1;
		pt_rdata <= pt_p2;
	end

	reg hold_gnt = 1'b0;
	reg granted = 1'b0;
	reg record_en = 1'b0;
	integer errors = 0;

	/* Golden signature vs post-abort signature for a 10-quad (8 + 2) clean draw */
	reg [31:0] gold_reg [0:2*32*7-1];
	reg [31:0] gold_mask [0:1];
	reg [95:0] gold_info [0:1];
	integer gold_npw [0:1];
	reg [31:0] cur_reg [0:2*32*7-1];
	reg [6:0]  cur_set [0:2*32-1];
	reg [31:0] cur_mask [0:1];
	reg [95:0] cur_info [0:1];
	integer cur_npw [0:1];
	integer cur_nw;

	always @(posedge clk) begin
		fl_gnt <= 1'b0;
		if (!rst_n || sess_abort) begin
			granted <= 1'b0;
		end else begin
			if (fl_req && !fl_gnt && !granted && !hold_gnt) begin
				fl_gnt <= 1'b1;
				granted <= 1'b1;
			end
			if (fl_go)
				granted <= 1'b0;
			if (sq_req)
				seq <= seq + 16'd1;
		end
	end

	always @(posedge clk) begin
		#1;
		if (rst_n && record_en) begin
			if (fl_we && cur_nw < 2 && fl_reg < 6'd7) begin
				cur_set[cur_nw*32 + fl_lane][fl_reg] = 1'b1;
				cur_reg[(cur_nw*32 + fl_lane)*7 + fl_reg] = fl_data;
			end
			if (fl_pw_we && cur_nw < 2)
				cur_npw[cur_nw] = cur_npw[cur_nw] + 1;
			if (fl_go && cur_nw < 2) begin
				cur_mask[cur_nw] = fl_mask;
				cur_info[cur_nw] = fl_info;
				cur_nw = cur_nw + 1;
			end
		end
	end

	task wr_st(input [8:0] idx, input [31:0] val);
		begin
			@(negedge clk);
			st_we = 1'b1; st_idx = idx; st_wdata = val;
			@(posedge clk);
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	task load_tri;
		begin
			t_tri = 768'd0;
			t_tri[303:288] = 16'd2;
			t_tri[319:304] = 16'd2;
			t_tri[352 + 32*0  +: 32] = 32'h3C23D70A;
			t_tri[352 + 32*1  +: 32] = 32'h3C23D70A;
			t_tri[352 + 32*2  +: 32] = 32'h3E800000;
			t_tri[352 + 32*5  +: 32] = 32'h3F800000;
			t_tri[352 + 32*6  +: 32] = 32'h3D4CCCCD;
			t_tri[352 + 32*8  +: 32] = 32'h3E800000;
			t_tri[352 + 32*10 +: 32] = 32'h3D4CCCCD;
			t_tri[352 + 32*11 +: 32] = 32'h3E800000;
			t_tri[743:736] = 8'h01;
			t_tri[751:744] = 8'h02;
			t_tri[759:752] = 8'h03;
			t_tri[763]     = 1'b1;
			@(negedge clk);
			t_load = 1'b1;
			@(posedge clk);
			@(negedge clk);
			t_load = 1'b0;
		end
	endtask

	task run_clean_draw(input capture_gold, input [255:0] label);
		integer i, w, l, r, to;
		reg [15:0] seq0;
		begin
			seq = 16'd10;
			seq0 = 16'd10;
			hold_gnt = 1'b0;
			cur_nw = 0;
			cur_npw[0] = 0; cur_npw[1] = 0;
			for (i = 0; i < 64; i = i + 1)
				cur_set[i] = 7'd0;
			record_en = 1'b1;

			wr_st(GHCI_S_VARYING_COUNT, 32'd4);
			wr_st(GHCI_S_MS_CTRL, 32'd0);
			wr_st(GHCI_S_DEPTH_CLAMP, 32'd0);
			wr_st(9'h02C, 32'd0);
			load_tri;

			for (i = 0; i < 10; i = i + 1) begin
				@(negedge clk);
				fq_valid = 1'b1;
				fq_xy = {16'd2 + (i[15:0] << 1), 16'd2 + (i[15:0] << 1)};
				fq_scov = 16'h1111;
				fq_ccov = 4'hF;
				fq_end = 1'b0;
				@(posedge clk);
				while (!fq_ready)
					@(posedge clk);
			end
			@(negedge clk);
			fq_valid = 1'b1; fq_end = 1'b1; fq_xy = 32'd0; fq_scov = 16'd0; fq_ccov = 4'd0;
			@(posedge clk);
			while (!fq_ready)
				@(posedge clk);
			@(negedge clk);
			fq_valid = 1'b0; fq_end = 1'b0;

			to = 0;
			while ((busy || granted || fl_req) && to < 20000) begin
				@(posedge clk);
				to = to + 1;
			end
			record_en = 1'b0;
			if (to >= 20000 || cur_nw != 2) begin
				$display("FAIL atg_rx_abort [%0s]: clean draw nw=%0d to=%0d", label, cur_nw, to);
				errors = errors + 1;
			end else if (capture_gold) begin
				for (i = 0; i < 2 * 32 * 7; i = i + 1)
					gold_reg[i] = cur_reg[i];
				gold_mask[0] = cur_mask[0]; gold_mask[1] = cur_mask[1];
				gold_info[0] = cur_info[0]; gold_info[1] = cur_info[1];
				gold_npw[0]  = cur_npw[0];  gold_npw[1]  = cur_npw[1];
			end else begin
				for (w = 0; w < 2; w = w + 1) begin
					if (cur_mask[w] !== gold_mask[w] || cur_info[w] !== gold_info[w] || cur_npw[w] !== gold_npw[w]) begin
						$display("FAIL atg_rx_abort [%0s] w=%0d: mismatch mask=%h info=%h npw=%0d",
							label, w, cur_mask[w], cur_info[w], cur_npw[w]);
						errors = errors + 1;
					end
					for (l = 0; l < (w == 0 ? 32 : 8); l = l + 1) begin
						for (r = 0; r < 7; r = r + 1) begin
							if (!cur_set[w*32 + l][r] || cur_reg[(w*32 + l)*7 + r] !== gold_reg[(w*32 + l)*7 + r]) begin
								$display("FAIL atg_rx_abort [%0s] w=%0d l=%0d r%0d: got=%h exp=%h",
									label, w, l, r, cur_reg[(w*32 + l)*7 + r], gold_reg[(w*32 + l)*7 + r]);
								errors = errors + 1;
							end
						end
					end
				end
			end
		end
	endtask

	task do_abort_and_check(input [255:0] label);
		begin
			@(negedge clk);
			fq_valid = 1'b0;
			fq_end = 1'b0;
			eds_req_ready = 1'b0;
			eds_rsp_valid = 1'b0;
			sess_abort = 1'b1;
			@(posedge clk);
			@(posedge clk);
			@(negedge clk);
			sess_abort = 1'b0;
			@(posedge clk);
			#1;
			if (busy || fl_req || fl_we || fl_pw_we || fl_go || pt_rd || pt_busy || eds_req_valid) begin
				$display("FAIL atg_rx_abort [%0s]: non-idle after abort busy=%b req=%b we=%b pw=%b go=%b pt=%b/%b eds=%b",
					label, busy, fl_req, fl_we, fl_pw_we, fl_go, pt_rd, pt_busy, eds_req_valid);
				errors = errors + 1;
			end
			if (!sel) begin
				if (dut_ms.res_used !== 5'd0 || dut_ms.res_done_cnt !== 5'd0 ||
				    dut_ms.qf_total !== 5'd0 || dut_ms.qf_mem_cnt !== 5'd0 ||
				    dut_ms.qf_head_v !== 1'b0 || dut_ms.grp_count !== 3'd0 ||
				    dut_ms.open_cnt !== 4'd0 || dut_ms.rw_active !== 1'b0) begin
					$display("FAIL atg_rx_abort [%0s]: ms counters non-zero ru=%0d rd=%0d qt=%0d gc=%0d oc=%0d",
						label, dut_ms.res_used, dut_ms.res_done_cnt, dut_ms.qf_total,
						dut_ms.grp_count, dut_ms.open_cnt);
					errors = errors + 1;
				end
			end else begin
				if (dut_1x.res_used !== 5'd0 || dut_1x.res_done_cnt !== 5'd0 ||
				    dut_1x.qf_total !== 5'd0 || dut_1x.qf_mem_cnt !== 5'd0 ||
				    dut_1x.qf_head_v !== 1'b0 || dut_1x.grp_count !== 3'd0 ||
				    dut_1x.open_cnt !== 4'd0 || dut_1x.rw_active !== 1'b0) begin
					$display("FAIL atg_rx_abort [%0s]: 1x counters non-zero ru=%0d rd=%0d qt=%0d gc=%0d oc=%0d",
						label, dut_1x.res_used, dut_1x.res_done_cnt, dut_1x.qf_total,
						dut_1x.grp_count, dut_1x.open_cnt);
					errors = errors + 1;
				end
			end
			run_clean_draw(1'b0, label);
		end
	endtask

	task feed_n_quads(input integer nq, input [15:0] sc, input [3:0] cc);
		integer i;
		begin
			for (i = 0; i < nq; i = i + 1) begin
				@(negedge clk);
				fq_valid = 1'b1;
				fq_xy = {16'd4 + (i[15:0] << 1), 16'd4 + (i[15:0] << 1)};
				fq_scov = sc;
				fq_ccov = cc;
				fq_end = 1'b0;
				@(posedge clk);
				while (!fq_ready)
					@(posedge clk);
			end
			@(negedge clk);
			fq_valid = 1'b0;
		end
	endtask

	integer to, is1x;
	initial begin
		repeat (3) @(posedge clk);
		rst_n = 1'b1;
		repeat (2) @(posedge clk);

		for (is1x = 0; is1x < 2; is1x = is1x + 1) begin
			sel = is1x[0];
			run_clean_draw(1'b1, is1x ? "gold_1x" : "gold_ms");

			/* 1. Abort during FIFO fill / BARY */
			wr_st(GHCI_S_VARYING_COUNT, 32'd8);
			wr_st(GHCI_S_MS_CTRL, 32'd0);
			wr_st(9'h02C, 32'd0);
			load_tri;
			feed_n_quads(12, 16'h1111, 4'hF);
			repeat (10) @(posedge clk);
			do_abort_and_check(is1x ? "1x_fifo_bary" : "ms_fifo_bary");

			/* 2. Abort right at result RAM burst write (rw_active) */
			wr_st(GHCI_S_VARYING_COUNT, 32'd8);
			wr_st(GHCI_S_MS_CTRL, 32'd0);
			load_tri;
			feed_n_quads(10, 16'h1111, 4'hF);
			to = 0;
			while ((is1x ? !dut_1x.rw_active : !dut_ms.rw_active) && to < 500) begin
				@(posedge clk);
				to = to + 1;
			end
			if (to >= 500) begin $display("FAIL atg_rx_abort: never saw rw_active"); errors = errors + 1; end
			do_abort_and_check(is1x ? "1x_rw_active" : "ms_rw_active");

			/* 3. Abort during WS_ALLOC (fl_req=1, waiting for fl_gnt) with 2nd warp in flight */
			wr_st(GHCI_S_VARYING_COUNT, 32'd8);
			wr_st(GHCI_S_MS_CTRL, 32'd0);
			hold_gnt = 1'b1;
			load_tri;
			feed_n_quads(16, 16'h1111, 4'hF);
			to = 0;
			while (!fl_req && to < 2000) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!fl_req) begin $display("FAIL atg_rx_abort: never saw fl_req"); errors = errors + 1; end
			repeat (5) @(posedge clk);
			do_abort_and_check(is1x ? "1x_ws_alloc" : "ms_ws_alloc");

			/* 4. Abort mid-WS_RUN while COPY and WR overlap */
			wr_st(GHCI_S_VARYING_COUNT, 32'd16);
			wr_st(GHCI_S_MS_CTRL, 32'd0);
			hold_gnt = 1'b0;
			load_tri;
			feed_n_quads(14, 16'h1111, 4'hF);
			to = 0;
			while (!(fl_we && fl_pw_we) && to < 2000) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!(fl_we && fl_pw_we)) begin $display("FAIL atg_rx_abort: never saw COPY+WR overlap"); errors = errors + 1; end
			do_abort_and_check(is1x ? "1x_ws_run_overlap" : "ms_ws_run_overlap");

			/* 5. Abort during WS_GO */
			wr_st(GHCI_S_VARYING_COUNT, 32'd4);
			wr_st(GHCI_S_MS_CTRL, 32'd0);
			hold_gnt = 1'b0;
			load_tri;
			feed_n_quads(8, 16'h1111, 4'hF);
			to = 0;
			while (!fl_go && to < 2000) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!fl_go) begin $display("FAIL atg_rx_abort: never saw fl_go"); errors = errors + 1; end
			do_abort_and_check(is1x ? "1x_ws_go" : "ms_ws_go");

			/* 6. Abort during Early-DS request wait */
			wr_st(GHCI_S_VARYING_COUNT, 32'd4);
			wr_st(GHCI_S_MS_CTRL, 32'd0);
			wr_st(9'h02C, 32'd1);
			eds_req_ready = 1'b0;
			load_tri;
			feed_n_quads(4, 16'h1111, 4'hF);
			to = 0;
			while (!eds_req_valid && to < 1000) begin
				@(posedge clk);
				to = to + 1;
			end
			if (!eds_req_valid) begin $display("FAIL atg_rx_abort: never saw eds_req_valid"); errors = errors + 1; end
			do_abort_and_check(is1x ? "1x_eds_req" : "ms_eds_req");

			/* 7. MSAA-only stages: DZ and BARYC */
			if (!is1x) begin
				wr_st(GHCI_S_VARYING_COUNT, 32'd4);
				wr_st(GHCI_S_MS_CTRL, 32'h12); /* 4x MSAA + centroid */
				wr_st(9'h02C, 32'd0);
				load_tri;
				feed_n_quads(4, 16'h8421, 4'b0000);
				repeat (5) @(posedge clk);
				do_abort_and_check("ms_dz");

				wr_st(GHCI_S_MS_CTRL, 32'h12);
				load_tri;
				feed_n_quads(4, 16'h8421, 4'b0000);
				repeat (30) @(posedge clk);
				do_abort_and_check("ms_baryc");
			end
		end

		if (errors == 0)
			$display("PASS atg_rx_abort (14 abort points across 1x/ms)");
		else
			$display("FAIL atg_rx_abort (errors=%0d)", errors);
		$finish;
	end
endmodule

`default_nettype wire
