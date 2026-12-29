/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_flbus_tb: the RX's fragment bundle into one shader unit (fl_we,
 * fl_reg, fl_lane, fl_data, fl_pw_we, fl_pw_addr, fl_pw_data, fl_go,
 * fl_mask, fl_info) as the receivers inside atg_su see it: the scheduler,
 * the EXPORT unit, the parameter window of LDA and the register write
 * port.  The testbench is the RX (with the gating of atg_rx_frag under
 * sess_abort) and the ROP of an SU with the boards' shape; the warps run
 * sim/tb/su/gfxf.hex.
 *
 *   stream: random register writes and runs of parameter writes, then
 *     fl_go, the next grant requested at once.  Every receiver gets every
 *     signal of the bundle LAT cycles after the port, with the slot of the
 *     grant (+lat=N, 1 unless given), and the SU stays busy after fl_go.
 *   abort: the same with sess_abort at random cycles, held until the SU is
 *     idle as the CP holds it: while it is high no receiver sees a write or
 *     a go, the SU becomes idle, and the warps after it arrive whole.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_flbus_tb;
	`include "ghci_regs.vh"
	`include "atg1_regs.vh"

	localparam NPHYS = 4;
	localparam NWARPS = 2;
	localparam GRP_W = 3;
	localparam [31:0] FCODE = 32'h3800;
	localparam integer WARPS_STREAM = 60;
	localparam integer ABORTS = 60;

	reg clk = 1'b0;
	always #5 clk = ~clk;
	reg rst_n = 1'b0;
	reg sess_abort = 1'b0;

	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;

	/* The RX's registers. */
	reg r_req = 1'b0, r_we = 1'b0, r_pw_we = 1'b0, r_go = 1'b0;
	reg [5:0] r_reg = 6'd0;
	reg [4:0] r_lane = 5'd0;
	reg [31:0] r_data = 32'd0, r_mask = 32'd0, r_pw_data = 32'd0;
	reg [11:0] r_pw_addr = 12'd0;
	reg [95:0] r_info = 96'd0;
	wire fl_req = r_req && !sess_abort;
	wire fl_go = r_go && !sess_abort;
	wire fl_gnt;
	wire [0:0] fl_slot;

	reg [15:0] ex_next = 16'd0;
	wire ex_valid, ex_last;
	wire [15:0] ex_seq;
	wire busy;
	wire fault;

	wire i_req_valid, i_req_ready, i_req_write, i_rsp_valid, i_rsp_write, i_rsp_error;
	wire [26:0] i_req_line;
	wire [31:0] i_req_be;
	wire [255:0] i_req_wdata, i_rsp_rdata;
	wire [7:0] i_req_tag, i_rsp_tag;

	atg_su #(.NPHYS(NPHYS), .NWARPS(NWARPS), .NREGS(32), .GRP_W(GRP_W), .SB_ENTRIES(4), .SBE_W(2),
		.FRAG_RESERVE(1), .GHCI_MINOR(1)) dut (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort), .d_rsp_nocache(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.scrub(1'b0), .scrub_busy(),
		.cs_kick(1'b0), .cs_mesh(1'b0), .lc_kick(1'b0), .inv(4'd0),
		.vl_req(1'b0), .vl_gnt(), .vl_slot(), .vl_ptbase(), .vl_avail(),
		.vl_we(1'b0), .vl_reg(6'd0), .vl_lane(5'd0), .vl_data(32'd0), .vl_go(1'b0),
		.vl_mask(32'd0), .vl_go_ptbase(8'd0),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(fl_slot), .fl_avail(), .fl_we(r_we), .fl_reg(r_reg),
		.fl_lane(r_lane), .fl_data(r_data), .fl_pw_we(r_pw_we), .fl_pw_addr(r_pw_addr),
		.fl_pw_data(r_pw_data), .fl_go(fl_go), .fl_mask(r_mask), .fl_info(r_info),
		.pt_rd(1'b0), .pt_idx(8'd0), .pt_word(7'd0), .pt_rdata(),
		.pt_free(1'b0), .pt_free_idx(8'd0), .pt_done(),
		.pt_exp_valid(), .pt_exp_ready(1'b1), .pt_exp_end(), .pt_exp_blk(),
		.pt_exp_grp(), .pt_exp_word(), .pt_exp_mask(), .pt_exp_data(),
		.tx_valid(), .tx_ready(1'b1), .tx_op(), .tx_slot(), .tx_samp_slot(), .tx_vs(),
		.tx_mask(), .tx_coord(), .tx_off(), .tx_tag(), .tx_last(),
		.tr_valid(1'b0), .tr_ready(), .tr_tag(16'd0), .tr_data(512'd0), .tr_last(1'b0),
		.ex_valid(ex_valid), .ex_ready(1'b1), .ex_seq(ex_seq), .ex_xy(),
		.ex_mask(), .ex_color(), .ex_color1(), .ex_has_src1(),
		.ex_depth(), .ex_last(ex_last), .ex_next(ex_next), .ex_aux(),
		.mesh_valid(), .mesh_ready(1'b1), .mesh_tri(), .mesh_last(), .mesh_id(),
		.d_req_valid(), .d_req_ready(1'b1), .d_req_write(),
		.d_req_line(), .d_req_be(), .d_req_wdata(),
		.d_req_tag(), .d_rsp_valid(1'b0), .d_rsp_write(1'b0),
		.d_rsp_tag(8'd0), .d_rsp_rdata(256'd0), .d_rsp_error(1'b0),
		.i_req_valid(i_req_valid), .i_req_ready(i_req_ready), .i_req_write(i_req_write),
		.i_req_line(i_req_line), .i_req_be(i_req_be), .i_req_wdata(i_req_wdata),
		.i_req_tag(i_req_tag), .i_rsp_valid(i_rsp_valid), .i_rsp_write(i_rsp_write),
		.i_rsp_tag(i_rsp_tag), .i_rsp_rdata(i_rsp_rdata), .i_rsp_error(i_rsp_error),
		.at_valid(), .at_ready(1'b0), .at_op(), .at_addr(),
		.at_a(), .at_b(), .at_rsp_valid(1'b0), .at_old(32'd0),
		.at_error(1'b0),
		.busy(busy), .fault(fault), .fault_addr(), .fsm()
	);
	amb_mem #(.MEM_WORDS(16384), .SEED(1)) imem (
		.clk(clk), .rst_n(rst_n), .req_valid(i_req_valid), .req_ready(i_req_ready),
		.req_write(i_req_write), .req_line(i_req_line), .req_be(i_req_be),
		.req_wdata(i_req_wdata), .req_tag(i_req_tag), .rsp_valid(i_rsp_valid),
		.rsp_write(i_rsp_write), .rsp_tag(i_rsp_tag), .rsp_rdata(i_rsp_rdata),
		.rsp_error(i_rsp_error)
	);

	integer lat;
	integer errors = 0;
	integer seed = 7;

	/* The ROP: every quad at once; the sequence moves on with a warp's last one. */
	always @(posedge clk) begin
		if (rst_n && !sess_abort && ex_valid && ex_last && ex_seq == ex_next)
			ex_next <= ex_next + 16'd1;
		if (rst_n && fault) begin
			$display("FAIL atg_su_flbus: fault");
			errors = errors + 1;
		end
	end

	/* ---- the RX */
	localparam RX_IDLE = 0, RX_REQ = 1, RX_WRITE = 2, RX_DRAIN = 3, RX_GO = 4;
	integer rx_st = RX_IDLE;
	integer n_we, n_pw, gap;
	integer warps = 0;
	reg rx_on = 1'b0;
	reg [0:0] g_slot = 1'b0;
	reg [15:0] f_seq = 16'd0;
	reg [31:0] cov;
	integer nq, q, iters;
	reg [3:0] nib;
	integer w_idx;	/* the next of the program's registers r0, r3, r4, r5 */

	task rx_reset;
		begin
			r_req = 1'b0;
			r_we = 1'b0;
			r_pw_we = 1'b0;
			r_go = 1'b0;
			rx_st = RX_IDLE;
		end
	endtask

	/* The RX changes its registers at the falling edge. */
	task rx_step;
		begin
			r_we = 1'b0;
			r_pw_we = 1'b0;
			r_go = 1'b0;
			case (rx_st)
			RX_IDLE: if (rx_on) begin
				r_req = 1'b1;
				rx_st = RX_REQ;
			end
			RX_REQ: if (fl_gnt) begin
				r_req = 1'b0;
				g_slot = fl_slot;
				nq = 1 + {$random(seed)} % 8;
				iters = 1 + {$random(seed)} % 4;
				cov = 32'd0;
				for (q = 0; q < nq; q = q + 1) begin
					nib = $random(seed);
					if (nib == 4'd0)
						nib = 4'd9;
					cov[4 * q +: 4] = nib;
				end
				n_we = 4 * nq + 3 * nq + {$random(seed)} % 16;
				n_pw = {$random(seed)} % 24;
				w_idx = 0;
				rx_st = RX_WRITE;
			end
			RX_WRITE: begin
				/* r0 of every lane, x, y, then writes anywhere above r7. */
				if (n_we > 0 && ({$random(seed)} % 4) != 0) begin
					r_we = 1'b1;
					if (w_idx < 4 * nq) begin
						r_reg = 6'd0;
						r_lane = w_idx;
						r_data = iters;
					end else if (w_idx < 7 * nq) begin
						r_reg = 6'd3 + (w_idx - 4 * nq) % 3;
						r_lane = 4 * ((w_idx - 4 * nq) / 3);
						r_data = r_reg == 6'd3 ? 32'h3F000000 : 32'h40200000 + {r_lane, 17'd0};
					end else begin
						r_reg = 6'd8 + {$random(seed)} % 24;
						r_lane = $random(seed);
						r_data = $random(seed);
					end
					w_idx = w_idx + 1;
					n_we = n_we - 1;
				end
				if (n_pw > 0 && ({$random(seed)} % 8) != 0) begin
					r_pw_we = 1'b1;
					r_pw_addr = $random(seed);
					r_pw_data = $random(seed);
					n_pw = n_pw - 1;
				end
				if (n_we == 0 && n_pw == 0) begin
					gap = {$random(seed)} % 3;
					rx_st = RX_DRAIN;
				end
			end
			RX_DRAIN: begin
				if (gap > 0)
					gap = gap - 1;
				else
					rx_st = RX_GO;
			end
			default: begin
				r_go = 1'b1;
				r_mask = cov;
				r_info = {3'd0, $random(seed) & 32'hFFFFFFFF, 12'd0, 1'b1, f_seq, cov};
				f_seq = f_seq + 16'd1;
				warps = warps + 1;
				rx_st = RX_IDLE;
			end
			endcase
		end
	endtask

	/* ---- the receivers, against the port LAT cycles before */
	reg h_we [0:1], h_pw_we [0:1], h_go [0:1], h_abort [0:1];
	reg [0:0] h_slot [0:1];
	reg [5:0] h_reg [0:1];
	reg [4:0] h_lane [0:1];
	reg [31:0] h_data [0:1], h_mask [0:1], h_pw_data [0:1];
	reg [11:0] h_pw_addr [0:1];
	reg [95:0] h_info [0:1];
	integer t = 0;
	integer cnt_we = 0, cnt_pw = 0, cnt_go = 0;

	task bad;
		input [8*24-1:0] what;
		begin
			if (errors < 12)
				$display("FAIL atg_su_flbus: cycle %0d: %0s", t, what);
			errors = errors + 1;
		end
	endtask

	task check;
		reg we, pw, go;
		begin
			h_we[0] = r_we; h_pw_we[0] = r_pw_we; h_go[0] = fl_go; h_abort[0] = sess_abort;
			h_slot[0] = g_slot; h_reg[0] = r_reg; h_lane[0] = r_lane; h_data[0] = r_data;
			h_mask[0] = r_mask; h_pw_data[0] = r_pw_data; h_pw_addr[0] = r_pw_addr; h_info[0] = r_info;
			/* The port's valid bits, unless an abort is between them and the receiver. */
			we = h_we[lat] && (lat == 0 || (!sess_abort && !h_abort[lat]));
			pw = h_pw_we[lat] && (lat == 0 || (!sess_abort && !h_abort[lat]));
			go = h_go[lat] && !sess_abort && !h_abort[lat];

			if (dut.g_gfx.exp.fl_we !== we) bad("exp fl_we");
			if (dut.wb.in_we[1] !== we) bad("write port we");
			if (dut.g_gfx.exp.fl_pw_we !== pw) bad("exp fl_pw_we");
			if (dut.lda.pw_we !== pw) bad("lda pw_we");
			if (dut.sched.fl_go !== go) bad("sched fl_go");
			if (dut.g_gfx.exp.fl_go !== go) bad("exp fl_go");
			if (we) begin
				cnt_we = cnt_we + 1;
				if (dut.g_gfx.exp.fl_reg !== h_reg[lat]) bad("exp fl_reg");
				if (dut.g_gfx.exp.fl_lane !== h_lane[lat]) bad("exp fl_lane");
				if (dut.g_gfx.exp.fl_data !== h_data[lat]) bad("exp fl_data");
				if (dut.g_gfx.exp.fl_slot !== h_slot[lat]) bad("exp fl_slot");
				if (dut.wb.in_reg[6 +: 6] !== h_reg[lat]) bad("write port reg");
				if (dut.wb.in_lane[5 +: 5] !== h_lane[lat]) bad("write port lane");
				if (dut.wb.in_data[32 +: 32] !== h_data[lat]) bad("write port data");
				if (dut.wb.in_warp[1 +: 1] !== h_slot[lat]) bad("write port warp");
			end
			if (pw) begin
				cnt_pw = cnt_pw + 1;
				if (dut.lda.pw_addr !== h_pw_addr[lat]) bad("lda pw_addr");
				if (dut.lda.pw_data !== h_pw_data[lat]) bad("lda pw_data");
				if (dut.lda.pw_warp !== h_slot[lat]) bad("lda pw_warp");
				if (dut.g_gfx.exp.fl_pw_addr !== h_pw_addr[lat]) bad("exp fl_pw_addr");
				if (dut.g_gfx.exp.fl_pw_data !== h_pw_data[lat]) bad("exp fl_pw_data");
				if (dut.g_gfx.exp.fl_slot !== h_slot[lat]) bad("exp fl_slot (pw)");
			end
			if (go) begin
				cnt_go = cnt_go + 1;
				if (dut.sched.fl_mask !== h_mask[lat]) bad("sched fl_mask");
				if (dut.sched.fl_info !== h_info[lat]) bad("sched fl_info");
				if (dut.sched.fl_s !== h_slot[lat]) bad("sched slot");
				if (dut.g_gfx.exp.fl_info !== h_info[lat]) bad("exp fl_info");
				if (dut.g_gfx.exp.fl_slot !== h_slot[lat]) bad("exp fl_slot (go)");
			end

			h_we[1] = h_we[0]; h_pw_we[1] = h_pw_we[0]; h_go[1] = h_go[0]; h_abort[1] = h_abort[0];
			h_slot[1] = h_slot[0]; h_reg[1] = h_reg[0]; h_lane[1] = h_lane[0]; h_data[1] = h_data[0];
			h_mask[1] = h_mask[0]; h_pw_data[1] = h_pw_data[0]; h_pw_addr[1] = h_pw_addr[0];
			h_info[1] = h_info[0];
		end
	endtask

	/* Busy from the cycle after fl_go (the SU holds the slot from the grant). */
	integer after_go = 0;
	task check_busy;
		begin
			if (after_go > 0) begin
				if (busy !== 1'b1 && !sess_abort) bad("idle after fl_go");
				after_go = after_go - 1;
			end
			if (fl_go)
				after_go = 4;
			if (sess_abort)
				after_go = 0;
		end
	endtask

	task cycle;
		begin
			@(negedge clk);
			rx_step;
			#1;
			check;
			check_busy;
			t = t + 1;
		end
	endtask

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

	reg [31:0] code [0:63];
	integer i, n, len, wait_n, quiet;
	initial begin
		if (!$value$plusargs("lat=%d", lat))
			lat = 1;
		h_we[1] = 1'b0; h_pw_we[1] = 1'b0; h_go[1] = 1'b0; h_abort[1] = 1'b0;
		for (i = 0; i < 64; i = i + 1)
			code[i] = 32'd0;
		$readmemh("sim/tb/su/gfxf.hex", code, 0, 17);
		for (i = 0; i < 64; i = i + 1)
			imem.poke(FCODE + 4 * i, code[i]);
		repeat (4) @(negedge clk);
		rst_n = 1'b1;
		state(GHCI_S_FS_BASE, FCODE);

		/* ---- stream */
		rx_on = 1'b1;
		wait_n = 0;
		while (warps < WARPS_STREAM && wait_n < 200000) begin
			cycle;
			wait_n = wait_n + 1;
		end
		rx_on = 1'b0;
		while ((rx_st != RX_IDLE || busy) && wait_n < 210000) begin
			cycle;
			wait_n = wait_n + 1;
		end
		cycle;
		cycle;
		if (warps < WARPS_STREAM || busy) begin
			$display("FAIL atg_su_flbus: stream: %0d warps, busy=%b, ROP at %0d of %0d", warps, busy, ex_next, f_seq);
			errors = errors + 1;
		end
		$display("atg_su_flbus stream: %0d warps, %0d writes, %0d parameter writes, %0d gos", warps, cnt_we, cnt_pw, cnt_go);

		/* ---- abort */
		if (lat != 0) begin
			n = 0;
			rx_on = 1'b1;
			for (n = 0; n < ABORTS; n = n + 1) begin
				/* Run into a warp, at times right after its go or its grant. */
				len = {$random(seed)} % 120;
				for (i = 0; i < len; i = i + 1)
					cycle;
				if (n % 3 == 0) begin
					for (i = 0; i < 2000 && !fl_go; i = i + 1)
						cycle;
				end else if (n % 3 == 1) begin
					for (i = 0; i < 2000 && !(r_we && r_pw_we); i = i + 1)
						cycle;
				end
				/* The abort, from the next cycle on; the RX's writes of its first cycle are still there. */
				@(negedge clk);
				rx_step;
				sess_abort = 1'b1;
				#1;
				check;
				check_busy;
				t = t + 1;
				/* As the CP does, the abort lasts until the SU is idle, and then a while. */
				len = (n % 5 == 0) ? 0 : {$random(seed)} % 40;
				quiet = 0;
				for (i = 0; i < 3000 && quiet <= len; i = i + 1) begin
					@(negedge clk);
					rx_reset;
					#1;
					check;
					t = t + 1;
					if (!busy)
						quiet = quiet + 1;
				end
				if (busy) begin
					$display("FAIL atg_su_flbus: abort %0d: still busy", n);
					errors = errors + 1;
					n = ABORTS;
				end
				@(negedge clk);
				rx_reset;
				sess_abort = 1'b0;
				/* The sequence starts again from the ROP's. */
				f_seq = ex_next;
				#1;
				check;
				t = t + 1;
			end
			rx_on = 1'b0;
			wait_n = 0;
			while ((rx_st != RX_IDLE || busy) && wait_n < 3000) begin
				cycle;
				wait_n = wait_n + 1;
			end
			if (busy) begin
				$display("FAIL atg_su_flbus: abort: still busy at the end");
				errors = errors + 1;
			end
			$display("atg_su_flbus abort: %0d aborts, %0d warps in all, %0d gos", ABORTS, warps, cnt_go);
		end

		if (errors == 0)
			$display("PASS atg_su_flbus");
		else
			$display("FAIL atg_su_flbus: %0d errors", errors);
		$finish;
	end

	initial begin
		#20000000;
		$display("FAIL atg_su_flbus: timeout (%0d warps, rx state %0d, busy %b)", warps, rx_st, busy);
		$finish;
	end
endmodule
`default_nettype wire
