/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_kick_busy_tb: when the sequencer of atg_cp first sees a unit as
 * busy after it was started.  The units and the busy bits of atg_top (one
 * register of the unit's busy, ORed with two registers of the kick, and of
 * the STATE write for the TU) are modelled here around a real atg_cp.
 *
 *   edge: a kick decoded in cycle K (from the sequencer, forced, for each
 *     of BLIT, DRAW, CS, LC and RAW; from the host register, forced, for
 *     BLIT, DRAW and CS) is seen busy by the sequencer from cycle K+2, not
 *     in K+1, and without a gap until the unit is idle again.  A STATE
 *     write to a TU register decoded in cycle K is seen from K+2 too.
 *   order: the firmware's micro-ops BLIT, DRAW three times over: no DRAW
 *     kick and no write of a BLT register while the BLIT before it runs.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_kick_busy_tb;
	localparam integer RUN_CYCLES = 40;
	localparam integer SEQ_BLT = 1;
	localparam integer SEQ_VF = 2;
	localparam integer SEQ_RX = 3;
	localparam integer SEQ_ROP = 4;
	localparam integer SEQ_TU = 5;
	localparam integer SEQ_SU = 6;

	reg clk = 1'b0;
	always #5 clk = ~clk;
	reg rst_n = 1'b0;

	/* The firmware's micro-op port. */
	reg fw_valid = 1'b0;
	wire fw_ready;
	reg [31:0] fw_data = 32'd0;

	wire st_we;
	wire [9:0] st_idx;
	wire blt_kick, draw_kick, cs_kick, lc_kick, raw_kick;

	/* The memory behind the CP: every read gives 0. */
	wire m_req_valid, m_req_write;
	wire [7:0] m_req_tag;
	reg m_rsp_valid = 1'b0, m_rsp_write = 1'b0;
	reg [7:0] m_rsp_tag = 8'd0;
	always @(posedge clk) begin
		m_rsp_valid <= rst_n && m_req_valid;
		m_rsp_write <= m_req_write;
		m_rsp_tag <= m_req_tag;
	end

	/* A unit runs RUN_CYCLES cycles from the second cycle after its kick. */
	integer blt_cnt = 0, vf_cnt = 0, rx_cnt = 0, su_cnt = 0;
	reg rop_unit = 1'b0;
	always @(posedge clk) begin
		if (blt_kick) blt_cnt <= RUN_CYCLES;
		else if (blt_cnt != 0) blt_cnt <= blt_cnt - 1;
		if (draw_kick) vf_cnt <= RUN_CYCLES;
		else if (vf_cnt != 0) vf_cnt <= vf_cnt - 1;
		if (raw_kick) rx_cnt <= RUN_CYCLES;
		else if (rx_cnt != 0) rx_cnt <= rx_cnt - 1;
		if (cs_kick || lc_kick) su_cnt <= RUN_CYCLES;
		else if (su_cnt != 0) su_cnt <= su_cnt - 1;
	end

	/* atg_top's busy bits towards the CP. */
	wire tu_st_hit = st_we && ((st_idx[9:8] == 2'b10) ||
		(!st_idx[9] && (st_idx[8] ? (!st_idx[7] || (st_idx[6:4] == 3'd0)) : (st_idx[7] && (|st_idx[6:4])))));
	reg blt_busy_r = 1'b0, vf_busy_r = 1'b0, rx_busy_r = 1'b0, rop_busy_r = 1'b0, su_busy_r = 1'b0;
	reg [1:0] blt_hold = 2'd0, vf_hold = 2'd0, rx_hold = 2'd0, tu_hold = 2'd0, su_hold = 2'd0;
	always @(posedge clk) begin
		blt_busy_r <= blt_cnt != 0;
		vf_busy_r <= vf_cnt != 0;
		rx_busy_r <= rx_cnt != 0;
		rop_busy_r <= rop_unit;
		su_busy_r <= su_cnt != 0;
		blt_hold <= {blt_hold[0], rst_n && blt_kick};
		vf_hold <= {vf_hold[0], rst_n && draw_kick};
		rx_hold <= {rx_hold[0], rst_n && raw_kick};
		tu_hold <= {tu_hold[0], rst_n && tu_st_hit};
		su_hold <= {su_hold[0], rst_n && (cs_kick || lc_kick)};
	end
	wire blt_busy_cp = blt_busy_r || (|blt_hold);
	wire vf_busy_cp = vf_busy_r || (|vf_hold);
	wire rx_busy_cp = rx_busy_r || (|rx_hold);
	wire tu_busy_cp = |tu_hold;
	wire rop_busy_cp = rop_busy_r;
	wire su_busy_cp = su_busy_r || (|su_hold);

	atg_cp #(
		.ADDR_W(40),
		.LINE_BYTES(64),
		.LINE_SHIFT(6),
		.UNITS(8'h7F),
		.HAS_CPU(1),
		.HAS_BLT(1),
		.HAS_TU(1),
		.HAS_ROP(1),
		.HAS_VF(1),
		.HAS_RX(1),
		.NSU(1),
		.HAS_PROT(0),
		.HAS_HW_WALKER(0)
	) u_cp (
		.clk(clk), .rst_n(rst_n), .disp_prot_chk_ready(1'b1), .disp_prot_chk_hit(1'b0), .wdt_hold_fw(1'b0), .fw_prot_zero_done(1'b1), .sess_protected(16'd0), .mc_bus_stall(1'b0),
		.reg_wr(1'b0), .reg_waddr(17'd0), .reg_wdata(32'd0), .reg_wstrb(4'd0),
		.reg_rd(1'b0), .reg_raddr(17'd0), .reg_rdata(),
		.diag_cp_pc(32'd0), .diag_cp_status(32'd0), .diag_pipe_fsm(32'd0),
		.irq(), .mem_ready(1'b1), .core_rst_n(), .win_en(),
		.mc_quiesce(), .mc_flush(), .mc_flush_rep(), .l2_flush(), .l2_flush_done(1'b1), .l2_idle(1'b1),
		.aperture_base(), .aperture_limit(), .mc_idle(1'b1), .mc_fault(1'b0),
		.mc_fault_client(8'd0), .mc_fault_addr(40'd0), .mc_fault_write(1'b0),
		.mc_fault_prot(1'b0), .mc_fault_mem(1'b0), .mc_fault_tag(8'd0), .mc_fault_req_tag(8'd0),
		.mc_fault_sess_id(16'd0),
		.mmu_fault(1'b0), .mmu_fault_write(1'b0), .mmu_fault_kind(4'd0), .mmu_fault_client(8'd0),
		.mmu_fault_session(4'd0), .mmu_fault_sess_id(16'd0), .mmu_fault_addr(32'd0),
		.active_sess_id_ext(16'd0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(),
		.blt_kick(blt_kick), .blt_busy(blt_busy_cp), .blt_error(1'b0), .blt_error_kind(4'd0),
		.req_valid(m_req_valid), .req_ready(1'b1), .req_write(m_req_write),
		.req_line(), .req_be(), .req_wdata(),
		.req_tag(m_req_tag), .req_chk(), .req_slot(),
		.rsp_valid(m_rsp_valid), .rsp_write(m_rsp_write), .rsp_tag(m_rsp_tag),
		.rsp_rdata(512'd0), .rsp_error(1'b0),
		.draw_kick(draw_kick), .cs_kick(cs_kick), .cs_mesh(), .lc_kick(lc_kick), .raw_kick(raw_kick), .inv(),
		.busy_ext({1'b0, su_busy_cp, tu_busy_cp, rop_busy_cp, rx_busy_cp, vf_busy_cp, 2'b00}),
		.vsync(1'b0), .x_fault(2'd0), .x_fault_kind(8'd0),
		.x_fault_addr(64'd0), .x_fault_addr1(64'd0), .x_fault_tag(16'd0), .su_fault_stage(4'd0), .x_fault_wr(2'd0),
		.hcr_we(), .hcr_widx(), .hcr_wdata(), .hcr_wmask(), .hcr_ridx(),
		.x_rdata(32'd0),
		.v_valid(), .v_addr(), .v_dwords(), .v_tag(), .v_done(1'b0),
		.fw_valid(fw_valid), .fw_ready(fw_ready), .fw_data(fw_data), .fw_last(1'b0), .fw_active(1'b1), .fw_side(7'd0),
		.u_fw(), .u_side(), .u_req(), .u_tag(), .u_ok(1'b1), .u_active(1'b1),
		.fault_session_clear(), .fault_session_tag(), .wdt_tag(8'd0),
		.f_chk(1'b0), .f_slot(6'd0),
		.cpu_st_ridx(10'd0), .cpu_st_rdata(), .cp_fence_last(), .cp_fence_ev(),
		.cp_halt(), .cp_open(), .cp_idle(), .prot_sess_open(1'b0), .cpu_fault(1'b0), .cpu_fault_addr(32'd0),
		.cpu_stall(1'b0), .cpu_result(1'b0),
		.occ_count(40'd0), .occ_clear(),
		.d_we(), .d_idx(), .d_wdata(), .d_wmask(), .d_ridx(), .d_rdata(32'd0),
		.flip_valid(), .flip_plane(), .flip_base(), .taken(2'd0), .taken_cancel(2'd0),
		.dc_pending(2'd0), .dc_idle(1'b1), .frame_count(32'd0), .dc_err(),
		.dc_ev(3'd0), .dc_irq_display(1'b0),
		.sb_we(1'b0), .sb_re(1'b0), .sb_idx(6'd0), .sb_wdata(32'd0),
		.sb_rdata(), .active_session(), .active_sess_id(), .boot_caps()
	);

	wire [8:0] seq_busy_in = u_cp.u_seq.busy_in;

	integer errors = 0;

	/* ---- edge ---- */
	localparam integer SRC_SEQ = 0, SRC_HOST = 1, SRC_STATE = 2;
	/* The forced values (a force takes a whole register). */
	reg [2:0] f_code = 3'd0, f_host = 3'd0;
	reg [9:0] f_idx = 10'd0;

	task settle;
		integer n;
		begin
			n = 0;
			while ((seq_busy_in[6:1] !== 6'd0 || blt_cnt != 0 || vf_cnt != 0 || rx_cnt != 0 || su_cnt != 0) && n < 200) begin
				@(negedge clk);
				n = n + 1;
			end
			if (n >= 200) begin
				$display("FAIL atg_cp_kick_busy: the busy bits do not clear (%b)", seq_busy_in);
				errors = errors + 1;
			end
			repeat (4) @(negedge clk);
		end
	endtask

	/*
	 * One start in cycle K: src SRC_SEQ with the kick code, SRC_HOST with
	 * the bit of the host's kick, SRC_STATE with the STATE index.  want is
	 * 1 when the unit must be seen busy from K+2, 0 when never.
	 */
	task edge_case;
		input integer src;
		input [9:0] arg;
		input integer b;
		input integer want;
		integer n, seen, lost;
		begin
			settle;
			@(negedge clk);	/* cycle K */
			f_code = arg[2:0];
			f_host = 3'd1 << arg[1:0];
			f_idx = arg;
			case (src)
			SRC_SEQ: begin
				force u_cp.s_kick = 1'b1;
				force u_cp.s_kick_code = f_code;
			end
			SRC_HOST:
				force u_cp.s_host_kick = f_host;
			default: begin
				force u_cp.s_st_we = 1'b1;
				force u_cp.s_st_idx = f_idx;
			end
			endcase
			@(negedge clk);	/* K+1 */
			release u_cp.s_kick;
			release u_cp.s_kick_code;
			release u_cp.s_host_kick;
			release u_cp.s_st_we;
			release u_cp.s_st_idx;
			if (seq_busy_in[b] !== 1'b0) begin
				$display("FAIL atg_cp_kick_busy: src %0d arg %0h: busy bit %0d already in K+1", src, arg, b);
				errors = errors + 1;
			end
			@(negedge clk);	/* K+2 */
			if (seq_busy_in[b] !== (want != 0)) begin
				$display("FAIL atg_cp_kick_busy: src %0d arg %0h: busy bit %0d is %b in K+2, want %0d", src, arg, b, seq_busy_in[b], want);
				errors = errors + 1;
			end
			/* No gap until the unit is idle. */
			seen = 0;
			lost = 0;
			for (n = 0; n < RUN_CYCLES + 12; n = n + 1) begin
				if (seq_busy_in[b] === 1'b1) begin
					if (lost != 0 && seen != 0) begin
						$display("FAIL atg_cp_kick_busy: src %0d arg %0h: busy bit %0d has a gap before K+%0d", src, arg, b, n + 2);
						errors = errors + 1;
						lost = 0;
					end
					seen = seen + 1;
				end else if (seen != 0) begin
					lost = 1;
				end
				@(negedge clk);
			end
			if (want == 0 && seen != 0) begin
				$display("FAIL atg_cp_kick_busy: src %0d arg %0h: busy bit %0d seen, want never", src, arg, b);
				errors = errors + 1;
			end
			/* The unit's RUN_CYCLES must be covered. */
			if (want != 0 && src != SRC_STATE && seen < RUN_CYCLES) begin
				$display("FAIL atg_cp_kick_busy: src %0d arg %0h: busy bit %0d for %0d cycles only", src, arg, b, seen);
				errors = errors + 1;
			end
		end
	endtask

	/* The ROP has no kick: its busy may reach the sequencer up to a cycle later than atg_top's bit. */
	task rop_case;
		integer n;
		begin
			settle;
			@(negedge clk);
			rop_unit = 1'b1;
			@(negedge clk);	/* rop_busy_cp is up */
			n = 0;
			while (seq_busy_in[SEQ_ROP] !== 1'b1 && n < 4) begin
				@(negedge clk);
				n = n + 1;
			end
			if (n > 1) begin
				$display("FAIL atg_cp_kick_busy: the ROP's busy reaches the sequencer %0d cycles late", n);
				errors = errors + 1;
			end
			rop_unit = 1'b0;
		end
	endtask

	/* ---- order ---- */
	reg order_on = 1'b0;
	integer blits = 0, draws = 0, bad = 0;
	always @(posedge clk) begin
		if (order_on) begin
			if (blt_kick) begin
				blits = blits + 1;
				if (blt_cnt != 0) begin
					$display("FAIL atg_cp_kick_busy: BLIT kick while the BLIT before it runs");
					bad = bad + 1;
				end
			end
			if (draw_kick) begin
				draws = draws + 1;
				if (blt_cnt != 0 || blt_kick) begin
					$display("FAIL atg_cp_kick_busy: DRAW kick while the BLIT before it runs");
					bad = bad + 1;
				end
			end
			if (st_we && st_idx < 10'h010 && (blt_cnt != 0 || blt_kick)) begin
				$display("FAIL atg_cp_kick_busy: BLT register 0x%03x written while the BLIT runs", st_idx);
				bad = bad + 1;
			end
		end
	end

	task uop_word;
		input [31:0] d;
		integer n;
		begin
			@(negedge clk);
			fw_valid = 1'b1;
			fw_data = d;
			#1;
			n = 0;
			while (!fw_ready && n < 2000) begin
				@(negedge clk);
				#1;
				n = n + 1;
			end
			if (n >= 2000) begin
				$display("FAIL atg_cp_kick_busy: the sequencer takes no micro-op");
				errors = errors + 1;
			end
		end
	endtask

	integer i;
	initial begin
		repeat (8) @(negedge clk);
		rst_n = 1'b1;
		repeat (40) @(negedge clk);

		edge_case(SRC_SEQ, 10'd0, SEQ_BLT, 1);
		edge_case(SRC_SEQ, 10'd1, SEQ_VF, 1);
		edge_case(SRC_SEQ, 10'd2, SEQ_SU, 1);
		edge_case(SRC_SEQ, 10'd3, SEQ_SU, 1);
		edge_case(SRC_SEQ, 10'd4, SEQ_RX, 1);
		edge_case(SRC_HOST, 10'd0, SEQ_BLT, 1);
		edge_case(SRC_HOST, 10'd1, SEQ_VF, 1);
		edge_case(SRC_HOST, 10'd2, SEQ_SU, 1);
		/* A STATE write of the TU: 0x200.., 0x100..0x17F, 0x180..0x18F, 0x090..0x0FF. */
		edge_case(SRC_STATE, 10'h200, SEQ_TU, 1);
		edge_case(SRC_STATE, 10'h2FF, SEQ_TU, 1);
		edge_case(SRC_STATE, 10'h100, SEQ_TU, 1);
		edge_case(SRC_STATE, 10'h180, SEQ_TU, 1);
		edge_case(SRC_STATE, 10'h090, SEQ_TU, 1);
		edge_case(SRC_STATE, 10'h000, SEQ_TU, 0);
		edge_case(SRC_STATE, 10'h080, SEQ_TU, 0);
		edge_case(SRC_STATE, 10'h190, SEQ_TU, 0);
		edge_case(SRC_STATE, 10'h300, SEQ_TU, 0);
		rop_case;

		settle;
		order_on = 1'b1;
		for (i = 0; i < 3; i = i + 1) begin
			uop_word(32'h0100_0004);	/* SET_REG: BLT registers */
			uop_word(32'h000);
			uop_word(32'h11);
			uop_word(32'h007);
			uop_word(32'h00100010);
			uop_word(32'h0200_0100);	/* BLIT */
			uop_word(32'h0300_0000);	/* DRAW */
		end
		@(negedge clk);
		fw_valid = 1'b0;
		repeat (600) @(negedge clk);
		order_on = 1'b0;
		if (blits != 3 || draws != 3) begin
			$display("FAIL atg_cp_kick_busy: %0d BLIT and %0d DRAW kicks, want 3 and 3", blits, draws);
			errors = errors + 1;
		end
		errors = errors + bad;

		if (errors == 0)
			$display("PASS atg_cp_kick_busy");
		else
			$display("FAIL atg_cp_kick_busy: %0d errors", errors);
		$finish;
	end

	initial begin
		#400000;
		$display("FAIL atg_cp_kick_busy: timeout");
		$finish;
	end
endmodule
`default_nettype wire
