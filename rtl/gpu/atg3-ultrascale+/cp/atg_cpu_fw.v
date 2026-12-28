/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_fw: The CPFW extended capability (design §2.4.10): CPFW_CTRL/
 * STATUS/IBASE/IWORDS/DBASE/DWORDS/VERSION (HCR 0x120-0x138) and
 * MBOX0-3 (0x150-0x15C), the image reload sequence, the core's run/reset,
 * and the firmware fault report.
 *
 * rst_n is the CP's core reset (CTRL.RESET).  IBASE/IWORDS/DBASE/DWORDS
 * and STATUS.READY are not reset (they survive RESET, design §2.6; READY
 * is 1 from configuration because the bitstream holds the image).
 * LOAD (CTRL[0], W1S) is taken only when open and the core is stopped or
 * held in reset: the core is held in reset, IMEM is loaded from
 * IBASE/IWORDS and DMEM from DBASE/DWORDS through atg_cpu_dma, then READY
 * (or, on an error, FAULT with READY 0 and the core kept in reset).
 * core_run = CTRL.RUN and not parked: with CTRL.HALT or halt_req, the
 * firmware finishes its packet and writes FW_STATUS with [16] PARK; the
 * core then stops, and runs on when the halt request is gone.  A core
 * fault sets FAULT, pulses fault with the PC and holds the core in reset
 * until RESET.  See spec/gpu/cp/atg_cpu_fw.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_fw (
	input wire clk,
	input wire rst_n,
	input wire por_n,
	/* HCR register snoop (from atg_cp_regs) */
	input wire hcr_we,
	input wire [9:0] hcr_widx,
	input wire [31:0] hcr_wdata,
	input wire [31:0] hcr_wmask,
	input wire [9:0] hcr_ridx,
	output reg [31:0] hcr_rdata,
	/* Window sub-bus (from atg_cpu_win) */
	input wire sb_we,
	input wire sb_re,
	input wire [5:0] sb_idx,
	input wire [31:0] sb_wdata,
	output reg [31:0] sb_rdata,
	/* To atg_cpu_dma */
	output reg ld_start,
	output reg ld_imem,
	output reg [31:0] ld_addr,
	output reg [31:0] ld_words,
	input wire ld_done,
	input wire ld_error,
	/* Core control */
	output wire core_rst_n,
	output wire core_run,
	output wire [4:0] core_run_rep,
	input wire core_stopped,
	input wire core_fault,
	input wire [31:0] core_fault_pc,
	input wire halt_req,
	input wire open,
	/* Fault (to atg_cp_ctl, source 5) */
	output reg fault,
	output reg [31:0] fault_addr,
	/* State (to diagnostics) */
	output wire [7:0] fw_curr_state
);
`include "ghci_regs.vh"
`include "atg1_regs.vh"

	localparam [9:0] R_CTRL = GHCI_CPFW_CTRL[11:2];
	localparam [9:0] R_STATUS = GHCI_CPFW_STATUS[11:2];
	localparam [9:0] R_IBASE = GHCI_CPFW_IBASE[11:2];
	localparam [9:0] R_IWORDS = GHCI_CPFW_IWORDS[11:2];
	localparam [9:0] R_DBASE = GHCI_CPFW_DBASE[11:2];
	localparam [9:0] R_DWORDS = GHCI_CPFW_DWORDS[11:2];
	localparam [9:0] R_VERSION = GHCI_CPFW_VERSION[11:2];
	localparam [9:0] R_MBOX0 = GHCI_CPFW_MBOX0[11:2];

	/* Window indices. */
	localparam [5:0] W_FW_STATUS = 6'h20;
	localparam [5:0] W_MBOX0 = 6'h21;
	localparam [5:0] W_FW_VERSION = 6'h25;

	localparam [1:0] S_IDLE = 2'd0;
	localparam [1:0] S_LOAD_I = 2'd1;
	localparam [1:0] S_LOAD_D = 2'd2;

	/* Kept registers: declared as wires from alternating byte banks below. */
	/* Cleared by RESET. */
	reg run, halt, park, fault_st, alive, held;
	reg core_stopped_r;
	reg core_run_no_hreq_r, park_and_run_r;
	reg [7:0] fw_state;
	reg [1:0] state;
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg [31:0] ibase = 32'd0, iwords = 32'd0, dbase = 32'd0, dwords = 32'd0;
	reg [31:0] version, mbox0, mbox1, mbox2, mbox3;
	wire halting = halt || halt_req;
	wire loading = state != S_IDLE;

	assign core_rst_n = !loading && !held;
	assign core_run = core_run_no_hreq_r && !(park_and_run_r && halt_req);
	assign core_run_rep = {5{core_run}};
`else
	reg [4:0] core_run_no_hreq_rep, park_and_run_rep;
	reg [3:0] tog_b, tog_cfg_b;
	reg [9:0] st_idle_c, st_load_i_c, ld_start_c;
	reg [3:0] ib_use_b, iw_use_b, db_use_b, dw_use_b;
	reg [3:0] m0_use_b, m1_use_b, m2_use_b, m3_use_b, ver_use_b;
	reg [31:0] ib_a = 32'd0, ib_b = 32'd0, iw_a = 32'd0, iw_b = 32'd0;
	reg [31:0] db_a = 32'd0, db_b = 32'd0, dw_a = 32'd0, dw_b = 32'd0;
	reg [31:0] ver_a, ver_b, m0_a, m0_b, m1_a, m1_b, m2_a, m2_b, m3_a, m3_b;
	wire [31:0] ibase = {
		ib_use_b[3] ? ib_b[31:24] : ib_a[31:24],
		ib_use_b[2] ? ib_b[23:16] : ib_a[23:16],
		ib_use_b[1] ? ib_b[15:8]  : ib_a[15:8],
		ib_use_b[0] ? ib_b[7:0]   : ib_a[7:0]
	};
	wire [31:0] iwords = {
		iw_use_b[3] ? iw_b[31:24] : iw_a[31:24],
		iw_use_b[2] ? iw_b[23:16] : iw_a[23:16],
		iw_use_b[1] ? iw_b[15:8]  : iw_a[15:8],
		iw_use_b[0] ? iw_b[7:0]   : iw_a[7:0]
	};
	wire [31:0] dbase = {
		db_use_b[3] ? db_b[31:24] : db_a[31:24],
		db_use_b[2] ? db_b[23:16] : db_a[23:16],
		db_use_b[1] ? db_b[15:8]  : db_a[15:8],
		db_use_b[0] ? db_b[7:0]   : db_a[7:0]
	};
	wire [31:0] dwords = {
		dw_use_b[3] ? dw_b[31:24] : dw_a[31:24],
		dw_use_b[2] ? dw_b[23:16] : dw_a[23:16],
		dw_use_b[1] ? dw_b[15:8]  : dw_a[15:8],
		dw_use_b[0] ? dw_b[7:0]   : dw_a[7:0]
	};
	wire [31:0] version = {
		ver_use_b[3] ? ver_b[31:24] : ver_a[31:24],
		ver_use_b[2] ? ver_b[23:16] : ver_a[23:16],
		ver_use_b[1] ? ver_b[15:8]  : ver_a[15:8],
		ver_use_b[0] ? ver_b[7:0]   : ver_a[7:0]
	};
	wire [31:0] mbox0 = {
		m0_use_b[3] ? m0_b[31:24] : m0_a[31:24],
		m0_use_b[2] ? m0_b[23:16] : m0_a[23:16],
		m0_use_b[1] ? m0_b[15:8]  : m0_a[15:8],
		m0_use_b[0] ? m0_b[7:0]   : m0_a[7:0]
	};
	wire [31:0] mbox1 = {
		m1_use_b[3] ? m1_b[31:24] : m1_a[31:24],
		m1_use_b[2] ? m1_b[23:16] : m1_a[23:16],
		m1_use_b[1] ? m1_b[15:8]  : m1_a[15:8],
		m1_use_b[0] ? m1_b[7:0]   : m1_a[7:0]
	};
	wire [31:0] mbox2 = {
		m2_use_b[3] ? m2_b[31:24] : m2_a[31:24],
		m2_use_b[2] ? m2_b[23:16] : m2_a[23:16],
		m2_use_b[1] ? m2_b[15:8]  : m2_a[15:8],
		m2_use_b[0] ? m2_b[7:0]   : m2_a[7:0]
	};
	wire [31:0] mbox3 = {
		m3_use_b[3] ? m3_b[31:24] : m3_a[31:24],
		m3_use_b[2] ? m3_b[23:16] : m3_a[23:16],
		m3_use_b[1] ? m3_b[15:8]  : m3_a[15:8],
		m3_use_b[0] ? m3_b[7:0]   : m3_a[7:0]
	};

	wire halting = halt || halt_req;
	reg [1:0] state_a, state_b, state_c, state_d, state_e, state_fa0, state_fa1;
	wire loading = state_a != S_IDLE;

	assign core_rst_n = !loading && !held;
	assign core_run = core_run_no_hreq_r && !(park_and_run_r && halt_req);
	assign core_run_rep = core_run_no_hreq_rep & ~(park_and_run_rep & {5{halt_req}});
`endif
	assign fw_curr_state = fw_state;

	reg ready = 1'b1;
	wire [31:0] status = {16'd0, fw_state, 3'd0, loading, core_stopped_r || !core_rst_n,
		alive, fault_st, ready};

	/* HCR. */
	wire hw_mbox = hcr_we && hcr_widx[9:2] == R_MBOX0[9:2];
	wire sw_mbox0 = sb_we && (sb_idx == 6'h21);
	wire sw_mbox1 = sb_we && (sb_idx == 6'h22);
	wire sw_mbox2 = sb_we && (sb_idx == 6'h23);
	wire sw_mbox3 = sb_we && (sb_idx == 6'h24);
	wire load_ok = open && (core_stopped || !core_rst_n) && !loading;
	wire load_go = hcr_we && hcr_widx == R_CTRL && hcr_wmask[GHCI_CPFW_CTRL_LOAD] &&
		hcr_wdata[GHCI_CPFW_CTRL_LOAD] && load_ok;

	/* Mailbox reads (a mux, not a function: @* must see the registers). */
	wire [1:0] hr_mi = hcr_ridx[1:0];
	wire [31:0] mbox_h = hr_mi == 2'd0 ? mbox0 : hr_mi == 2'd1 ? mbox1 :
		hr_mi == 2'd2 ? mbox2 : mbox3;

	/* A host write merged by WSTRB: (old & ~mask) | new (no function:
	 * Verilator 5.032's V3Gate stumbled on it in a board top). */
	wire [31:0] hw_keep = ~hcr_wmask;
	wire [31:0] hw_new = hcr_wdata & hcr_wmask;

	always @(*) begin
		case (hcr_ridx)
		R_CTRL: hcr_rdata = {29'd0, halt, run, loading};
		R_STATUS: hcr_rdata = status;
		R_IBASE: hcr_rdata = ibase;
		R_IWORDS: hcr_rdata = iwords;
		R_DBASE: hcr_rdata = dbase;
		R_DWORDS: hcr_rdata = dwords;
		R_VERSION: hcr_rdata = version;
		R_MBOX0, R_MBOX0 + 10'd1, R_MBOX0 + 10'd2, R_MBOX0 + 10'd3:
			hcr_rdata = mbox_h;
		default: hcr_rdata = 32'd0;
		endcase
	end

	wire fw_hit = sb_re && (sb_idx[5:3] == 3'b100);
	reg [31:0] sb_rdata_raw;
	always @(*) begin
		case (sb_idx[2:0])
		3'd0: sb_rdata_raw = status;
		3'd1: sb_rdata_raw = mbox0;
		3'd2: sb_rdata_raw = mbox1;
		3'd3: sb_rdata_raw = mbox2;
		3'd4: sb_rdata_raw = mbox3;
		3'd5: sb_rdata_raw = version;
		default: sb_rdata_raw = 32'd0;
		endcase
		sb_rdata = {32{fw_hit}} & sb_rdata_raw;
	end

	/* The kept registers: host writes only. Initialized by board reset (por_n). */
	wire [3:0] hw_mask_b = {
		|hcr_wmask[31:24],
		|hcr_wmask[23:16],
		|hcr_wmask[15:8],
		|hcr_wmask[7:0]
	};
	wire hw_ibase_w  = hcr_we && (hcr_widx == R_IBASE);
	wire hw_iwords_w = hcr_we && (hcr_widx == R_IWORDS);
	wire hw_dbase_w  = hcr_we && (hcr_widx == R_DBASE);
	wire hw_dwords_w = hcr_we && (hcr_widx == R_DWORDS);
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire nxt_run_ku  = (hcr_we && hcr_widx == R_CTRL && hcr_wmask[GHCI_CPFW_CTRL_RUN])  ? hcr_wdata[GHCI_CPFW_CTRL_RUN]  : run;
	wire nxt_halt_ku = (hcr_we && hcr_widx == R_CTRL && hcr_wmask[GHCI_CPFW_CTRL_HALT]) ? hcr_wdata[GHCI_CPFW_CTRL_HALT] : halt;
	wire nxt_park_ku = !halting ? 1'b0 :
		((state == S_IDLE && load_go) ? 1'b0 :
		((sb_we && sb_idx == W_FW_STATUS) ? sb_wdata[16] : park));
`else
	reg [1:0] loading_fa_r, held_fa_r;
`endif
	integer fb, fb_b;	/* one per always block */

	always @(posedge clk or negedge por_n) begin
		if (!por_n) begin
`ifdef SYNTH_KINTEX_ULTRASCALE
			ibase <= 32'd0;
			iwords <= 32'd0;
			dbase <= 32'd0;
			dwords <= 32'd0;
`else
			tog_cfg_b <= 4'd0;
			ib_use_b <= 4'd0; iw_use_b <= 4'd0; db_use_b <= 4'd0; dw_use_b <= 4'd0;
			ib_a <= 32'd0; ib_b <= 32'd0;
			iw_a <= 32'd0; iw_b <= 32'd0;
			db_a <= 32'd0; db_b <= 32'd0;
			dw_a <= 32'd0; dw_b <= 32'd0;
`endif
			ready <= 1'b1;
		end else begin
`ifdef SYNTH_KINTEX_ULTRASCALE
			for (fb = 0; fb < 4; fb = fb + 1) begin
				if (hw_ibase_w && hw_mask_b[fb])
					ibase[fb*8 +: 8] <= ((ibase[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);
				if (hw_iwords_w && hw_mask_b[fb])
					iwords[fb*8 +: 8] <= ((iwords[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);
				if (hw_dbase_w && hw_mask_b[fb])
					dbase[fb*8 +: 8] <= ((dbase[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);
				if (hw_dwords_w && hw_mask_b[fb])
					dwords[fb*8 +: 8] <= ((dwords[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);
			end
			if (load_go)
				ready <= 1'b0;
			else if (state == S_LOAD_D && ld_done && !ld_error)
				ready <= 1'b1;
`else
			tog_cfg_b <= ~tog_cfg_b;
			for (fb = 0; fb < 4; fb = fb + 1) begin
				if (hw_ibase_w && hw_mask_b[fb])
					ib_use_b[fb] <= tog_cfg_b[fb];
				if (hw_ibase_w && hw_mask_b[fb] && !tog_cfg_b[fb])
					ib_a[fb*8 +: 8] <= ((ibase[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);
				if (hw_ibase_w && hw_mask_b[fb] && tog_cfg_b[fb])
					ib_b[fb*8 +: 8] <= ((ibase[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);

				if (hw_iwords_w && hw_mask_b[fb])
					iw_use_b[fb] <= tog_cfg_b[fb];
				if (hw_iwords_w && hw_mask_b[fb] && !tog_cfg_b[fb])
					iw_a[fb*8 +: 8] <= ((iwords[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);
				if (hw_iwords_w && hw_mask_b[fb] && tog_cfg_b[fb])
					iw_b[fb*8 +: 8] <= ((iwords[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);

				if (hw_dbase_w && hw_mask_b[fb])
					db_use_b[fb] <= tog_cfg_b[fb];
				if (hw_dbase_w && hw_mask_b[fb] && !tog_cfg_b[fb])
					db_a[fb*8 +: 8] <= ((dbase[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);
				if (hw_dbase_w && hw_mask_b[fb] && tog_cfg_b[fb])
					db_b[fb*8 +: 8] <= ((dbase[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);

				if (hw_dwords_w && hw_mask_b[fb])
					dw_use_b[fb] <= tog_cfg_b[fb];
				if (hw_dwords_w && hw_mask_b[fb] && !tog_cfg_b[fb])
					dw_a[fb*8 +: 8] <= ((dwords[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);
				if (hw_dwords_w && hw_mask_b[fb] && tog_cfg_b[fb])
					dw_b[fb*8 +: 8] <= ((dwords[fb*8 +: 8] & hw_keep[fb*8 +: 8]) | hw_new[fb*8 +: 8]);
			end
			if (load_go)
				ready <= 1'b0;
			else if (state_b == S_LOAD_D && ld_done && !ld_error)
				ready <= 1'b1;
`endif
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
`ifdef SYNTH_KINTEX_ULTRASCALE
			version <= 32'd0;
			mbox0 <= 32'd0;
			mbox1 <= 32'd0;
			mbox2 <= 32'd0;
			mbox3 <= 32'd0;
`else
			state_a <= S_IDLE;
			state_b <= S_IDLE;
			state_c <= S_IDLE;
			state_d <= S_IDLE;
			state_e <= S_IDLE;
			state_fa0 <= S_IDLE;
			state_fa1 <= S_IDLE;
			st_idle_c <= 10'h3FF;
			st_load_i_c <= 10'd0;
			ld_start_c <= 10'd0;
			loading_fa_r <= 2'b00;
			held_fa_r <= 2'b00;
			tog_b <= 4'd0;
			m0_use_b <= 4'd0; m1_use_b <= 4'd0; m2_use_b <= 4'd0; m3_use_b <= 4'd0; ver_use_b <= 4'd0;
			ver_a <= 32'd0; ver_b <= 32'd0;
			m0_a <= 32'd0; m0_b <= 32'd0;
			m1_a <= 32'd0; m1_b <= 32'd0;
			m2_a <= 32'd0; m2_b <= 32'd0;
			m3_a <= 32'd0; m3_b <= 32'd0;
			core_run_no_hreq_rep <= 5'd0;
			park_and_run_rep <= 5'd0;
`endif
			run <= 1'b0;
			halt <= 1'b0;
			park <= 1'b0;
			fault_st <= 1'b0;
			alive <= 1'b0;
			held <= 1'b0;
			core_stopped_r <= 1'b1;
			core_run_no_hreq_r <= 1'b0;
			park_and_run_r <= 1'b0;
			fw_state <= 8'd0;
			ld_start <= 1'b0;
			ld_imem <= 1'b0;
			ld_addr <= 32'd0;
			ld_words <= 32'd0;
			fault <= 1'b0;
			fault_addr <= 32'd0;
		end else begin
			core_stopped_r <= core_stopped;
			ld_start <= 1'b0;
			fault <= 1'b0;
			if (hcr_we && hcr_widx == R_CTRL) begin
				if (hcr_wmask[GHCI_CPFW_CTRL_RUN])
					run <= hcr_wdata[GHCI_CPFW_CTRL_RUN];
				if (hcr_wmask[GHCI_CPFW_CTRL_HALT])
					halt <= hcr_wdata[GHCI_CPFW_CTRL_HALT];
			end
`ifdef SYNTH_KINTEX_ULTRASCALE
			for (fb_b = 0; fb_b < 4; fb_b = fb_b + 1) begin
				if (sw_mbox0)
					mbox0[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd0 && hw_mask_b[fb_b])
					mbox0[fb_b*8 +: 8] <= ((mbox0[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);

				if (sw_mbox1)
					mbox1[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd1 && hw_mask_b[fb_b])
					mbox1[fb_b*8 +: 8] <= ((mbox1[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);

				if (sw_mbox2)
					mbox2[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd2 && hw_mask_b[fb_b])
					mbox2[fb_b*8 +: 8] <= ((mbox2[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);

				if (sw_mbox3)
					mbox3[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd3 && hw_mask_b[fb_b])
					mbox3[fb_b*8 +: 8] <= ((mbox3[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);
			end
			if (sb_we && sb_idx == W_FW_VERSION)
				version <= sb_wdata;
			if (sb_we && sb_idx == W_FW_STATUS) begin
				fw_state <= sb_wdata[15:8];
				park <= sb_wdata[16];
				alive <= !alive;
			end
			if (!halting)
				park <= 1'b0;
			if (core_fault && !loading && !held) begin
				fault_st <= 1'b1;
				fault <= 1'b1;
				fault_addr <= core_fault_pc;
				held <= 1'b1;
			end else if ((state == S_LOAD_I || state == S_LOAD_D) && ld_done && ld_error) begin
				fault_st <= 1'b1;
				held <= 1'b1;
			end else if (state == S_IDLE && load_go) begin
				fault_st <= 1'b0;
				held <= 1'b0;
			end
			core_run_no_hreq_r <= nxt_run_ku && !(nxt_park_ku && nxt_halt_ku);
			park_and_run_r     <= nxt_run_ku && nxt_park_ku;
			if (state == S_IDLE) begin
				ld_addr  <= ibase;
				ld_words <= iwords;
			end else if (state == S_LOAD_I && !ld_start) begin
				ld_addr  <= dbase;
				ld_words <= dwords;
			end
			if (state == S_IDLE && load_go) begin
				park <= 1'b0;
				ld_start <= 1'b1;
				ld_imem <= 1'b1;
			end else if (state == S_LOAD_I) begin
				if (!ld_start)
					ld_imem <= 1'b0;
				if (ld_done && !ld_error) begin
					ld_start <= 1'b1;
					ld_imem <= 1'b0;
				end
			end
			case (state)
			S_IDLE:
				if (load_go)
					state <= S_LOAD_I;
			S_LOAD_I:
				if (ld_done)
					state <= ld_error ? S_IDLE : S_LOAD_D;
			default:	/* S_LOAD_D */
				if (ld_done)
					state <= S_IDLE;
			endcase
`else
			tog_b <= ~tog_b;
			ld_start_c <= 10'd0;
			/* Mailboxes & version: alternating byte banks keep gate/FF fanout <= 16. */
			for (fb_b = 0; fb_b < 4; fb_b = fb_b + 1) begin
				if (sw_mbox0 || (hw_mbox && hcr_widx[1:0] == 2'd0 && hw_mask_b[fb_b]))
					m0_use_b[fb_b] <= tog_b[fb_b];
				if (sw_mbox0 && !tog_b[fb_b])
					m0_a[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd0 && hw_mask_b[fb_b] && !tog_b[fb_b])
					m0_a[fb_b*8 +: 8] <= ((mbox0[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);
				if (sw_mbox0 && tog_b[fb_b])
					m0_b[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd0 && hw_mask_b[fb_b] && tog_b[fb_b])
					m0_b[fb_b*8 +: 8] <= ((mbox0[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);

				if (sw_mbox1 || (hw_mbox && hcr_widx[1:0] == 2'd1 && hw_mask_b[fb_b]))
					m1_use_b[fb_b] <= tog_b[fb_b];
				if (sw_mbox1 && !tog_b[fb_b])
					m1_a[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd1 && hw_mask_b[fb_b] && !tog_b[fb_b])
					m1_a[fb_b*8 +: 8] <= ((mbox1[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);
				if (sw_mbox1 && tog_b[fb_b])
					m1_b[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd1 && hw_mask_b[fb_b] && tog_b[fb_b])
					m1_b[fb_b*8 +: 8] <= ((mbox1[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);

				if (sw_mbox2 || (hw_mbox && hcr_widx[1:0] == 2'd2 && hw_mask_b[fb_b]))
					m2_use_b[fb_b] <= tog_b[fb_b];
				if (sw_mbox2 && !tog_b[fb_b])
					m2_a[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd2 && hw_mask_b[fb_b] && !tog_b[fb_b])
					m2_a[fb_b*8 +: 8] <= ((mbox2[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);
				if (sw_mbox2 && tog_b[fb_b])
					m2_b[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd2 && hw_mask_b[fb_b] && tog_b[fb_b])
					m2_b[fb_b*8 +: 8] <= ((mbox2[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);

				if (sw_mbox3 || (hw_mbox && hcr_widx[1:0] == 2'd3 && hw_mask_b[fb_b]))
					m3_use_b[fb_b] <= tog_b[fb_b];
				if (sw_mbox3 && !tog_b[fb_b])
					m3_a[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd3 && hw_mask_b[fb_b] && !tog_b[fb_b])
					m3_a[fb_b*8 +: 8] <= ((mbox3[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);
				if (sw_mbox3 && tog_b[fb_b])
					m3_b[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				else if (hw_mbox && hcr_widx[1:0] == 2'd3 && hw_mask_b[fb_b] && tog_b[fb_b])
					m3_b[fb_b*8 +: 8] <= ((mbox3[fb_b*8 +: 8] & hw_keep[fb_b*8 +: 8]) | hw_new[fb_b*8 +: 8]);

				if (sb_we && sb_idx == W_FW_VERSION)
					ver_use_b[fb_b] <= tog_b[fb_b];
				if (sb_we && sb_idx == W_FW_VERSION && !tog_b[fb_b])
					ver_a[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
				if (sb_we && sb_idx == W_FW_VERSION && tog_b[fb_b])
					ver_b[fb_b*8 +: 8] <= sb_wdata[fb_b*8 +: 8];
			end
			if (sb_we && sb_idx == W_FW_STATUS) begin
				fw_state <= sb_wdata[15:8];
				park <= sb_wdata[16];
				alive <= !alive;
			end
			if (!halting)
				park <= 1'b0;
			if (core_fault && !loading_fa_r[0] && !held_fa_r[0]) begin
				fault_st <= 1'b1;
				fault <= 1'b1;
				fault_addr[15:0] <= core_fault_pc[15:0];
				held <= 1'b1;
				held_fa_r <= 2'b11;
			end else if ((state_d == S_LOAD_I || state_d == S_LOAD_D) && ld_done && ld_error) begin
				fault_st <= 1'b1;
				held <= 1'b1;
				held_fa_r <= 2'b11;
			end else if (state_d == S_IDLE && load_go) begin
				fault_st <= 1'b0;
				held <= 1'b0;
				held_fa_r <= 2'b00;
			end
			if (core_fault && !loading_fa_r[1] && !held_fa_r[1])
				fault_addr[31:16] <= core_fault_pc[31:16];
			begin : b_core_run_reg
				reg nxt_run, nxt_halt, nxt_park;
				nxt_run  = (hcr_we && hcr_widx == R_CTRL && hcr_wmask[GHCI_CPFW_CTRL_RUN])  ? hcr_wdata[GHCI_CPFW_CTRL_RUN]  : run;
				nxt_halt = (hcr_we && hcr_widx == R_CTRL && hcr_wmask[GHCI_CPFW_CTRL_HALT]) ? hcr_wdata[GHCI_CPFW_CTRL_HALT] : halt;
				nxt_park = !halting ? 1'b0 :
					((state_a == S_IDLE && load_go) ? 1'b0 :
					((sb_we && sb_idx == W_FW_STATUS) ? sb_wdata[16] : park));
				core_run_no_hreq_r <= nxt_run && !(nxt_park && nxt_halt);
				park_and_run_r     <= nxt_run && nxt_park;
				core_run_no_hreq_rep <= {5{nxt_run && !(nxt_park && nxt_halt)}};
				park_and_run_rep     <= {5{nxt_run && nxt_park}};
			end
			/* Unconditional S_IDLE preload removes load_go from all 64 ld_addr/ld_words FFs (<= 7b/enable). */
			if (st_idle_c[0])                          ld_addr[6:0]    <= ibase[6:0];
			else if (st_load_i_c[0] && !ld_start_c[0]) ld_addr[6:0]    <= dbase[6:0];
			if (st_idle_c[1])                          ld_addr[13:7]   <= ibase[13:7];
			else if (st_load_i_c[1] && !ld_start_c[1]) ld_addr[13:7]   <= dbase[13:7];
			if (st_idle_c[2])                          ld_addr[20:14]  <= ibase[20:14];
			else if (st_load_i_c[2] && !ld_start_c[2]) ld_addr[20:14]  <= dbase[20:14];
			if (st_idle_c[3])                          ld_addr[26:21]  <= ibase[26:21];
			else if (st_load_i_c[3] && !ld_start_c[3]) ld_addr[26:21]  <= dbase[26:21];
			if (st_idle_c[4])                          ld_addr[31:27]  <= ibase[31:27];
			else if (st_load_i_c[4] && !ld_start_c[4]) ld_addr[31:27]  <= dbase[31:27];
			if (st_idle_c[5])                          ld_words[6:0]   <= iwords[6:0];
			else if (st_load_i_c[5] && !ld_start_c[5]) ld_words[6:0]   <= dwords[6:0];
			if (st_idle_c[6])                          ld_words[13:7]  <= iwords[13:7];
			else if (st_load_i_c[6] && !ld_start_c[6]) ld_words[13:7]  <= dwords[13:7];
			if (st_idle_c[7])                          ld_words[20:14] <= iwords[20:14];
			else if (st_load_i_c[7] && !ld_start_c[7]) ld_words[20:14] <= dwords[20:14];
			if (st_idle_c[8])                          ld_words[26:21] <= iwords[26:21];
			else if (st_load_i_c[8] && !ld_start_c[8]) ld_words[26:21] <= dwords[26:21];
			if (st_idle_c[9])                          ld_words[31:27] <= iwords[31:27];
			else if (st_load_i_c[9] && !ld_start_c[9]) ld_words[31:27] <= dwords[31:27];

			if (state_c == S_IDLE && load_go) begin
				park <= 1'b0;
				ld_start <= 1'b1;
				ld_start_c[4:0] <= 5'h1F;
				ld_imem <= 1'b1;
			end else if (state_c == S_LOAD_I) begin
				if (!ld_start)
					ld_imem <= 1'b0;
				if (ld_done && !ld_error) begin
					ld_start <= 1'b1;
					ld_start_c[4:0] <= 5'h1F;
					ld_imem <= 1'b0;
				end
			end
			if ((state_e == S_IDLE && load_go) || (state_e == S_LOAD_I && ld_done && !ld_error))
				ld_start_c[9:5] <= 5'h1F;
			if (state_d == S_IDLE && load_go)
				loading_fa_r <= 2'b11;
			else if ((state_d == S_LOAD_I && ld_done && ld_error) || (state_d == S_LOAD_D && ld_done))
				loading_fa_r <= 2'b00;

			if (state_a == S_IDLE && load_go) begin
				st_idle_c[4:0] <= 5'd0;
				st_load_i_c[4:0] <= 5'h1F;
			end else if ((state_a == S_LOAD_I && ld_done) || (state_a == S_LOAD_D && ld_done)) begin
				st_load_i_c[4:0] <= 5'd0;
				if (state_a == S_LOAD_D || ld_error)
					st_idle_c[4:0] <= 5'h1F;
			end
			if (state_b == S_IDLE && load_go) begin
				st_idle_c[9:5] <= 5'd0;
				st_load_i_c[9:5] <= 5'h1F;
			end else if ((state_b == S_LOAD_I && ld_done) || (state_b == S_LOAD_D && ld_done)) begin
				st_load_i_c[9:5] <= 5'd0;
				if (state_b == S_LOAD_D || ld_error)
					st_idle_c[9:5] <= 5'h1F;
			end

			case (state)
			S_IDLE:
				if (load_go) begin
					state <= S_LOAD_I; state_a <= S_LOAD_I; state_b <= S_LOAD_I;
					state_c <= S_LOAD_I; state_d <= S_LOAD_I; state_e <= S_LOAD_I;
					state_fa0 <= S_LOAD_I; state_fa1 <= S_LOAD_I;
				end
			S_LOAD_I:
				if (ld_done) begin
					if (ld_error) begin
						state <= S_IDLE; state_a <= S_IDLE; state_b <= S_IDLE;
						state_c <= S_IDLE; state_d <= S_IDLE; state_e <= S_IDLE;
						state_fa0 <= S_IDLE; state_fa1 <= S_IDLE;
					end else begin
						state <= S_LOAD_D; state_a <= S_LOAD_D; state_b <= S_LOAD_D;
						state_c <= S_LOAD_D; state_d <= S_LOAD_D; state_e <= S_LOAD_D;
						state_fa0 <= S_LOAD_D; state_fa1 <= S_LOAD_D;
					end
				end
			default:	/* S_LOAD_D */
				if (ld_done) begin
					state <= S_IDLE; state_a <= S_IDLE; state_b <= S_IDLE;
					state_c <= S_IDLE; state_d <= S_IDLE; state_e <= S_IDLE;
					state_fa0 <= S_IDLE; state_fa1 <= S_IDLE;
				end
			endcase
`endif
		end
	end

endmodule

`default_nettype wire
