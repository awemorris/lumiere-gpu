/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_fifo: Asynchronous BRAM Pixel AFIFO with clean 1-cycle latency
 * interfaces meeting ASIC 5nm 1.5 GHz rules (Rule 4 clean memory pipeline,
 * Rule 2 fanout <= 16, Rule 5 skid buffer isolation).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_fifo #(
	parameter W = 32,
	parameter DEPTH_LOG2 = 11
) (
	// Write domain (w_clk)
	input wire w_clk,
	input wire w_rst_n,
	input wire w_clr,
	input wire w_valid,
	output wire w_ready,
	input wire [W-1:0] w_data,

	// Read domain (r_clk)
	input wire r_clk,
	input wire r_rst_n,
	output wire r_valid,
`ifdef SYNTH_ASIC
	output wire [6:0] r_valid_vec,
`endif
	input wire r_ready,
	output wire [W-1:0] r_data,

	// Watermark count (r_clk domain)
	output wire [DEPTH_LOG2:0] r_count
);
	localparam P = DEPTH_LOG2 + 1;

	// Dual-port Block RAM (split into <=3-bit banks under SYNTH_ASIC to constrain WE fanout <= 15)
`ifdef SYNTH_ASIC
	(* ram_style = "block" *) reg [2:0] mem_s0  [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [2:0] mem_s1  [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [2:0] mem_s2  [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [2:0] mem_s3  [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [2:0] mem_s4  [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [2:0] mem_s5  [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [2:0] mem_s6  [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [2:0] mem_s7  [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [2:0] mem_s8  [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [2:0] mem_s9  [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [1:0] mem_s10 [0:(1 << DEPTH_LOG2) - 1];
`else
	(* ram_style = "block" *) reg [15:0] mem_lo [0:(1 << DEPTH_LOG2) - 1];
	(* ram_style = "block" *) reg [15:0] mem_hi [0:(1 << DEPTH_LOG2) - 1];
`endif

	(* keep = "true" *) wire w_rst_high = !w_rst_n;
	(* keep = "true" *) wire r_rst_high = !r_rst_n;

	// -------------------------------------------------------------
	// Write side (w_clk domain)
	// -------------------------------------------------------------
`ifdef SYNTH_ASIC
	(* keep = "true" *) reg [P-1:0] w_bin, w_bin_p1;
	reg [P-1:0] w_gray, w_gray_p1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray2;
	reg w_ready_r;
	(* keep = "true" *) reg w_ready_s0, w_ready_s1, w_ready_s2, w_ready_s3, w_ready_s4, w_ready_s5;
	(* keep = "true" *) reg w_ready_s6, w_ready_s7, w_ready_s8, w_ready_s9, w_ready_s10;
	(* keep = "true" *) reg w_ready_bin, w_ready_bp1, w_ready_gray;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg [P-1:0] w_bin, w_bin_p1;
	reg [P-1:0] w_gray, w_gray_p1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray2;
	reg w_ready_r;
`else
	(* max_fanout = 16 *) reg [P-1:0] w_bin, w_bin_p1;
	reg [P-1:0] w_gray, w_gray_p1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] w_rgray2;
	(* max_fanout = 16 *) reg w_ready_r;
`endif

	reg w_flushing;
	reg w_clr_tog;
	(* ASYNC_REG = "TRUE" *) reg w_ack_tog1, w_ack_tog2;
	reg r_clr_ack_tog;

	wire w_push = w_valid && w_ready_r && !w_clr && !w_flushing;
	wire [P-1:0] w_bin_p2;
	wire unused_w_co;
	am_add #(.W(P)) u_w_bin (
		.a(w_bin_p1), .b({P{1'b0}}), .ci(1'b1), .s(w_bin_p2), .co(unused_w_co)
	);
	wire [P-1:0] w_gray_p2 = w_bin_p2 ^ (w_bin_p2 >> 1);

	wire [P-1:0] full_gray = {~w_rgray2[P-1:P-2], w_rgray2[P-3:0]};
	wire w_at_full = (w_gray == full_gray);
	wire w_almost_full = (w_gray_p1 == full_gray);
	assign w_ready = w_ready_r && !w_clr && !w_flushing;

`ifdef SYNTH_KINTEX7
	wire w_push_lo, w_push_hi, w_push_bin, w_push_bp1, w_push_gray, w_push_gp1;
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wp0 (.I0(w_push), .O(w_push_lo));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wp1 (.I0(w_push), .O(w_push_hi));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wpb (.I0(w_push), .O(w_push_bin));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wpp (.I0(w_push), .O(w_push_bp1));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wpg (.I0(w_push), .O(w_push_gray));
	(* keep = "true" *) LUT1 #(.INIT(2'b10)) u_buf_wpq (.I0(w_push), .O(w_push_gp1));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire w_push_lo, w_push_hi, w_push_bin, w_push_bp1, w_push_gray, w_push_gp1;
	assign w_push_lo = w_push;
	assign w_push_hi = w_push;
	assign w_push_bin = w_push;
	assign w_push_bp1 = w_push;
	assign w_push_gray = w_push;
	assign w_push_gp1 = w_push;
`elsif SYNTH_ASIC
	wire w_push_s0  = w_valid && w_ready_s0;
	wire w_push_s1  = w_valid && w_ready_s1;
	wire w_push_s2  = w_valid && w_ready_s2;
	wire w_push_s3  = w_valid && w_ready_s3;
	wire w_push_s4  = w_valid && w_ready_s4;
	wire w_push_s5  = w_valid && w_ready_s5;
	wire w_push_s6  = w_valid && w_ready_s6;
	wire w_push_s7  = w_valid && w_ready_s7;
	wire w_push_s8  = w_valid && w_ready_s8;
	wire w_push_s9  = w_valid && w_ready_s9;
	wire w_push_s10 = w_valid && w_ready_s10;
	wire w_push_bin = w_valid && w_ready_bin;
	wire w_push_bp1 = w_valid && w_ready_bp1;
	wire w_push_gray = w_valid && w_ready_gray;
	wire w_push_gp1 = w_valid && w_ready_r;
`else
	wire w_push_lo = w_push;
	wire w_push_hi = w_push;
	wire w_push_bin = w_push;
	wire w_push_bp1 = w_push;
	wire w_push_gray = w_push;
	wire w_push_gp1 = w_push;
`endif

	// Write port (0 logic levels to RAM address pin)
`ifdef SYNTH_ASIC
	always @(posedge w_clk) begin
		if (w_push_s0)  mem_s0[w_bin[DEPTH_LOG2-1:0]]  <= w_data[2:0];
		if (w_push_s1)  mem_s1[w_bin[DEPTH_LOG2-1:0]]  <= w_data[5:3];
		if (w_push_s2)  mem_s2[w_bin[DEPTH_LOG2-1:0]]  <= w_data[8:6];
		if (w_push_s3)  mem_s3[w_bin[DEPTH_LOG2-1:0]]  <= w_data[11:9];
		if (w_push_s4)  mem_s4[w_bin[DEPTH_LOG2-1:0]]  <= w_data[14:12];
		if (w_push_s5)  mem_s5[w_bin[DEPTH_LOG2-1:0]]  <= w_data[17:15];
		if (w_push_s6)  mem_s6[w_bin[DEPTH_LOG2-1:0]]  <= w_data[20:18];
		if (w_push_s7)  mem_s7[w_bin[DEPTH_LOG2-1:0]]  <= w_data[23:21];
		if (w_push_s8)  mem_s8[w_bin[DEPTH_LOG2-1:0]]  <= w_data[26:24];
		if (w_push_s9)  mem_s9[w_bin[DEPTH_LOG2-1:0]]  <= w_data[29:27];
		if (w_push_s10) mem_s10[w_bin[DEPTH_LOG2-1:0]] <= w_data[31:30];
	end
`else
	always @(posedge w_clk) begin
		if (w_push_lo)
			mem_lo[w_bin[DEPTH_LOG2-1:0]] <= w_data[15:0];
		if (w_push_hi)
			mem_hi[w_bin[DEPTH_LOG2-1:0]] <= w_data[31:16];
	end
`endif

`ifdef SYNTH_ASIC
	wire next_w_ready = !(w_at_full || (w_push && w_almost_full));
`endif
	reg [P-1:0] r_gray;
	always @(posedge w_clk or posedge w_rst_high) begin
		if (w_rst_high) begin
			w_bin     <= {P{1'b0}};
			w_bin_p1  <= {{(P-1){1'b0}}, 1'b1};
			w_gray    <= {P{1'b0}};
			w_gray_p1 <= {{(P-1){1'b0}}, 1'b1};
			w_rgray1  <= {P{1'b0}};
			w_rgray2  <= {P{1'b0}};
			w_ready_r <= 1'b1;
			w_flushing <= 1'b0;
			w_clr_tog  <= 1'b0;
			w_ack_tog1 <= 1'b0;
			w_ack_tog2 <= 1'b0;
`ifdef SYNTH_ASIC
			w_ready_s0   <= 1'b1;
			w_ready_s1   <= 1'b1;
			w_ready_s2   <= 1'b1;
			w_ready_s3   <= 1'b1;
			w_ready_s4   <= 1'b1;
			w_ready_s5   <= 1'b1;
			w_ready_s6   <= 1'b1;
			w_ready_s7   <= 1'b1;
			w_ready_s8   <= 1'b1;
			w_ready_s9   <= 1'b1;
			w_ready_s10  <= 1'b1;
			w_ready_bin  <= 1'b1;
			w_ready_bp1  <= 1'b1;
			w_ready_gray <= 1'b1;
`endif
		end else begin
			w_rgray1   <= r_gray;
			w_rgray2   <= w_rgray1;
			w_ack_tog1 <= r_clr_ack_tog;
			w_ack_tog2 <= w_ack_tog1;
			if (w_clr) begin
				w_bin     <= {P{1'b0}};
				w_bin_p1  <= {{(P-1){1'b0}}, 1'b1};
				w_gray    <= {P{1'b0}};
				w_gray_p1 <= {{(P-1){1'b0}}, 1'b1};
				w_ready_r <= 1'b0;
				if (!w_flushing) begin
					w_flushing <= 1'b1;
					w_clr_tog  <= !w_clr_tog;
				end
`ifdef SYNTH_ASIC
				w_ready_s0   <= 1'b0; w_ready_s1   <= 1'b0; w_ready_s2   <= 1'b0;
				w_ready_s3   <= 1'b0; w_ready_s4   <= 1'b0; w_ready_s5   <= 1'b0;
				w_ready_s6   <= 1'b0; w_ready_s7   <= 1'b0; w_ready_s8   <= 1'b0;
				w_ready_s9   <= 1'b0; w_ready_s10  <= 1'b0;
				w_ready_bin  <= 1'b0; w_ready_bp1  <= 1'b0; w_ready_gray <= 1'b0;
`endif
			end else if (w_flushing) begin
				if (w_ack_tog2 == w_clr_tog) begin
					w_flushing <= 1'b0;
					w_ready_r  <= 1'b1;
`ifdef SYNTH_ASIC
					w_ready_s0   <= 1'b1; w_ready_s1   <= 1'b1; w_ready_s2   <= 1'b1;
					w_ready_s3   <= 1'b1; w_ready_s4   <= 1'b1; w_ready_s5   <= 1'b1;
					w_ready_s6   <= 1'b1; w_ready_s7   <= 1'b1; w_ready_s8   <= 1'b1;
					w_ready_s9   <= 1'b1; w_ready_s10  <= 1'b1;
					w_ready_bin  <= 1'b1; w_ready_bp1  <= 1'b1; w_ready_gray <= 1'b1;
`endif
				end
			end else begin
				if (w_push_bin)
					w_bin     <= w_bin_p1;
				if (w_push_bp1)
					w_bin_p1  <= w_bin_p2;
				if (w_push_gray)
					w_gray    <= w_gray_p1;
				if (w_push_gp1)
					w_gray_p1 <= w_gray_p2;
`ifdef SYNTH_ASIC
				w_ready_r    <= next_w_ready;
				w_ready_s0   <= next_w_ready;
				w_ready_s1   <= next_w_ready;
				w_ready_s2   <= next_w_ready;
				w_ready_s3   <= next_w_ready;
				w_ready_s4   <= next_w_ready;
				w_ready_s5   <= next_w_ready;
				w_ready_s6   <= next_w_ready;
				w_ready_s7   <= next_w_ready;
				w_ready_s8   <= next_w_ready;
				w_ready_s9   <= next_w_ready;
				w_ready_s10  <= next_w_ready;
				w_ready_bin  <= next_w_ready;
				w_ready_bp1  <= next_w_ready;
				w_ready_gray <= next_w_ready;
`else
				w_ready_r <= !(w_at_full || (w_push && w_almost_full));
`endif
			end
		end
	end

	// -------------------------------------------------------------
	// Read side (r_clk domain) - BRAM Synchronous Read
	// -------------------------------------------------------------
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg [P-1:0] r_bin;
`else
	(* max_fanout = 16 *) reg [P-1:0] r_bin;
`endif
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray1;
	(* ASYNC_REG = "TRUE" *) reg [P-1:0] r_wgray2;

	// BRAM synchronous read register (absorbed into BRAM primitive)
	reg [W-1:0] ram_rdata;
	reg ram_rvalid;

	// Unconditional direct register stage (strictly 0 logic levels from BRAM DO)
	(* keep = "true" *) reg [W-1:0] ram_pipe;
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg ram_pipe_valid;
`else
	(* max_fanout = 16 *) reg ram_pipe_valid;
`endif

	// Clean 4-entry flop buffer to isolate BRAM DO pins with strictly 0 LUTs
`ifdef SYNTH_ASIC
	(* keep = "true" *) reg [7:0] f_e0_b0, f_e0_b1, f_e0_b2, f_e0_b3;
	(* keep = "true" *) reg [7:0] f_e1_b0, f_e1_b1, f_e1_b2, f_e1_b3;
	(* keep = "true" *) reg [7:0] f_e2_b0, f_e2_b1, f_e2_b2, f_e2_b3;
	(* keep = "true" *) reg [7:0] f_e3_b0, f_e3_b1, f_e3_b2, f_e3_b3;
	(* keep = "true" *) reg [1:0] f_wptr_b0, f_wptr_b1, f_wptr_b2, f_wptr_b3;
	(* keep = "true" *) reg [1:0] f_wptr_hi_b0, f_wptr_hi_b1, f_wptr_hi_b2, f_wptr_hi_b3;
	(* keep = "true" *) reg [1:0] f_rptr_b0, f_rptr_b1, f_rptr_b2, f_rptr_b3;
	(* keep = "true" *) reg ram_pv_b0, ram_pv_b1, ram_pv_b2, ram_pv_b3;
	(* keep = "true" *) reg ram_pv_hi_b0, ram_pv_hi_b1, ram_pv_hi_b2, ram_pv_hi_b3;
	(* keep = "true" *) reg ram_pv_rd_b0, ram_pv_rd_b1, ram_pv_rd_b2, ram_pv_rd_b3;
	(* keep = "true" *) reg f_has_b0, f_has_b1, f_has_b2, f_has_b3;
	(* keep = "true" *) reg f_has_hi_b0, f_has_hi_b1, f_has_hi_b2, f_has_hi_b3;
	(* keep = "true" *) reg f_has_rd_b0, f_has_rd_b1, f_has_rd_b2, f_has_rd_b3;
	(* keep = "true" *) reg r_valid_q;
	(* keep = "true" *) reg r_valid_b0, r_valid_b1, r_valid_b2, r_valid_b3;
	(* keep = "true" *) reg [6:0] r_valid_tgen_q;
	(* keep = "true" *) reg [W-1:0] r_data_q;
`elsif SYNTH_KINTEX_ULTRASCALE
	reg [W-1:0] f_entry_0, f_entry_1, f_entry_2, f_entry_3;
`else
	(* max_fanout = 16 *) reg [W-1:0] f_entry_0, f_entry_1, f_entry_2, f_entry_3;
`endif
`ifdef SYNTH_KINTEX_ULTRASCALE
	reg [1:0] f_wptr, f_rptr;
	reg [2:0] f_count;
	reg [2:0] occ;
`else
	(* max_fanout = 16 *) reg [1:0] f_wptr, f_rptr;
	(* max_fanout = 16 *) reg [2:0] f_count;
	(* max_fanout = 16 *) reg [2:0] occ;
`endif
`ifdef SYNTH_ASIC
	(* keep = "true" *) reg occ2_m, occ2_bin, occ2_gray, occ2_ctl;
	(* keep = "true" *) reg r_valid_ren_m, r_valid_ren_bin, r_valid_ren_gray;
	(* keep = "true" *) reg ram_pv_ctl2, f_has_ctl2;
`endif

`ifdef SYNTH_ASIC
	wire r_pop = r_valid_q && r_ready;
	wire r_pop_occ = r_pop;
	wire r_pop_fc  = r_pop;
`else
	wire r_pop = r_valid && r_ready;
`endif
	(* ASYNC_REG = "TRUE" *) reg r_clr_tog1, r_clr_tog2;
	reg r_clr_tog3;
	wire r_do_clr = (r_clr_tog2 != r_clr_tog3);
	wire bram_has_data = (r_gray != r_wgray2) && !r_do_clr;

	// Zero-bubble space tracking: occ tracks total items fetched from BRAM not yet consumed
	wire fetch_space = !occ[2] || r_pop;
	wire ram_ren = bram_has_data && fetch_space;
`ifdef SYNTH_KINTEX7
	wire ram_ren_lo, ram_ren_hi, ram_ren_ctl, ram_ren_bin, ram_ren_gray;
	LUT1 #(.INIT(2'b10)) u_buf_ren_l (.I0(ram_ren), .O(ram_ren_lo));
	LUT1 #(.INIT(2'b10)) u_buf_ren_h (.I0(ram_ren), .O(ram_ren_hi));
	LUT1 #(.INIT(2'b10)) u_buf_ren_c (.I0(ram_ren), .O(ram_ren_ctl));
	LUT1 #(.INIT(2'b10)) u_buf_ren_b (.I0(ram_ren), .O(ram_ren_bin));
	LUT1 #(.INIT(2'b10)) u_buf_ren_g (.I0(ram_ren), .O(ram_ren_gray));
`elsif SYNTH_KINTEX_ULTRASCALE
	wire ram_ren_lo, ram_ren_hi, ram_ren_ctl, ram_ren_bin, ram_ren_gray;
	assign ram_ren_lo = ram_ren;
	assign ram_ren_hi = ram_ren;
	assign ram_ren_ctl = ram_ren;
	assign ram_ren_bin = ram_ren;
	assign ram_ren_gray = ram_ren;
`elsif SYNTH_ASIC
	wire ram_ren_m    = bram_has_data && (!occ2_m    || (r_valid_ren_m    && r_ready));
	wire ram_ren_bin  = bram_has_data && (!occ2_bin  || (r_valid_ren_bin  && r_ready));
	wire ram_ren_gray = bram_has_data && (!occ2_gray || (r_valid_ren_gray && r_ready));
	wire ram_ren_ctl  = bram_has_data && (!occ2_ctl  || r_pop);
	wire unused_ram_ren = ram_ren;
`else
	wire ram_ren_lo = ram_ren;
	wire ram_ren_hi = ram_ren;
	wire ram_ren_ctl = ram_ren;
	wire ram_ren_bin = ram_ren;
	wire ram_ren_gray = ram_ren;
`endif

	wire [P-1:0] r_bin_inc;
	wire unused_r_co;
	am_add #(.W(P)) u_r_bin (
		.a(r_bin), .b({P{1'b0}}), .ci(1'b1), .s(r_bin_inc), .co(unused_r_co)
	);
	wire [P-1:0] r_gray_inc = r_bin_inc ^ (r_bin_inc >> 1);
	wire [P-1:0] r_bin_next = ram_ren_bin ? r_bin_inc : r_bin;
	wire [P-1:0] r_gray_next = ram_ren_gray ? r_gray_inc : r_gray;

	// Synchronous BRAM read (0 logic levels to RAM address pin)
`ifdef SYNTH_ASIC
	always @(posedge r_clk) begin
		if (ram_ren_m) begin
			ram_rdata[2:0]   <= mem_s0[r_bin[DEPTH_LOG2-1:0]];
			ram_rdata[5:3]   <= mem_s1[r_bin[DEPTH_LOG2-1:0]];
			ram_rdata[8:6]   <= mem_s2[r_bin[DEPTH_LOG2-1:0]];
			ram_rdata[11:9]  <= mem_s3[r_bin[DEPTH_LOG2-1:0]];
			ram_rdata[14:12] <= mem_s4[r_bin[DEPTH_LOG2-1:0]];
			ram_rdata[17:15] <= mem_s5[r_bin[DEPTH_LOG2-1:0]];
			ram_rdata[20:18] <= mem_s6[r_bin[DEPTH_LOG2-1:0]];
			ram_rdata[23:21] <= mem_s7[r_bin[DEPTH_LOG2-1:0]];
			ram_rdata[26:24] <= mem_s8[r_bin[DEPTH_LOG2-1:0]];
			ram_rdata[29:27] <= mem_s9[r_bin[DEPTH_LOG2-1:0]];
			ram_rdata[31:30] <= mem_s10[r_bin[DEPTH_LOG2-1:0]];
		end
	end
`else
	always @(posedge r_clk) begin
		if (ram_ren_lo)
			ram_rdata[15:0]  <= mem_lo[r_bin[DEPTH_LOG2-1:0]];
	end

	always @(posedge r_clk) begin
		if (ram_ren_hi)
			ram_rdata[31:16] <= mem_hi[r_bin[DEPTH_LOG2-1:0]];
	end
`endif

	// Direct unconditional flop of ram_rdata (strictly 0 logic levels from BRAM DO)
	always @(posedge r_clk) begin
		ram_pipe <= ram_rdata;
	end
	always @(posedge r_clk or posedge r_rst_high) begin
		if (r_rst_high) begin
			ram_pipe_valid <= 1'b0;
`ifdef SYNTH_ASIC
			ram_pv_b0 <= 1'b0;
			ram_pv_b1 <= 1'b0;
			ram_pv_b2 <= 1'b0;
			ram_pv_b3 <= 1'b0;
			ram_pv_hi_b0 <= 1'b0;
			ram_pv_hi_b1 <= 1'b0;
			ram_pv_hi_b2 <= 1'b0;
			ram_pv_hi_b3 <= 1'b0;
			ram_pv_rd_b0 <= 1'b0;
			ram_pv_rd_b1 <= 1'b0;
			ram_pv_rd_b2 <= 1'b0;
			ram_pv_rd_b3 <= 1'b0;
			ram_pv_ctl2  <= 1'b0;
`endif
		end else if (r_do_clr) begin
			ram_pipe_valid <= 1'b0;
`ifdef SYNTH_ASIC
			ram_pv_b0 <= 1'b0;
			ram_pv_b1 <= 1'b0;
			ram_pv_b2 <= 1'b0;
			ram_pv_b3 <= 1'b0;
			ram_pv_hi_b0 <= 1'b0;
			ram_pv_hi_b1 <= 1'b0;
			ram_pv_hi_b2 <= 1'b0;
			ram_pv_hi_b3 <= 1'b0;
			ram_pv_rd_b0 <= 1'b0;
			ram_pv_rd_b1 <= 1'b0;
			ram_pv_rd_b2 <= 1'b0;
			ram_pv_rd_b3 <= 1'b0;
			ram_pv_ctl2  <= 1'b0;
`endif
		end else begin
			ram_pipe_valid <= ram_rvalid;
`ifdef SYNTH_ASIC
			ram_pv_b0 <= ram_rvalid;
			ram_pv_b1 <= ram_rvalid;
			ram_pv_b2 <= ram_rvalid;
			ram_pv_b3 <= ram_rvalid;
			ram_pv_hi_b0 <= ram_rvalid;
			ram_pv_hi_b1 <= ram_rvalid;
			ram_pv_hi_b2 <= ram_rvalid;
			ram_pv_hi_b3 <= ram_rvalid;
			ram_pv_rd_b0 <= ram_rvalid;
			ram_pv_rd_b1 <= ram_rvalid;
			ram_pv_rd_b2 <= ram_rvalid;
			ram_pv_rd_b3 <= ram_rvalid;
			ram_pv_ctl2  <= ram_rvalid;
`endif
		end
	end

`ifdef SYNTH_ASIC
	wire r_out_need_b0 = !r_valid_b0 || (r_valid_b0 && r_ready);
	wire r_out_need_b1 = !r_valid_b1 || (r_valid_b1 && r_ready);
	wire r_out_need_b2 = !r_valid_b2 || (r_valid_b2 && r_ready);
	wire r_out_need_b3 = !r_valid_b3 || (r_valid_b3 && r_ready);
	wire f_push_01_b0 = ram_pv_b0    && !(r_out_need_b0 && !f_has_b0)    && !f_wptr_b0[1];
	wire f_push_23_b0 = ram_pv_hi_b0 && !(r_out_need_b0 && !f_has_hi_b0) &&  f_wptr_hi_b0[1];
	wire f_push_01_b1 = ram_pv_b1    && !(r_out_need_b1 && !f_has_b1)    && !f_wptr_b1[1];
	wire f_push_23_b1 = ram_pv_hi_b1 && !(r_out_need_b1 && !f_has_hi_b1) &&  f_wptr_hi_b1[1];
	wire f_push_01_b2 = ram_pv_b2    && !(r_out_need_b2 && !f_has_b2)    && !f_wptr_b2[1];
	wire f_push_23_b2 = ram_pv_hi_b2 && !(r_out_need_b2 && !f_has_hi_b2) &&  f_wptr_hi_b2[1];
	wire f_push_01_b3 = ram_pv_b3    && !(r_out_need_b3 && !f_has_b3)    && !f_wptr_b3[1];
	wire f_push_23_b3 = ram_pv_hi_b3 && !(r_out_need_b3 && !f_has_hi_b3) &&  f_wptr_hi_b3[1];
	wire f_has_ctl = (f_count != 3'd0);
	wire r_out_need_ctl = !r_valid_q || r_pop;
	wire f_push_ctl  = ram_pipe_valid && !(r_out_need_ctl && !f_has_ctl);
	wire f_push_ctl2 = ram_pv_ctl2    && !(r_out_need_ctl && !f_has_ctl2);
	wire f_pop_ctl   = r_out_need_ctl && f_has_ctl;

	always @(posedge r_clk) begin
		if (f_push_01_b0 && !f_wptr_b0[0]) f_e0_b0 <= ram_pipe[7:0];
		if (f_push_01_b0 &&  f_wptr_b0[0]) f_e1_b0 <= ram_pipe[7:0];
		if (f_push_23_b0 && !f_wptr_hi_b0[0]) f_e2_b0 <= ram_pipe[7:0];
		if (f_push_23_b0 &&  f_wptr_hi_b0[0]) f_e3_b0 <= ram_pipe[7:0];

		if (f_push_01_b1 && !f_wptr_b1[0]) f_e0_b1 <= ram_pipe[15:8];
		if (f_push_01_b1 &&  f_wptr_b1[0]) f_e1_b1 <= ram_pipe[15:8];
		if (f_push_23_b1 && !f_wptr_hi_b1[0]) f_e2_b1 <= ram_pipe[15:8];
		if (f_push_23_b1 &&  f_wptr_hi_b1[0]) f_e3_b1 <= ram_pipe[15:8];

		if (f_push_01_b2 && !f_wptr_b2[0]) f_e0_b2 <= ram_pipe[23:16];
		if (f_push_01_b2 &&  f_wptr_b2[0]) f_e1_b2 <= ram_pipe[23:16];
		if (f_push_23_b2 && !f_wptr_hi_b2[0]) f_e2_b2 <= ram_pipe[23:16];
		if (f_push_23_b2 &&  f_wptr_hi_b2[0]) f_e3_b2 <= ram_pipe[23:16];

		if (f_push_01_b3 && !f_wptr_b3[0]) f_e0_b3 <= ram_pipe[31:24];
		if (f_push_01_b3 &&  f_wptr_b3[0]) f_e1_b3 <= ram_pipe[31:24];
		if (f_push_23_b3 && !f_wptr_hi_b3[0]) f_e2_b3 <= ram_pipe[31:24];
		if (f_push_23_b3 &&  f_wptr_hi_b3[0]) f_e3_b3 <= ram_pipe[31:24];
	end

	reg [7:0] f_mux_b0, f_mux_b1, f_mux_b2, f_mux_b3;
	always @(*) begin
		case (f_rptr_b0)
		2'd0: f_mux_b0 = f_e0_b0;
		2'd1: f_mux_b0 = f_e1_b0;
		2'd2: f_mux_b0 = f_e2_b0;
		2'd3: f_mux_b0 = f_e3_b0;
		endcase
		case (f_rptr_b1)
		2'd0: f_mux_b1 = f_e0_b1;
		2'd1: f_mux_b1 = f_e1_b1;
		2'd2: f_mux_b1 = f_e2_b1;
		2'd3: f_mux_b1 = f_e3_b1;
		endcase
		case (f_rptr_b2)
		2'd0: f_mux_b2 = f_e0_b2;
		2'd1: f_mux_b2 = f_e1_b2;
		2'd2: f_mux_b2 = f_e2_b2;
		2'd3: f_mux_b2 = f_e3_b2;
		endcase
		case (f_rptr_b3)
		2'd0: f_mux_b3 = f_e0_b3;
		2'd1: f_mux_b3 = f_e1_b3;
		2'd2: f_mux_b3 = f_e2_b3;
		2'd3: f_mux_b3 = f_e3_b3;
		endcase
	end

	always @(posedge r_clk or posedge r_rst_high) begin
		if (r_rst_high) begin
			r_data_q <= {W{1'b0}};
		end else begin
			if (r_out_need_b0 && (f_has_rd_b0 || ram_pv_rd_b0))
				r_data_q[7:0]   <= f_has_rd_b0 ? f_mux_b0 : ram_pipe[7:0];
			if (r_out_need_b1 && (f_has_rd_b1 || ram_pv_rd_b1))
				r_data_q[15:8]  <= f_has_rd_b1 ? f_mux_b1 : ram_pipe[15:8];
			if (r_out_need_b2 && (f_has_rd_b2 || ram_pv_rd_b2))
				r_data_q[23:16] <= f_has_rd_b2 ? f_mux_b2 : ram_pipe[23:16];
			if (r_out_need_b3 && (f_has_rd_b3 || ram_pv_rd_b3))
				r_data_q[31:24] <= f_has_rd_b3 ? f_mux_b3 : ram_pipe[31:24];
		end
	end
`else
	// Direct flop of ram_pipe into discrete slice registers
	always @(posedge r_clk) begin
		if (ram_pipe_valid) begin
			case (f_wptr)
			2'd0: f_entry_0 <= ram_pipe;
			2'd1: f_entry_1 <= ram_pipe;
			2'd2: f_entry_2 <= ram_pipe;
			2'd3: f_entry_3 <= ram_pipe;
			endcase
		end
	end
`endif

	wire [1:0] f_wptr_next, f_rptr_next;
	wire [2:0] f_cnt_inc, f_cnt_dec;
	wire [2:0] occ_inc, occ_dec;
	wire [5:0] unused_f_co;
	am_add #(.W(2)) u_fw (.a(f_wptr), .b(2'd0), .ci(1'b1), .s(f_wptr_next), .co(unused_f_co[0]));
	am_add #(.W(2)) u_fr (.a(f_rptr), .b(2'd0), .ci(1'b1), .s(f_rptr_next), .co(unused_f_co[1]));
	am_add #(.W(3)) u_fc_inc (.a(f_count), .b(3'd0), .ci(1'b1), .s(f_cnt_inc), .co(unused_f_co[2]));
	am_sub #(.W(3)) u_fc_dec (.a(f_count), .b(3'd0), .bi(1'b1), .d(f_cnt_dec), .bo(unused_f_co[3]));
	am_add #(.W(3)) u_occ_inc (.a(occ), .b(3'd0), .ci(1'b1), .s(occ_inc), .co(unused_f_co[4]));
	am_sub #(.W(3)) u_occ_dec (.a(occ), .b(3'd0), .bi(1'b1), .d(occ_dec), .bo(unused_f_co[5]));

`ifdef SYNTH_ASIC
	wire [2:0] f_count_next =
		(f_push_ctl && !f_pop_ctl) ? f_cnt_inc :
		(!f_push_ctl && f_pop_ctl) ? f_cnt_dec : f_count;
	wire next_f_has = (f_count_next != 3'd0);
	wire next_r_valid = r_out_need_ctl ? (f_has_ctl || ram_pipe_valid) : r_valid_q;
	wire [2:0] occ_next =
		(ram_ren_ctl && !r_pop_occ) ? occ_inc :
		(!ram_ren_ctl && r_pop_occ) ? occ_dec : occ;
	always @(posedge r_clk or posedge r_rst_high) begin
		if (r_rst_high) begin
			r_bin            <= {P{1'b0}};
			r_gray           <= {P{1'b0}};
			r_wgray1         <= {P{1'b0}};
			r_wgray2         <= {P{1'b0}};
			r_clr_tog1       <= 1'b0;
			r_clr_tog2       <= 1'b0;
			r_clr_tog3       <= 1'b0;
			r_clr_ack_tog    <= 1'b0;
			ram_rvalid       <= 1'b0;
			f_wptr           <= 2'd0;
			f_wptr_b0        <= 2'd0;
			f_wptr_b1        <= 2'd0;
			f_wptr_b2        <= 2'd0;
			f_wptr_b3        <= 2'd0;
			f_wptr_hi_b0     <= 2'd0;
			f_wptr_hi_b1     <= 2'd0;
			f_wptr_hi_b2     <= 2'd0;
			f_wptr_hi_b3     <= 2'd0;
			f_rptr           <= 2'd0;
			f_rptr_b0        <= 2'd0;
			f_rptr_b1        <= 2'd0;
			f_rptr_b2        <= 2'd0;
			f_rptr_b3        <= 2'd0;
			f_count          <= 3'd0;
			f_has_b0         <= 1'b0;
			f_has_b1         <= 1'b0;
			f_has_b2         <= 1'b0;
			f_has_b3         <= 1'b0;
			f_has_hi_b0      <= 1'b0;
			f_has_hi_b1      <= 1'b0;
			f_has_hi_b2      <= 1'b0;
			f_has_hi_b3      <= 1'b0;
			f_has_rd_b0      <= 1'b0;
			f_has_rd_b1      <= 1'b0;
			f_has_rd_b2      <= 1'b0;
			f_has_rd_b3      <= 1'b0;
			f_has_ctl2       <= 1'b0;
			r_valid_q        <= 1'b0;
			r_valid_b0       <= 1'b0;
			r_valid_b1       <= 1'b0;
			r_valid_b2       <= 1'b0;
			r_valid_b3       <= 1'b0;
			r_valid_tgen_q   <= 7'd0;
			r_valid_ren_m    <= 1'b0;
			r_valid_ren_bin  <= 1'b0;
			r_valid_ren_gray <= 1'b0;
			occ              <= 3'd0;
			occ2_m           <= 1'b0;
			occ2_bin         <= 1'b0;
			occ2_gray        <= 1'b0;
			occ2_ctl         <= 1'b0;
		end else if (r_do_clr) begin
			r_bin            <= {P{1'b0}};
			r_gray           <= {P{1'b0}};
			r_wgray1         <= {P{1'b0}};
			r_wgray2         <= {P{1'b0}};
			r_clr_tog1       <= w_clr_tog;
			r_clr_tog2       <= r_clr_tog1;
			r_clr_tog3       <= r_clr_tog2;
			r_clr_ack_tog    <= r_clr_tog2;
			ram_rvalid       <= 1'b0;
			f_wptr           <= 2'd0;
			f_wptr_b0        <= 2'd0; f_wptr_b1        <= 2'd0; f_wptr_b2        <= 2'd0; f_wptr_b3        <= 2'd0;
			f_wptr_hi_b0     <= 2'd0; f_wptr_hi_b1     <= 2'd0; f_wptr_hi_b2     <= 2'd0; f_wptr_hi_b3     <= 2'd0;
			f_rptr           <= 2'd0;
			f_rptr_b0        <= 2'd0; f_rptr_b1        <= 2'd0; f_rptr_b2        <= 2'd0; f_rptr_b3        <= 2'd0;
			f_count          <= 3'd0;
			f_has_b0         <= 1'b0; f_has_b1         <= 1'b0; f_has_b2         <= 1'b0; f_has_b3         <= 1'b0;
			f_has_hi_b0      <= 1'b0; f_has_hi_b1      <= 1'b0; f_has_hi_b2      <= 1'b0; f_has_hi_b3      <= 1'b0;
			f_has_rd_b0      <= 1'b0; f_has_rd_b1      <= 1'b0; f_has_rd_b2      <= 1'b0; f_has_rd_b3      <= 1'b0;
			f_has_ctl2       <= 1'b0;
			r_valid_q        <= 1'b0;
			r_valid_b0       <= 1'b0; r_valid_b1       <= 1'b0; r_valid_b2       <= 1'b0; r_valid_b3       <= 1'b0;
			r_valid_tgen_q   <= 7'd0;
			r_valid_ren_m    <= 1'b0; r_valid_ren_bin  <= 1'b0; r_valid_ren_gray <= 1'b0;
			occ              <= 3'd0;
			occ2_m           <= 1'b0; occ2_bin         <= 1'b0; occ2_gray        <= 1'b0; occ2_ctl         <= 1'b0;
		end else begin
			r_clr_tog1       <= w_clr_tog;
			r_clr_tog2       <= r_clr_tog1;
			r_bin            <= r_bin_next;
			r_gray           <= r_gray_next;
			r_wgray1         <= w_gray;
			r_wgray2         <= r_wgray1;
			ram_rvalid       <= ram_ren_ctl;

			if (f_push_ctl) begin
				f_wptr       <= f_wptr_next;
				f_wptr_b0    <= f_wptr_next;
				f_wptr_b1    <= f_wptr_next;
				f_wptr_b2    <= f_wptr_next;
				f_wptr_b3    <= f_wptr_next;
			end
			if (f_push_ctl2) begin
				f_wptr_hi_b0 <= f_wptr_next;
				f_wptr_hi_b1 <= f_wptr_next;
				f_wptr_hi_b2 <= f_wptr_next;
				f_wptr_hi_b3 <= f_wptr_next;
			end
			if (f_pop_ctl) begin
				f_rptr    <= f_rptr_next;
				f_rptr_b0 <= f_rptr_next;
				f_rptr_b1 <= f_rptr_next;
				f_rptr_b2 <= f_rptr_next;
				f_rptr_b3 <= f_rptr_next;
			end
			f_count          <= f_count_next;
			f_has_b0         <= next_f_has;
			f_has_b1         <= next_f_has;
			f_has_b2         <= next_f_has;
			f_has_b3         <= next_f_has;
			f_has_hi_b0      <= next_f_has;
			f_has_hi_b1      <= next_f_has;
			f_has_hi_b2      <= next_f_has;
			f_has_hi_b3      <= next_f_has;
			f_has_rd_b0      <= next_f_has;
			f_has_rd_b1      <= next_f_has;
			f_has_rd_b2      <= next_f_has;
			f_has_rd_b3      <= next_f_has;
			f_has_ctl2       <= next_f_has;
			r_valid_q        <= next_r_valid;
			r_valid_b0       <= next_r_valid;
			r_valid_b1       <= next_r_valid;
			r_valid_b2       <= next_r_valid;
			r_valid_b3       <= next_r_valid;
			r_valid_tgen_q   <= {7{next_r_valid}};
			r_valid_ren_m    <= next_r_valid;
			r_valid_ren_bin  <= next_r_valid;
			r_valid_ren_gray <= next_r_valid;
			occ              <= occ_next;
			occ2_m           <= occ_next[2];
			occ2_bin         <= occ_next[2];
			occ2_gray        <= occ_next[2];
			occ2_ctl         <= occ_next[2];
		end
	end

	assign r_valid = r_valid_q;
	assign r_valid_vec = r_valid_tgen_q;
	assign r_data  = r_data_q;
	wire unused_fc_asic = &{1'b0, r_pop_fc, unused_ram_ren};
`else
	always @(posedge r_clk or posedge r_rst_high) begin
		if (r_rst_high) begin
			r_bin           <= {P{1'b0}};
			r_gray          <= {P{1'b0}};
			r_wgray1        <= {P{1'b0}};
			r_wgray2        <= {P{1'b0}};
			r_clr_tog1      <= 1'b0;
			r_clr_tog2      <= 1'b0;
			r_clr_tog3      <= 1'b0;
			r_clr_ack_tog   <= 1'b0;
			ram_rvalid      <= 1'b0;
			f_wptr          <= 2'd0;
			f_rptr          <= 2'd0;
			f_count         <= 3'd0;
			occ             <= 3'd0;
		end else if (r_do_clr) begin
			r_bin           <= {P{1'b0}};
			r_gray          <= {P{1'b0}};
			r_wgray1        <= {P{1'b0}};
			r_wgray2        <= {P{1'b0}};
			r_clr_tog1      <= w_clr_tog;
			r_clr_tog2      <= r_clr_tog1;
			r_clr_tog3      <= r_clr_tog2;
			r_clr_ack_tog   <= r_clr_tog2;
			ram_rvalid      <= 1'b0;
			f_wptr          <= 2'd0;
			f_rptr          <= 2'd0;
			f_count         <= 3'd0;
			occ             <= 3'd0;
		end else begin
			r_clr_tog1      <= w_clr_tog;
			r_clr_tog2      <= r_clr_tog1;
			r_bin           <= r_bin_next;
			r_gray          <= r_gray_next;
			r_wgray1        <= w_gray;
			r_wgray2        <= r_wgray1;
			ram_rvalid      <= ram_ren_ctl;

			if (ram_pipe_valid)
				f_wptr <= f_wptr_next;

			if (r_pop)
				f_rptr <= f_rptr_next;

			case ({ram_pipe_valid, r_pop})
			2'b10: f_count <= f_cnt_inc;
			2'b01: f_count <= f_cnt_dec;
			default: ;
			endcase

			case ({ram_ren_ctl, r_pop})
			2'b10: occ <= occ_inc;
			2'b01: occ <= occ_dec;
			default: ;
			endcase
		end
	end

	reg [W-1:0] r_data_mux;
	always @(*) begin
		case (f_rptr)
		2'd0: r_data_mux = f_entry_0;
		2'd1: r_data_mux = f_entry_1;
		2'd2: r_data_mux = f_entry_2;
		2'd3: r_data_mux = f_entry_3;
		endcase
	end

	assign r_valid = (f_count != 3'd0);
	assign r_data  = r_data_mux;
`endif

	// -------------------------------------------------------------
	// Watermark calculation (r_clk domain)
	// -------------------------------------------------------------
	wire [P-1:0] w_bin_in_rclk;
	assign w_bin_in_rclk[P-1] = r_wgray2[P-1];
	genvar gi;
	generate
		for (gi = 0; gi < P - 1; gi = gi + 1) begin : g2b
			assign w_bin_in_rclk[gi] = ^r_wgray2[P-1:gi];
		end
	endgenerate

	wire [P-1:0] bram_count;
	wire unused_bram_bo;
	reg [P-1:0] w_bin_in_rclk_q, r_bin_wm_q;
	reg [P-1:0] bram_count_q;
	reg [2:0] occ_wm_q;
	always @(posedge r_clk) begin
		w_bin_in_rclk_q <= w_bin_in_rclk;
		r_bin_wm_q      <= r_bin;
		bram_count_q    <= bram_count;
		occ_wm_q        <= occ;
	end
	am_sub #(.W(P)) u_bram_count (
		.a(w_bin_in_rclk_q), .b(r_bin_wm_q), .bi(1'b0), .d(bram_count), .bo(unused_bram_bo)
	);

	wire [P-1:0] total_count;
	wire unused_tot_co;
	am_add #(.W(P)) u_tot_count (
		.a(bram_count_q), .b({{(P-3){1'b0}}, occ_wm_q}), .ci(1'b0), .s(total_count), .co(unused_tot_co)
	);

	reg [P-1:0] r_count_q;
	always @(posedge r_clk) begin
		r_count_q <= total_count;
	end

	assign r_count = r_count_q;

	wire unused_ok = &{1'b0, unused_f_co, unused_bram_bo, unused_tot_co};
endmodule

`default_nettype wire
