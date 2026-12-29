/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_win: Control window and sub-bus controller for the CP's RV32IM
 * processor.
 *
 * Checked window requests from the core's M1 stage enter a single request
 * register (wq).  Stores execute from wq on the following cycle (sb_we, own
 * register writes, or UOP_FIFO push); a UOP/UOP_LAST store waits in wq while
 * the FIFO is full (stall = 1).  Loads stay in wq for two cycles: index out on
 * s1, sb_re and value capture (with PKT_INFO take) on s2; STATE_DATA captures
 * st_rdata on the subsequent M2 cycle.  st_ridx forwards a STATE_IDX store in
 * wq directly to atg_cp_state.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_win #(
	parameter UOP_DEPTH_LOG2 = 4	/* UOP_FIFO depth log2 (16 dwords) */
) (
	input  wire        clk,
	input  wire        rst_n,
	/* Window request interface from core M1 stage */
	input  wire        w_req,
	input  wire        w_write,
	input  wire [5:0]  w_idx,
	input  wire [31:0] w_wdata,
	output wire [31:0] w_rdata,
	output wire        wq_valid,
	output wire        wq_uop,
	output wire        uop_full,
	output wire        wq_ld_s1,
	output wire        wq_ld_s2,
	/* Sub-bus to atg_cpu_dma, atg_cpu_fw, atg_cp, and atg_cp_prot */
	output wire        sb_we,
	output wire        sb_re,
	output wire [5:0]  sb_idx,
	output wire [35:0] sb_idx_rep,
	output wire [31:0] sb_wdata,
	output wire [31:0] sb_wdata_fw,
	input  wire [31:0] dma_rdata,
	input  wire [31:0] fw_rdata,
	/* Class V packet (from atg_cp_ring) */
	input  wire        v_valid,
	input  wire [31:0] v_addr,
	input  wire [31:0] v_addr_hi,
	input  wire [15:0] v_dwords,
	input  wire [7:0]  v_tag,
	input  wire [31:0] v_hdr,
	input  wire [31:0] bind_epoch,
	output reg         v_done,
	/* uops to atg_cp_seq */
	output wire        fw_valid,
	input  wire        fw_ready,
	output wire [31:0] fw_data,
	output wire        fw_last,
	output wire        fw_active,
	output wire [6:0]  fw_side,
	/* Session protection */
	input  wire [5:0]  v_slot,
	output reg  [5:0]  pkt_slot,
	/* CP state, fence, halt, and sideband */
	output wire [9:0]  st_ridx,
	input  wire [31:0] st_rdata,
	input  wire [31:0] fence_last,
	input  wire        fence_ev,
	input  wire        halt_req,
	output wire        irq,
	output reg         ev_result,
	output wire        stall,
	output reg         wdt_hold_fw,
	output reg         fw_prot_zero_done
);
	localparam [5:0] W_PKT_INFO    = 6'h02;
	localparam [5:0] W_DONE        = 6'h03;
	localparam [5:0] W_STATE_IDX   = 6'h07;
	localparam [5:0] W_STATE_DATA  = 6'h08;
	localparam [5:0] W_RESULT      = 6'h0B;
	localparam [5:0] W_IRQ         = 6'h0C;
	localparam [5:0] W_IRQ_EN      = 6'h0D;
	localparam [5:0] W_FW_PMEM_CTL = 6'h18;
	localparam [5:0] W_UOP_SELF    = 6'h32;

	localparam [UOP_DEPTH_LOG2:0] DEPTH = 1 << UOP_DEPTH_LOG2;
	localparam UDEPTH = 1 << UOP_DEPTH_LOG2;

	/* Window request register (wq). */
	reg        wq_valid_r;
	reg        wq_write_r;
	reg        wq_own_r;
	reg        wq_is_sub_r;
	reg        wq_uop_r;
	reg        wq_uop_last_r;
	reg        wq_is_st_idx_r;
	reg        wq_sb_we_r;
	reg        wq_sb_re_r;
	reg        wq_ld_s1_r;
	reg        wq_ld_s2_r;
	reg [5:0]  wq_idx_r;
	reg [31:0] wq_wdata_r;

	/* Load capture register and M2 STATE_DATA flag. */
	reg        ld_m2_state_r;
	reg [31:0] ld_rdata_r;

	/* Own registers and 64-bit cycle counter. */
	reg [9:0]  st_idx;
	reg [31:0] cycle;
	reg [31:0] cycle_hi;
	wire [31:0] cycle_n, cycle_hi_n;
	wire        cycle_co, cycle_hi_co;
	am_add #(.W(32)) u_cy_add  (.a(cycle),    .b(32'd0), .ci(1'b1), .s(cycle_n),    .co(cycle_co));
	am_add #(.W(32)) u_cyh_add (.a(cycle_hi), .b(32'd0), .ci(1'b1), .s(cycle_hi_n), .co(cycle_hi_co));

	reg [2:0]  irq_en;
	reg        fence_pend;
	reg        taken;
	reg        done_pend;
	reg        done_sent;
	reg        self_next;

	wire       pkt      = v_valid && !done_sent;
	wire       pkt_info = pkt && !done_pend;
	wire [2:0] cause    = {halt_req, fence_pend, pkt && !taken};

	/* UOP FIFO in distributed RAM. */
	reg                       uop_full_r;
	reg                       uop_valid_r;
	reg [UOP_DEPTH_LOG2:0]    uop_free_r;
	reg [UOP_DEPTH_LOG2:0]    uop_cnt;
	reg [UOP_DEPTH_LOG2-1:0]  uop_wp;
	reg [UOP_DEPTH_LOG2-1:0]  uop_rp;

	wire uop_push = wq_uop_r && !uop_full_r;
	wire uop_pop  = uop_valid_r && fw_ready;

	wire [UOP_DEPTH_LOG2-1:0] uop_wp_n, uop_rp_n;
	wire [UOP_DEPTH_LOG2:0]   uop_cnt_dec, uop_cnt_inc, uop_free_dec, uop_free_inc;
	wire unused_uwp_co, unused_urp_co, unused_ucd_bo, unused_uci_co, unused_ufd_bo, unused_ufi_co;

	am_add #(.W(UOP_DEPTH_LOG2)) u_uwp_inc (
		.a(uop_wp), .b({UOP_DEPTH_LOG2{1'b0}}), .ci(1'b1), .s(uop_wp_n), .co(unused_uwp_co)
	);
	am_add #(.W(UOP_DEPTH_LOG2)) u_urp_inc (
		.a(uop_rp), .b({UOP_DEPTH_LOG2{1'b0}}), .ci(1'b1), .s(uop_rp_n), .co(unused_urp_co)
	);
	am_sub #(.W(UOP_DEPTH_LOG2 + 1)) u_uc_dec (
		.a(uop_cnt), .b({{UOP_DEPTH_LOG2{1'b0}}, 1'b1}), .bi(1'b0), .d(uop_cnt_dec), .bo(unused_ucd_bo)
	);
	am_add #(.W(UOP_DEPTH_LOG2 + 1)) u_uc_inc (
		.a(uop_cnt), .b({{UOP_DEPTH_LOG2{1'b0}}, 1'b0}), .ci(1'b1), .s(uop_cnt_inc), .co(unused_uci_co)
	);
	am_sub #(.W(UOP_DEPTH_LOG2 + 1)) u_uf_dec (
		.a(uop_free_r), .b({{UOP_DEPTH_LOG2{1'b0}}, 1'b1}), .bi(1'b0), .d(uop_free_dec), .bo(unused_ufd_bo)
	);
	am_add #(.W(UOP_DEPTH_LOG2 + 1)) u_uf_inc (
		.a(uop_free_r), .b({{UOP_DEPTH_LOG2{1'b0}}, 1'b0}), .ci(1'b1), .s(uop_free_inc), .co(unused_ufi_co)
	);

	wire uop_valid_n = uop_push ? 1'b1 :
		(uop_pop ? (uop_cnt != {{UOP_DEPTH_LOG2{1'b0}}, 1'b1}) : uop_valid_r);
	wire uop_full_n = uop_full_r ? !uop_pop :
		(uop_push && !uop_pop && (uop_free_r == {{UOP_DEPTH_LOG2{1'b0}}, 1'b1}));

	(* ram_style = "distributed" *) reg [39:0] uop_mem [0:UDEPTH-1];
	always @(posedge clk) begin
		if (uop_push)
			uop_mem[uop_wp] <= {self_next, pkt_slot, wq_uop_last_r, wq_wdata_r};
	end
	assign {fw_side, fw_last, fw_data} = uop_mem[uop_rp];

	/* wq entry and execution controls. */
	wire wq_hold  = wq_uop_r && uop_full_r;
	wire wq_busy  = wq_hold || wq_ld_s1_r || wq_ld_s2_r;
	wire wq_enter = w_req && !wq_busy;
	wire own_wr   = wq_valid_r && wq_write_r && wq_own_r;

	/* Outputs. */
	assign w_rdata     = ld_rdata_r;
	assign wq_valid    = wq_valid_r;
	assign wq_uop      = wq_uop_r;
	assign uop_full    = uop_full_r;
	assign wq_ld_s1    = wq_ld_s1_r;
	assign wq_ld_s2    = wq_ld_s2_r;

	assign fw_valid    = uop_valid_r;
	assign fw_active   = pkt;
	assign stall       = wq_uop_r && uop_full_r;
	assign irq         = |(cause & irq_en);
	assign st_ridx     = (wq_valid_r && wq_is_st_idx_r) ? wq_wdata_r[9:0] : st_idx;

	assign sb_we       = wq_sb_we_r;
	assign sb_re       = wq_sb_re_r;
	assign sb_idx      = wq_idx_r;
	assign sb_idx_rep  = {6{wq_idx_r}};
	assign sb_wdata    = wq_wdata_r;
	assign sb_wdata_fw = wq_wdata_r;

	reg [31:0] own_rdata_c;
	always @(*) begin
		case (wq_idx_r[3:0])
		4'h0:    own_rdata_c = v_addr;
		4'h1:    own_rdata_c = {16'd0, v_dwords};
		4'h2:    own_rdata_c = {pkt_info, 23'd0, v_tag};
		4'h4:    own_rdata_c = cycle_hi;
		4'h5:    own_rdata_c = v_addr_hi;
		4'h6:    own_rdata_c = {{(31 - UOP_DEPTH_LOG2){1'b0}}, uop_free_r};
		4'h7:    own_rdata_c = {22'd0, st_idx};
		4'h8:    own_rdata_c = st_rdata;
		4'h9:    own_rdata_c = fence_last;
		4'hA:    own_rdata_c = cycle;
		4'hC:    own_rdata_c = {29'd0, cause};
		4'hD:    own_rdata_c = {29'd0, irq_en};
		4'hE:    own_rdata_c = v_hdr;
		4'hF:    own_rdata_c = bind_epoch;
		default: own_rdata_c = 32'd0;
		endcase
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wq_valid_r        <= 1'b0;
			wq_write_r        <= 1'b0;
			wq_own_r          <= 1'b0;
			wq_is_sub_r       <= 1'b0;
			wq_uop_r          <= 1'b0;
			wq_uop_last_r     <= 1'b0;
			wq_is_st_idx_r    <= 1'b0;
			wq_sb_we_r        <= 1'b0;
			wq_sb_re_r        <= 1'b0;
			wq_ld_s1_r        <= 1'b0;
			wq_ld_s2_r        <= 1'b0;
			wq_idx_r          <= 6'd0;
			wq_wdata_r        <= 32'd0;
			ld_m2_state_r     <= 1'b0;
			ld_rdata_r        <= 32'd0;
			st_idx            <= 10'd0;
			cycle             <= 32'd0;
			cycle_hi          <= 32'd0;
			irq_en            <= 3'd0;
			fence_pend        <= 1'b0;
			taken             <= 1'b0;
			done_pend         <= 1'b0;
			done_sent         <= 1'b0;
			v_done            <= 1'b0;
			ev_result         <= 1'b0;
			pkt_slot          <= 6'd0;
			self_next         <= 1'b0;
			wdt_hold_fw       <= 1'b0;
			fw_prot_zero_done <= 1'b0;
			uop_full_r        <= 1'b0;
			uop_valid_r       <= 1'b0;
			uop_free_r        <= DEPTH;
			uop_wp            <= {UOP_DEPTH_LOG2{1'b0}};
			uop_rp            <= {UOP_DEPTH_LOG2{1'b0}};
			uop_cnt           <= {(UOP_DEPTH_LOG2 + 1){1'b0}};
		end else begin
			/* UOP FIFO pointers and occupancy. */
			uop_full_r  <= uop_full_n;
			uop_valid_r <= uop_valid_n;
			if (uop_push)
				uop_wp <= uop_wp_n;
			if (uop_pop)
				uop_rp <= uop_rp_n;
			if (uop_push && !uop_pop) begin
				uop_cnt    <= uop_cnt_inc;
				uop_free_r <= uop_free_dec;
			end else if (!uop_push && uop_pop) begin
				uop_cnt    <= uop_cnt_dec;
				uop_free_r <= uop_free_inc;
			end

			/* 64-bit cycle counter. */
			cycle <= cycle_n;
			if (cycle_co)
				cycle_hi <= cycle_hi_n;

			/* Single-cycle pulses. */
			v_done        <= 1'b0;
			ev_result     <= 1'b0;
			wq_sb_we_r    <= 1'b0;
			wq_sb_re_r    <= wq_ld_s1_r && wq_is_sub_r;
			ld_m2_state_r <= wq_ld_s2_r && wq_own_r && (wq_idx_r == W_STATE_DATA);

			/* Load data capture (s2 for normal registers, M2 for STATE_DATA). */
			if (wq_ld_s2_r)
				ld_rdata_r <= wq_is_sub_r ? (dma_rdata | fw_rdata) : own_rdata_c;
			else if (ld_m2_state_r)
				ld_rdata_r <= st_rdata;

			/* Window request register progression. */
			if (wq_ld_s1_r) begin
				wq_ld_s1_r <= 1'b0;
				wq_ld_s2_r <= 1'b1;
			end else if (wq_ld_s2_r) begin
				wq_ld_s2_r <= 1'b0;
				wq_valid_r <= 1'b0;
			end else if (!wq_hold) begin
				if (wq_enter) begin
					wq_valid_r     <= 1'b1;
					wq_write_r     <= w_write;
					wq_idx_r       <= w_idx;
					wq_wdata_r     <= w_wdata;
					wq_own_r       <= !w_idx[5] && !w_idx[4];
					wq_is_sub_r    <= w_idx[5] || w_idx[4];
					wq_uop_r       <= w_write && (w_idx[5:1] == 5'b00010);
					wq_uop_last_r  <= w_idx[0];
					wq_is_st_idx_r <= w_write && (w_idx == W_STATE_IDX);
					wq_sb_we_r     <= w_write && (w_idx[5] || w_idx[4]);
					wq_ld_s1_r     <= !w_write;
					wq_ld_s2_r     <= 1'b0;
				end else begin
					wq_valid_r     <= 1'b0;
					wq_write_r     <= 1'b0;
					wq_uop_r       <= 1'b0;
					wq_is_st_idx_r <= 1'b0;
					wq_ld_s1_r     <= 1'b0;
					wq_ld_s2_r     <= 1'b0;
				end
			end

			/* Own register writes from wq. */
			if (own_wr && (wq_idx_r == W_STATE_IDX))
				st_idx <= wq_wdata_r[9:0];
			if (own_wr && (wq_idx_r == W_IRQ_EN))
				irq_en <= wq_wdata_r[2:0];
			if (own_wr && (wq_idx_r == W_RESULT))
				ev_result <= 1'b1;
			if (fence_ev)
				fence_pend <= 1'b1;
			else if (own_wr && (wq_idx_r == W_IRQ) && wq_wdata_r[1])
				fence_pend <= 1'b0;

			/* PKT_INFO read side-effect on the capture cycle (s2). */
			if (wq_ld_s2_r && wq_own_r && (wq_idx_r == W_PKT_INFO) && pkt_info) begin
				taken    <= 1'b1;
				pkt_slot <= v_slot;
			end

			/* Sub-bus write snoops. */
			if (wq_sb_we_r && (wq_idx_r == W_UOP_SELF))
				self_next <= wq_wdata_r[0];
			else if (uop_push && wq_uop_last_r)
				self_next <= 1'b0;
			if (wq_sb_we_r && (wq_idx_r == W_FW_PMEM_CTL)) begin
				wdt_hold_fw       <= wq_wdata_r[0];
				fw_prot_zero_done <= wq_wdata_r[1];
			end

			/* Packet completion handshake. */
			if (own_wr && (wq_idx_r == W_DONE) && pkt)
				done_pend <= 1'b1;
			if (done_pend && !uop_valid_r) begin
				v_done    <= 1'b1;
				done_pend <= 1'b0;
				taken     <= 1'b0;
				done_sent <= 1'b1;
				pkt_slot  <= 6'd0;
			end
			if (!v_valid)
				done_sent <= 1'b0;
		end
	end

	wire unused_ok = &{1'b0, cycle_hi_co, unused_uwp_co, unused_urp_co,
		unused_ucd_bo, unused_uci_co, unused_ufd_bo, unused_ufi_co};
endmodule

`default_nettype wire
