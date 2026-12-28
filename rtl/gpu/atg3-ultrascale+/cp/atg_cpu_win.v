/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpu_win: The CPU's data-bus decoder and control window: routes
 * loads/stores to DMEM or to the window registers (class V packet,
 * UOP_FIFO, STATE read, FENCE_LAST, cycle counter, RESULT, interrupt), and
 * the sub-bus to atg_cpu_dma and atg_cpu_fw.
 *
 * Every access is taken in one cycle and answered (d_ready) the next; a
 * UOP/UOP_LAST write waits there while the FIFO is full (stall = 1).
 * Decode of d_addr: 0x0002_xxxx DMEM (m_* in the cycle it is taken, the
 * load data is m_rdata in the answer cycle); 0xF000_00xx the window, word
 * index d_addr[7:2] (whole words; d_be is ignored), acted on in the
 * answer cycle from registered copies: 0x00-0x0F this module's registers,
 * 0x10-0x3F the sub-bus (one-cycle sb_we/sb_re, read data in that cycle);
 * anything else answers with 0 and drops a store.
 *
 * Class V packet: PKT_INFO[31] = v_valid until DONE is written (then 0
 * until v_valid falls, also while DONE waits for the FIFO); reading
 * PKT_INFO with [31] = 1 takes the packet (its interrupt cause goes
 * away).  DONE pulses v_done once the UOP_FIFO is empty.  fw_active is
 * v_valid until v_done: the sequencer takes µops only while a packet is
 * open, the packet's last ones too.  irq = |(IRQ & IRQ_EN): [0] packet waiting and not taken,
 * [1] fence event (sticky, W1C), [2] halt_req.
 *
 * Session protection: taking the packet (PKT_INFO) latches its slot
 * (v_slot, the CP's SLOT_MAP of v_tag) into pkt_slot, which v_done clears;
 * a write of UOP_SELF (sub-bus 0x32, [0]) marks the next µop packet SELF
 * (the firmware's own wait) until its UOP_LAST.  Each UOP_FIFO entry keeps
 * {SELF, pkt_slot} of its write, given with the FIFO's head on fw_side:
 * a µop written outside a packet has slot 0.
 * See spec/gpu/cp/atg_cpu_win.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cpu_win #(
	parameter UOP_DEPTH_LOG2 = 4	/* UOP_FIFO depth log2 (16 dwords) */
) (
	input wire clk,
	input wire rst_n,
	/* Core data port */
	input wire d_valid,
	input wire d_write,
	input wire [31:0] d_addr,
	input wire [31:0] d_wdata,
	input wire [3:0] d_be,
	output wire d_ready,
	output reg [31:0] d_rdata,
	/* DMEM data port (atg_cpu_mem) */
	output wire m_en,
	output wire [3:0] m_we,
	output wire [31:0] m_addr,
	output wire [31:0] m_wdata,
	input wire [31:0] m_rdata,
	/* Sub-bus to atg_cpu_dma and atg_cpu_fw */
	output wire sb_we,
	output wire sb_re,
	output wire [5:0] sb_idx,
	output wire [35:0] sb_idx_rep,
	output wire [31:0] sb_wdata,
	output wire [31:0] sb_wdata_fw,
	input wire [31:0] dma_rdata,
	input wire [31:0] fw_rdata,
	/* Class V packet (from atg_cp_ring) */
	input wire v_valid,
	input wire [31:0] v_addr,
	input wire [31:0] v_addr_hi,
	input wire [15:0] v_dwords,
	input wire [7:0] v_tag,
	input wire [31:0] v_hdr,
	input wire [31:0] bind_epoch,
	output reg v_done,
	/* µops to atg_cp_seq */
	output wire fw_valid,
	input wire fw_ready,
	output wire [31:0] fw_data,
	output wire fw_last,
	output wire fw_active,
	output wire [6:0] fw_side,	/* the head's {SELF, slot} */
	/* Session protection */
	input wire [5:0] v_slot,	/* SLOT_MAP[v_tag] */
	output reg [5:0] pkt_slot,	/* the taken packet's slot (0: none) */
	/* Other */
	output wire [9:0] st_ridx,
	input wire [31:0] st_rdata,
	input wire [31:0] fence_last,
	input wire fence_ev,
	input wire halt_req,
	output wire irq,
	output reg ev_result,
	output wire stall,
	output reg wdt_hold_fw,
	output reg fw_prot_zero_done
);
	/* Window word indices. */
	localparam [5:0] W_PKT_ADDR = 6'h00;
	localparam [5:0] W_PKT_DWORDS = 6'h01;
	localparam [5:0] W_PKT_INFO = 6'h02;
	localparam [5:0] W_DONE = 6'h03;
	localparam [5:0] W_UOP = 6'h04;
	localparam [5:0] W_UOP_LAST = 6'h05;
	localparam [5:0] W_UOP_SELF = 6'h32;	/* sub-bus, also seen here */
	localparam [5:0] W_FW_PMEM_CTL = 6'h18;	/* sub-bus write: [0]=wdt_hold_fw, [1]=fw_prot_zero_done */
	localparam [5:0] W_UOP_FREE = 6'h06;
	localparam [5:0] W_STATE_IDX = 6'h07;
	localparam [5:0] W_STATE_DATA = 6'h08;
	localparam [5:0] W_FENCE_LAST = 6'h09;
	localparam [5:0] W_CYCLE = 6'h0A;
	localparam [5:0] W_RESULT = 6'h0B;
	localparam [5:0] W_IRQ = 6'h0C;
	localparam [5:0] W_IRQ_EN = 6'h0D;

	localparam [UOP_DEPTH_LOG2:0] DEPTH = 1 << UOP_DEPTH_LOG2;

	/* Access FSM: IDLE takes the access (DMEM is accessed there, so its
	 * data is ready a cycle later) and registers its address and data; ACK
	 * does the window's work from those registers and answers (d_ready),
	 * or waits while a UOP write finds the FIFO full.  Nothing in the
	 * answer path depends on d_addr in the same cycle (timing). */
	localparam [2:0] S_IDLE  = 3'd0;
	localparam [2:0] S_DMEM  = 3'd1;
	localparam [2:0] S_ACK   = 3'd2;
	localparam [2:0] S_SUB   = 3'd3;
	localparam [2:0] S_SUB2  = 3'd4;
	localparam [2:0] S_DMEM2 = 3'd5;

`ifdef SYNTH_KINTEX_ULTRASCALE
	localparam UDEPTH = 1 << UOP_DEPTH_LOG2;

	reg [2:0] state;
	reg is_idle_r, ack_r, sub_rd_r, sb_we_r, sb_re_r;
	reg q_dmem_r, q_unmapped_r, q_own, q_sub_r, q_write_r;
	reg [5:0] q_idx;
	reg [31:0] q_wdata;
	reg [15:0] q_addr;
	reg q_uop_r, q_uop_last;
	reg m_en_r;
	reg [3:0] m_we_r;
	reg [31:0] sub_rdata_r;

	wire in_dmem = (d_addr[31:16] == 16'h0002);
	wire in_win  = (d_addr[31:8]  == 24'hF00000);
	wire [5:0] idx = d_addr[7:2];
	wire take = d_valid && is_idle_r;

	/* Registers and 32-bit carry-chain cycle counters. */
	reg [9:0] st_idx;
	reg [31:0] cycle, cycle_hi;
	wire [31:0] cycle_n, cycle_hi_n;
	wire cycle_co, cycle_hi_co;
	am_add #(.W(32)) u_cy_add  (.a(cycle),    .b(32'd0), .ci(1'b1), .s(cycle_n),    .co(cycle_co));
	am_add #(.W(32)) u_cyh_add (.a(cycle_hi), .b(32'd0), .ci(1'b1), .s(cycle_hi_n), .co(cycle_hi_co));

	reg [2:0] irq_en;
	reg fence_pend, taken, done_pend, done_sent, self_next;

	wire pkt      = v_valid && !done_sent;
	wire pkt_info = pkt && !done_pend;
	wire [2:0] cause = {halt_req, fence_pend, pkt && !taken};

	/* Single-array distributed RAM UOP FIFO. */
	reg uop_full_r, uop_valid_r;
	reg [UOP_DEPTH_LOG2:0] uop_free_r, uop_cnt;
	reg [UOP_DEPTH_LOG2-1:0] uop_wp, uop_rp;
	wire uop_push = q_uop_r && !uop_full_r;
	wire uop_pop  = uop_valid_r && fw_ready;

	wire [UOP_DEPTH_LOG2-1:0] uop_wp_n, uop_rp_n;
	wire [UOP_DEPTH_LOG2:0] uop_cnt_dec, uop_cnt_inc, uop_free_dec, uop_free_inc;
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
			uop_mem[uop_wp] <= {self_next, pkt_slot, q_uop_last, q_wdata};
	end
	assign {fw_side, fw_last, fw_data} = uop_mem[uop_rp];

	assign fw_valid    = uop_valid_r;
	assign fw_active   = pkt;
	assign stall       = ack_r && q_uop_r && uop_full_r;
	assign irq         = |(cause & irq_en);
	assign st_ridx     = st_idx;
	assign d_ready     = ack_r && !(q_uop_r && uop_full_r);

	assign m_en        = m_en_r;
	assign m_we        = m_we_r;
	assign m_addr      = {16'd0, q_addr};
	assign m_wdata     = q_wdata;

	assign sb_we       = sb_we_r;
	assign sb_re       = sb_re_r;
	assign sb_idx      = q_idx;
	assign sb_idx_rep  = {6{q_idx}};
	assign sb_wdata    = q_wdata;
	assign sb_wdata_fw = q_wdata;

	reg [31:0] own_rdata_c;
	always @(*) begin
		case (q_idx[3:0])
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

	always @(*) begin
		d_rdata = (q_write_r || q_unmapped_r) ? 32'd0 : (q_dmem_r ? m_rdata : sub_rdata_r);
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
			is_idle_r <= 1'b1;
			ack_r <= 1'b0;
			sub_rd_r <= 1'b0;
			sb_we_r <= 1'b0;
			sb_re_r <= 1'b0;
			q_dmem_r <= 1'b0;
			q_unmapped_r <= 1'b0;
			q_own <= 1'b0;
			q_sub_r <= 1'b0;
			q_write_r <= 1'b0;
			q_idx <= 6'd0;
			q_wdata <= 32'd0;
			q_addr <= 16'd0;
			q_uop_r <= 1'b0;
			q_uop_last <= 1'b0;
			m_en_r <= 1'b0;
			m_we_r <= 4'd0;
			sub_rdata_r <= 32'd0;
			st_idx <= 10'd0;
			cycle <= 32'd0;
			cycle_hi <= 32'd0;
			irq_en <= 3'd0;
			fence_pend <= 1'b0;
			taken <= 1'b0;
			done_pend <= 1'b0;
			done_sent <= 1'b0;
			v_done <= 1'b0;
			ev_result <= 1'b0;
			pkt_slot <= 6'd0;
			self_next <= 1'b0;
			wdt_hold_fw <= 1'b0;
			fw_prot_zero_done <= 1'b0;
			uop_full_r <= 1'b0;
			uop_valid_r <= 1'b0;
			uop_free_r <= DEPTH;
			uop_wp <= {UOP_DEPTH_LOG2{1'b0}};
			uop_rp <= {UOP_DEPTH_LOG2{1'b0}};
			uop_cnt <= {(UOP_DEPTH_LOG2 + 1){1'b0}};
		end else begin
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

			cycle <= cycle_n;
			if (cycle_co)
				cycle_hi <= cycle_hi_n;

			v_done    <= 1'b0;
			ev_result <= 1'b0;
			m_en_r    <= 1'b0;
			m_we_r    <= 4'd0;
			sb_we_r   <= 1'b0;
			sb_re_r   <= 1'b0;

			if (take) begin
				q_idx        <= idx;
				q_wdata      <= d_wdata;
				q_addr       <= d_addr[15:0];
				q_dmem_r     <= in_dmem;
				q_unmapped_r <= !in_dmem && !in_win;
				q_own        <= in_win && !idx[5] && !idx[4];
				q_sub_r      <= in_win && (idx[5] || idx[4]);
				q_write_r    <= d_write;
				q_uop_last   <= idx[0];
				m_en_r       <= in_dmem;
				m_we_r       <= (in_dmem && d_write) ? d_be : 4'd0;
				sb_we_r      <= !in_dmem && d_write && in_win && (idx[5] || idx[4]);
				sb_re_r      <= !in_dmem && !d_write && in_win && (idx[5] || idx[4]);
			end

			if (state == S_SUB)
				sub_rdata_r <= q_sub_r ? (dma_rdata | fw_rdata) : own_rdata_c;

			case (state)
			S_IDLE: begin
				if (d_valid) begin
					is_idle_r <= 1'b0;
					ack_r     <= !in_dmem && !(!d_write && in_win);
					sub_rd_r  <= 1'b0;
					q_uop_r   <= in_win && d_write && (idx[5:1] == 5'b00010);
					state     <= in_dmem ? S_DMEM : (!d_write && in_win ? S_SUB : S_ACK);
				end
			end
			S_DMEM: begin
				state <= S_DMEM2;
			end
			S_DMEM2: begin
				state <= S_ACK;
				ack_r <= 1'b1;
			end
			S_SUB: begin
				state    <= S_SUB2;
				sub_rd_r <= 1'b1;
			end
			S_SUB2: begin
				state    <= S_ACK;
				sub_rd_r <= 1'b0;
				ack_r    <= 1'b1;
			end
			S_ACK: begin
				if (!stall) begin
					q_uop_r   <= 1'b0;
					state     <= S_IDLE;
					is_idle_r <= 1'b1;
					ack_r     <= 1'b0;
				end
			end
			default: begin
				state     <= S_IDLE;
				is_idle_r <= 1'b1;
			end
			endcase

			if (ack_r && q_write_r && q_own && (q_idx == W_STATE_IDX))
				st_idx <= q_wdata[9:0];
			if (ack_r && q_write_r && q_own && (q_idx == W_IRQ_EN))
				irq_en <= q_wdata[2:0];
			if (ack_r && q_write_r && q_own && (q_idx == W_RESULT))
				ev_result <= 1'b1;
			if (fence_ev)
				fence_pend <= 1'b1;
			else if (ack_r && q_write_r && q_own && (q_idx == W_IRQ) && q_wdata[1])
				fence_pend <= 1'b0;
			if (sub_rd_r && !q_write_r && q_own && (q_idx == W_PKT_INFO) && pkt_info) begin
				taken    <= 1'b1;
				pkt_slot <= v_slot;
			end
			if (sb_we && q_idx == W_UOP_SELF)
				self_next <= q_wdata[0];
			else if (ack_r && q_uop_r && !uop_full_r && q_uop_last)
				self_next <= 1'b0;
			if (sb_we && q_idx == W_FW_PMEM_CTL) begin
				wdt_hold_fw       <= q_wdata[0];
				fw_prot_zero_done <= q_wdata[1];
			end
			if (ack_r && q_write_r && q_own && (q_idx == W_DONE) && pkt)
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

	wire unused_ok = &{1'b0, d_addr[1:0], cycle_hi_co, unused_uwp_co, unused_urp_co,
		unused_ucd_bo, unused_uci_co, unused_ufd_bo, unused_ufi_co};
`else

	reg [2:0] state;
	reg is_idle_r, ack_r, sub_cap_r, sub_rd_r, sb_we_r, sb_re_r;
	reg [20:0] is_idle_g;
	reg [2:0]  st_sub_g;
	reg [3:0]  sub_rd_g;
	reg [7:0]  ack_g;
	reg [3:0]  q_idx_lo0_r, q_idx_lo1_r, q_idx_hi0_r, q_idx_hi1_r;
	reg [3:0]  q_dmem_b, q_unmapped_b;
	reg q_dmem_ctl, q_own;
	reg [3:0]  q_sub_b;
	reg [3:0]  q_write_b;
	reg q_write_ctl;
	reg [5:0] q_idx;
	reg [5:0] sb_idx_r;
	reg [35:0] sb_idx_rep_r;
	reg [31:0] q_wdata_m, q_wdata_sb, q_wdata_sb_fw, q_wdata_uop;
	reg [31:0] q_addr;
	reg [3:0]  q_be;
	reg [31:0] q_rdata;

	wire [3:0] d_addr_hi_eq = {
		(d_addr[31:28] == 4'hF),
		(d_addr[27:24] == 4'h0),
		(d_addr[23:20] == 4'h0),
		(d_addr[19:16] == 4'h0)
	};
	wire in_dmem = (d_addr[31:28] == 4'h0) && d_addr_hi_eq[2] && d_addr_hi_eq[1] && (d_addr[19:16] == 4'h2);
	wire in_win  = (&d_addr_hi_eq) && (d_addr[15:12] == 4'h0) && (d_addr[11:8] == 4'h0);
	wire [5:0] idx = d_addr[7:2];
	wire take = d_valid && is_idle_r;
	wire [20:0] take_g = {21{d_valid}} & is_idle_g;
	wire ack = ack_r;
	wire sub_rd = sub_rd_r;

	/* Registers. */
	reg [9:0] st_idx;
	reg [31:0] cycle;
	reg [31:0] cycle_hi;
	wire [31:0] cycle_n;	/* cycle + 1 */
	wire [31:0] cycle_hi_n;	/* cycle_hi + 1 */
	wire cycle_co;
	wire cycle_hi_co;

	/* 4x8b carry-select incrementer for 32-bit cycle counter (avoids 32-bit ripple). */
	wire [7:0] cy_s0, cy_s1_0, cy_s1_1, cy_s2_0, cy_s2_1, cy_s3_0, cy_s3_1;
	wire cy_c0, cy_c1_0, cy_c1_1, cy_c2_0, cy_c2_1, cy_c3_0, cy_c3_1;
	am_add #(.W(8)) cy_a0   (.a(cycle[7:0]),   .b(8'd0), .ci(1'b1), .s(cy_s0),   .co(cy_c0));
	am_add #(.W(8)) cy_a1_0 (.a(cycle[15:8]),  .b(8'd0), .ci(1'b0), .s(cy_s1_0), .co(cy_c1_0));
	am_add #(.W(8)) cy_a1_1 (.a(cycle[15:8]),  .b(8'd0), .ci(1'b1), .s(cy_s1_1), .co(cy_c1_1));
	am_add #(.W(8)) cy_a2_0 (.a(cycle[23:16]), .b(8'd0), .ci(1'b0), .s(cy_s2_0), .co(cy_c2_0));
	am_add #(.W(8)) cy_a2_1 (.a(cycle[23:16]), .b(8'd0), .ci(1'b1), .s(cy_s2_1), .co(cy_c2_1));
	am_add #(.W(8)) cy_a3_0 (.a(cycle[31:24]), .b(8'd0), .ci(1'b0), .s(cy_s3_0), .co(cy_c3_0));
	am_add #(.W(8)) cy_a3_1 (.a(cycle[31:24]), .b(8'd0), .ci(1'b1), .s(cy_s3_1), .co(cy_c3_1));
	wire cy_c1 = cy_c0 ? cy_c1_1 : cy_c1_0;
	wire cy_c2 = cy_c2_0 | (cy_c2_1 & cy_c1_0) | (cy_c2_1 & cy_c1_1 & cy_c0);
	assign cycle_n = {
		cy_c2 ? cy_s3_1 : cy_s3_0,
		cy_c1 ? cy_s2_1 : cy_s2_0,
		cy_c0 ? cy_s1_1 : cy_s1_0,
		cy_s0
	};
	assign cycle_co = cy_c2 ? cy_c3_1 : cy_c3_0;

	wire [7:0] cyh_s0, cyh_s1_0, cyh_s1_1, cyh_s2_0, cyh_s2_1, cyh_s3_0, cyh_s3_1;
	wire cyh_c0, cyh_c1_0, cyh_c1_1, cyh_c2_0, cyh_c2_1, cyh_c3_0, cyh_c3_1;
	am_add #(.W(8)) cyh_a0   (.a(cycle_hi[7:0]),   .b(8'd0), .ci(1'b1), .s(cyh_s0),   .co(cyh_c0));
	am_add #(.W(8)) cyh_a1_0 (.a(cycle_hi[15:8]),  .b(8'd0), .ci(1'b0), .s(cyh_s1_0), .co(cyh_c1_0));
	am_add #(.W(8)) cyh_a1_1 (.a(cycle_hi[15:8]),  .b(8'd0), .ci(1'b1), .s(cyh_s1_1), .co(cyh_c1_1));
	am_add #(.W(8)) cyh_a2_0 (.a(cycle_hi[23:16]), .b(8'd0), .ci(1'b0), .s(cyh_s2_0), .co(cyh_c2_0));
	am_add #(.W(8)) cyh_a2_1 (.a(cycle_hi[23:16]), .b(8'd0), .ci(1'b1), .s(cyh_s2_1), .co(cyh_c2_1));
	am_add #(.W(8)) cyh_a3_0 (.a(cycle_hi[31:24]), .b(8'd0), .ci(1'b0), .s(cyh_s3_0), .co(cyh_c3_0));
	am_add #(.W(8)) cyh_a3_1 (.a(cycle_hi[31:24]), .b(8'd0), .ci(1'b1), .s(cyh_s3_1), .co(cyh_c3_1));
	wire cyh_c1 = cyh_c0 ? cyh_c1_1 : cyh_c1_0;
	wire cyh_c2 = cyh_c2_0 | (cyh_c2_1 & cyh_c1_0) | (cyh_c2_1 & cyh_c1_1 & cyh_c0);
	assign cycle_hi_n = {
		cyh_c2 ? cyh_s3_1 : cyh_s3_0,
		cyh_c1 ? cyh_s2_1 : cyh_s2_0,
		cyh_c0 ? cyh_s1_1 : cyh_s1_0,
		cyh_s0
	};
	assign cycle_hi_co = cyh_c2 ? cyh_c3_1 : cyh_c3_0;
	reg [2:0] irq_en;
	reg fence_pend;
	reg taken;	/* PKT_INFO read while the packet waited */
	reg done_pend;	/* DONE written, waiting for the FIFO to drain */
	reg done_sent;	/* v_done given, v_valid not yet fallen */

	/* The packet is open until v_done; the firmware sees it until it writes DONE. */
	wire pkt = v_valid && !done_sent;
	wire pkt_info = pkt && !done_pend;
	wire [2:0] cause = {halt_req, fence_pend, pkt && !taken};

	wire own_wr = ack && q_own && q_write_ctl;
	wire own_rd = sub_rd && q_own && !q_write_ctl;

	reg q_uop_r;
	reg [9:0] q_uop_s_r;
	reg q_uop_last_r, q_uop_last_s4, q_uop_last_c;
	reg m_en_r;
	reg [3:0] m_we_r;
	reg [31:0] sub_rdata_r;
	wire f_valid;
	wire f_ready;
	wire [UOP_DEPTH_LOG2:0] f_count;

	reg self_next;
	reg uop_full_r;
	reg [9:0] uop_full_s_r;
	reg [UOP_DEPTH_LOG2:0] uop_free_r;
	reg [UOP_DEPTH_LOG2:0] uop_free_g [0:2];
	localparam [UOP_DEPTH_LOG2:0] DEPTH_M1 = DEPTH - 1;
	localparam UDEPTH = 1 << UOP_DEPTH_LOG2;

	/* Byte-sliced 16x8 UOP FIFO RAMs with replicated pointers (ABITS+W=12 <= 16). */
	reg [UOP_DEPTH_LOG2-1:0] uop_wp, uop_rp;
	reg [UOP_DEPTH_LOG2-1:0] uop_wp_g [0:4];
	reg [UOP_DEPTH_LOG2-1:0] uop_rp_g [0:4];
	reg [UOP_DEPTH_LOG2:0] uop_cnt;
	reg uop_valid_r;
	reg [2:0] uop_valid_g;
	reg [7:0] uop_valid_p;
	wire [9:0] uop_push_s;
	wire [7:0] uop_pop_g = uop_valid_p & {8{fw_ready}};
	assign f_valid = uop_valid_r;
	assign f_ready = !uop_full_r;
	assign f_count = uop_cnt;

	wire [UOP_DEPTH_LOG2-1:0] uop_wp_n, uop_rp_n;
	wire [UOP_DEPTH_LOG2:0] uop_cnt_dec, uop_cnt_inc;
	wire unused_uwp_co, unused_urp_co, unused_ucd_bo, unused_uci_co;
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
	wire uop_valid_n = uop_push_s[7] ? 1'b1 :
		(uop_pop_g[7] ? (uop_cnt != {{UOP_DEPTH_LOG2{1'b0}}, 1'b1}) : uop_valid_r);

	wire [39:0] uop_wdata_bus = {self_next, pkt_slot, q_uop_last_s4, q_wdata_uop};
	genvar gs, gq;
	generate
		for (gs = 0; gs < 5; gs = gs + 1) begin : g_uop_slice
			reg [7:0] uop_mem [0:UDEPTH-1];
			always @(posedge clk) begin
				if (uop_push_s[gs])
					uop_mem[uop_wp_g[gs]] <= uop_wdata_bus[gs*8 +: 8];
			end
			wire [7:0] head_s = uop_mem[uop_rp_g[gs]];
			if (gs < 4) begin : g_fw_d
				assign fw_data[gs*8 +: 8] = head_s;
			end else begin : g_fw_ctrl
				assign {fw_side, fw_last} = head_s;
			end
		end
		for (gq = 0; gq < 10; gq = gq + 1) begin : g_upush
			assign uop_push_s[gq] = q_uop_s_r[gq] && !uop_full_s_r[gq];
		end
	endgenerate

	wire uop_full_n = uop_full_r ? !uop_pop_g[7] : (uop_push_s[7] && !uop_pop_g[7] && (uop_free_r == {{UOP_DEPTH_LOG2{1'b0}}, 1'b1}));
	wire [2:0] uop_full_n_g;
	genvar gf;
	generate
		for (gf = 0; gf < 3; gf = gf + 1) begin : g_ufn
			wire pop_g = uop_valid_g[gf] && fw_ready;
			assign uop_full_n_g[gf] = uop_full_r ? !pop_g : (uop_push_s[8] && !pop_g && (uop_free_g[gf] == {{UOP_DEPTH_LOG2{1'b0}}, 1'b1}));
		end
	endgenerate
	wire [UOP_DEPTH_LOG2:0] uop_free_dec, uop_free_inc;
	wire unused_ufd_bo, unused_ufi_co, unused_f_count_ok;
	assign unused_f_count_ok = &{1'b0, f_count, unused_uwp_co, unused_urp_co, unused_ucd_bo, unused_uci_co};
	am_sub #(.W(UOP_DEPTH_LOG2 + 1)) u_uf_dec (
		.a(uop_free_r), .b({{UOP_DEPTH_LOG2{1'b0}}, 1'b1}), .bi(1'b0), .d(uop_free_dec), .bo(unused_ufd_bo)
	);
	am_add #(.W(UOP_DEPTH_LOG2 + 1)) u_uf_inc (
		.a(uop_free_r), .b({{UOP_DEPTH_LOG2{1'b0}}, 1'b0}), .ci(1'b1), .s(uop_free_inc), .co(unused_ufi_co)
	);

	assign fw_valid = f_valid;
	assign fw_active = pkt;
	assign stall = ack_g[0] && q_uop_r && uop_full_r;
	wire unused_f_ready = f_ready;
	assign irq = |(cause & irq_en);
	assign st_ridx = st_idx;
	assign d_ready = ack_g[0] && !(q_uop_r && uop_full_r);

	/* DMEM: registered enable/write-enable from take for Check 4 <= 1 depth. */
	assign m_en = m_en_r;
	assign m_we = m_we_r;
	assign m_addr = {16'd0, q_addr[15:0]};
	assign m_wdata = q_wdata_m;

	/* Sub-bus: registered sb_we_r, sb_re_r, and dedicated sb_idx_r for low fanout. */
	assign sb_we = sb_we_r;
	assign sb_re = sb_re_r;
	assign sb_idx = sb_idx_r;
	assign sb_idx_rep = sb_idx_rep_r;
	assign sb_wdata = q_wdata_sb;
	assign sb_wdata_fw = q_wdata_sb_fw;

	reg [15:0] own_lo;
	always @(*) begin
		case (q_idx_lo0_r)
		4'h0:    own_lo[7:0] = v_addr[7:0];
		4'h1:    own_lo[7:0] = v_dwords[7:0];
		4'h2:    own_lo[7:0] = v_tag;
		4'h4:    own_lo[7:0] = cycle_hi[7:0];
		4'h5:    own_lo[7:0] = v_addr_hi[7:0];
		4'h6:    own_lo[7:0] = {{(7 - UOP_DEPTH_LOG2){1'b0}}, uop_free_r};
		4'h7:    own_lo[7:0] = st_idx[7:0];
		4'h8:    own_lo[7:0] = st_rdata[7:0];
		4'h9:    own_lo[7:0] = fence_last[7:0];
		4'hA:    own_lo[7:0] = cycle[7:0];
		4'hC:    own_lo[7:0] = {5'd0, cause};
		4'hD:    own_lo[7:0] = {5'd0, irq_en};
		4'hE:    own_lo[7:0] = v_hdr[7:0];
		4'hF:    own_lo[7:0] = bind_epoch[7:0];
		default: own_lo[7:0] = 8'd0;
		endcase
		case (q_idx_lo1_r)
		4'h0:    own_lo[15:8] = v_addr[15:8];
		4'h1:    own_lo[15:8] = v_dwords[15:8];
		4'h4:    own_lo[15:8] = cycle_hi[15:8];
		4'h5:    own_lo[15:8] = v_addr_hi[15:8];
		4'h7:    own_lo[15:8] = {6'd0, st_idx[9:8]};
		4'h8:    own_lo[15:8] = st_rdata[15:8];
		4'h9:    own_lo[15:8] = fence_last[15:8];
		4'hA:    own_lo[15:8] = cycle[15:8];
		4'hE:    own_lo[15:8] = v_hdr[15:8];
		4'hF:    own_lo[15:8] = bind_epoch[15:8];
		default: own_lo[15:8] = 8'd0;
		endcase
	end
	reg [15:0] own_hi;
	always @(*) begin
		case (q_idx_hi0_r)
		4'h0:    own_hi[7:0] = v_addr[23:16];
		4'h2:    own_hi[7:0] = 8'd0;
		4'h4:    own_hi[7:0] = cycle_hi[23:16];
		4'h5:    own_hi[7:0] = v_addr_hi[23:16];
		4'h8:    own_hi[7:0] = st_rdata[23:16];
		4'h9:    own_hi[7:0] = fence_last[23:16];
		4'hA:    own_hi[7:0] = cycle[23:16];
		4'hE:    own_hi[7:0] = v_hdr[23:16];
		4'hF:    own_hi[7:0] = bind_epoch[23:16];
		default: own_hi[7:0] = 8'd0;
		endcase
		case (q_idx_hi1_r)
		4'h0:    own_hi[15:8] = v_addr[31:24];
		4'h2:    own_hi[15:8] = {pkt_info, 7'd0};
		4'h4:    own_hi[15:8] = cycle_hi[31:24];
		4'h5:    own_hi[15:8] = v_addr_hi[31:24];
		4'h8:    own_hi[15:8] = st_rdata[31:24];
		4'h9:    own_hi[15:8] = fence_last[31:24];
		4'hA:    own_hi[15:8] = cycle[31:24];
		4'hE:    own_hi[15:8] = v_hdr[31:24];
		4'hF:    own_hi[15:8] = bind_epoch[31:24];
		default: own_hi[15:8] = 8'd0;
		endcase
	end
	wire [31:0] own_rdata_c = {own_hi, own_lo};

	always @(*) begin
		d_rdata[7:0]   = (q_write_b[0] || q_unmapped_b[0]) ? 8'd0 : (q_dmem_b[0] ? m_rdata[7:0]   : q_rdata[7:0]);
		d_rdata[15:8]  = (q_write_b[1] || q_unmapped_b[1]) ? 8'd0 : (q_dmem_b[1] ? m_rdata[15:8]  : q_rdata[15:8]);
		d_rdata[23:16] = (q_write_b[2] || q_unmapped_b[2]) ? 8'd0 : (q_dmem_b[2] ? m_rdata[23:16] : q_rdata[23:16]);
		d_rdata[31:24] = (q_write_b[3] || q_unmapped_b[3]) ? 8'd0 : (q_dmem_b[3] ? m_rdata[31:24] : q_rdata[31:24]);
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			q_idx <= 6'd0;
			sb_idx_r <= 6'd0;
			sb_idx_rep_r <= 36'd0;
			q_idx_lo0_r <= 4'd0;
			q_idx_lo1_r <= 4'd0;
			q_idx_hi0_r <= 4'd0;
			q_idx_hi1_r <= 4'd0;
			q_wdata_m <= 32'd0;
			q_wdata_sb <= 32'd0;
			q_wdata_sb_fw <= 32'd0;
			q_wdata_uop <= 32'd0;
			q_addr <= 32'd0;
			q_be <= 4'd0;
		end else begin
			if (take_g[0])  begin q_idx <= idx; sb_idx_r <= idx; q_be <= d_be; end
			if (take_g[1])  begin q_idx_lo0_r <= idx[3:0]; q_idx_lo1_r <= idx[3:0]; q_idx_hi0_r <= idx[3:0]; q_idx_hi1_r <= idx[3:0]; end
			if (take_g[2])  q_wdata_m[15:0]      <= d_wdata[15:0];
			if (take_g[3])  q_wdata_m[31:16]     <= d_wdata[31:16];
			if (take_g[4])  q_wdata_sb[15:0]     <= d_wdata[15:0];
			if (take_g[5])  q_wdata_sb[31:16]    <= d_wdata[31:16];
			if (take_g[6])  q_wdata_uop[15:0]    <= d_wdata[15:0];
			if (take_g[7])  q_wdata_uop[31:16]   <= d_wdata[31:16];
			if (take_g[8])  q_addr[15:0]         <= d_addr[15:0];
			if (take_g[9])  q_addr[31:16]        <= d_addr[31:16];
			if (take_g[16]) sb_idx_rep_r[11:0]   <= {idx, idx};
			if (take_g[17]) sb_idx_rep_r[23:12]  <= {idx, idx};
			if (take_g[18]) sb_idx_rep_r[35:24]  <= {idx, idx};
			if (take_g[19]) q_wdata_sb_fw[15:0]  <= d_wdata[15:0];
			if (take_g[20]) q_wdata_sb_fw[31:16] <= d_wdata[31:16];
		end
	end

	wire [1:0] q_uop_clr_g;
	assign q_uop_clr_g[0] = ack_g[1] && !(q_uop_s_r[0] && uop_full_s_r[0]);
	assign q_uop_clr_g[1] = ack_g[2] && !(q_uop_s_r[5] && uop_full_s_r[5]);

	integer usi, ugi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			state <= S_IDLE;
			is_idle_r <= 1'b1;
			is_idle_g <= 21'h1FFFFF;
			ack_r <= 1'b0;
			ack_g <= 8'd0;
			sub_cap_r <= 1'b0;
			sub_rd_r <= 1'b0;
			sub_rd_g <= 4'd0;
			sb_we_r <= 1'b0;
			sb_re_r <= 1'b0;
			q_dmem_b <= 4'd0;
			q_unmapped_b <= 4'd0;
			q_dmem_ctl <= 1'b0;
			q_own <= 1'b0;
			q_sub_b <= 4'd0;
			q_write_b <= 4'd0;
			q_write_ctl <= 1'b0;
			q_uop_r <= 1'b0;
			q_uop_s_r <= 10'd0;
			q_uop_last_r <= 1'b0;
			q_uop_last_s4 <= 1'b0;
			q_uop_last_c <= 1'b0;
			m_en_r <= 1'b0;
			m_we_r <= 4'd0;
			sub_rdata_r <= 32'd0;
			q_rdata <= 32'd0;
			st_idx <= 10'd0;
			cycle <= 32'd0;
			cycle_hi <= 32'd0;
			irq_en <= 3'd0;
			fence_pend <= 1'b0;
			taken <= 1'b0;
			done_pend <= 1'b0;
			done_sent <= 1'b0;
			v_done <= 1'b0;
			ev_result <= 1'b0;
			pkt_slot <= 6'd0;
			self_next <= 1'b0;
			wdt_hold_fw <= 1'b0;
			fw_prot_zero_done <= 1'b0;
			uop_full_r <= 1'b0;
			uop_full_s_r <= 10'd0;
			uop_free_r <= DEPTH;
			for (ugi = 0; ugi < 3; ugi = ugi + 1)
				uop_free_g[ugi] <= DEPTH;
			uop_wp <= {UOP_DEPTH_LOG2{1'b0}};
			uop_rp <= {UOP_DEPTH_LOG2{1'b0}};
			for (usi = 0; usi < 5; usi = usi + 1) begin
				uop_wp_g[usi] <= {UOP_DEPTH_LOG2{1'b0}};
				uop_rp_g[usi] <= {UOP_DEPTH_LOG2{1'b0}};
			end
			uop_cnt <= {(UOP_DEPTH_LOG2 + 1){1'b0}};
			uop_valid_r <= 1'b0;
			uop_valid_g <= 3'd0;
			uop_valid_p <= 8'd0;
			st_sub_g <= 3'd0;
			ack_g <= 8'd0;
		end else begin
			uop_full_r <= uop_full_n;
			uop_full_s_r[3:0] <= {4{uop_full_n_g[0]}};
			uop_full_s_r[7:4] <= {4{uop_full_n_g[1]}};
			uop_full_s_r[9:8] <= {2{uop_full_n_g[2]}};
			uop_valid_r <= uop_valid_n;
			uop_valid_g <= {3{uop_valid_n}};
			uop_valid_p <= {8{uop_valid_n}};
			if (uop_push_s[5]) begin
				uop_wp <= uop_wp_n;
				uop_wp_g[0] <= uop_wp_n;
				uop_wp_g[1] <= uop_wp_n;
			end
			if (uop_push_s[6]) begin
				uop_wp_g[2] <= uop_wp_n;
				uop_wp_g[3] <= uop_wp_n;
				uop_wp_g[4] <= uop_wp_n;
			end
			if (uop_pop_g[0]) begin
				uop_rp <= uop_rp_n;
				uop_rp_g[0] <= uop_rp_n;
				uop_rp_g[1] <= uop_rp_n;
			end
			if (uop_pop_g[1]) begin
				uop_rp_g[2] <= uop_rp_n;
				uop_rp_g[3] <= uop_rp_n;
				uop_rp_g[4] <= uop_rp_n;
			end
			if (uop_push_s[7] && !uop_pop_g[5])
				uop_cnt <= uop_cnt_inc;
			else if (!uop_push_s[7] && uop_pop_g[5])
				uop_cnt <= uop_cnt_dec;
			if (uop_push_s[7] && !uop_pop_g[6])
				uop_free_r <= uop_free_dec;
			else if (!uop_push_s[7] && uop_pop_g[6])
				uop_free_r <= uop_free_inc;
			for (ugi = 0; ugi < 3; ugi = ugi + 1) begin
				if (uop_push_s[9] && !uop_pop_g[ugi])
					uop_free_g[ugi] <= uop_free_dec;
				else if (!uop_push_s[9] && uop_pop_g[ugi])
					uop_free_g[ugi] <= uop_free_inc;
			end
			cycle <= cycle_n;
			if (cycle_co)
				cycle_hi <= cycle_hi_n;
			v_done <= 1'b0;
			ev_result <= 1'b0;
			m_en_r <= 1'b0;
			m_we_r <= 4'd0;
			sb_we_r <= 1'b0;
			sb_re_r <= 1'b0;
			if (take_g[10]) begin
				q_dmem_b <= {4{in_dmem}};
				q_dmem_ctl <= in_dmem;
				m_en_r <= in_dmem;
				m_we_r <= (in_dmem && d_write) ? d_be : 4'd0;
			end
			if (take_g[11]) begin
				q_own <= in_win && !idx[5] && !idx[4];
				q_sub_b <= {4{in_win && (idx[5] || idx[4])}};
				q_uop_last_r <= idx[0];
				q_uop_last_s4 <= idx[0];
				q_uop_last_c <= idx[0];
				sb_we_r <= !in_dmem && d_write && in_win && (idx[5] || idx[4]);
				sb_re_r <= !in_dmem && !d_write && in_win && (idx[5] || idx[4]);
				st_sub_g <= {3{!in_dmem && !d_write && in_win}};
			end else begin
				st_sub_g <= 3'd0;
			end
			if (take_g[12]) begin
				q_write_b <= {4{d_write}};
				q_write_ctl <= d_write;
				q_unmapped_b <= {4{!in_dmem && !in_win}};
				q_uop_s_r[4:0] <= {5{in_win && d_write && (idx[5:1] == 5'b00010)}};
			end else if (q_uop_clr_g[0]) begin
				q_uop_s_r[4:0] <= 5'd0;
			end
			if (take_g[13])
				q_uop_s_r[9:5] <= {5{in_win && d_write && (idx[5:1] == 5'b00010)}};
			else if (q_uop_clr_g[1])
				q_uop_s_r[9:5] <= 5'd0;
			if (take_g[14]) begin
				is_idle_g[7:0] <= 8'd0;
				ack_g[3:0] <= {4{!in_dmem && !(!d_write && in_win)}};
			end else begin
				if (ack_g[5] && !stall)
					is_idle_g[7:0] <= 8'hFF;
				if (state == S_DMEM) begin
				end else if (state == S_DMEM2) begin
					ack_g[3:0] <= 4'hF;
				end else if (sub_rd_g[1]) begin
					ack_g[3:0] <= 4'hF;
				end else if (ack_g[6] && !stall) begin
					ack_g[3:0] <= 4'd0;
				end
			end
			if (take_g[15]) begin
				is_idle_g[20:8] <= 13'd0;
				ack_g[7:4] <= {4{!in_dmem && !(!d_write && in_win)}};
				sub_rd_g <= 4'd0;
			end else begin
				if (state == S_DMEM) begin
				end else if (state == S_DMEM2) begin
					ack_g[7:4] <= 4'hF;
				end else if (sub_rd_g[1]) begin
					ack_g[7:4] <= 4'hF;
				end else if (ack_g[7] && !stall) begin
					ack_g[7:4] <= 4'd0;
				end
				if (ack_g[4] && !stall)
					is_idle_g[20:8] <= 13'h1FFF;
				if (st_sub_g[2])
					sub_rd_g <= 4'hF;
				else if (sub_rd_g[0])
					sub_rd_g <= 4'd0;
			end

			if (st_sub_g[0]) begin
				sub_rdata_r[7:0]   <= q_sub_b[0] ? (dma_rdata[7:0]   | fw_rdata[7:0])   : own_rdata_c[7:0];
				sub_rdata_r[15:8]  <= q_sub_b[1] ? (dma_rdata[15:8]  | fw_rdata[15:8])  : own_rdata_c[15:8];
			end
			if (st_sub_g[1]) begin
				sub_rdata_r[23:16] <= q_sub_b[2] ? (dma_rdata[23:16] | fw_rdata[23:16]) : own_rdata_c[23:16];
				sub_rdata_r[31:24] <= q_sub_b[3] ? (dma_rdata[31:24] | fw_rdata[31:24]) : own_rdata_c[31:24];
			end

			if (sub_rd_g[0])      q_rdata[7:0]   <= sub_rdata_r[7:0];
			if (sub_rd_g[1])      q_rdata[15:8]  <= sub_rdata_r[15:8];
			if (sub_rd_g[2])      q_rdata[23:16] <= sub_rdata_r[23:16];
			if (sub_rd_g[3])      q_rdata[31:24] <= sub_rdata_r[31:24];

			case (state)
			S_IDLE: begin
				if (d_valid) begin
					is_idle_r <= 1'b0;
					ack_r <= !in_dmem && !(!d_write && in_win);
					sub_cap_r <= !in_dmem && !d_write && in_win;
					sub_rd_r <= 1'b0;
					q_uop_r <= in_win && d_write && (idx[5:1] == 5'b00010);
					state <= in_dmem ? S_DMEM : (!d_write && in_win ? S_SUB : S_ACK);
				end
			end
			S_DMEM: begin
				state <= S_DMEM2;
			end
			S_DMEM2: begin
				state <= S_ACK;
				ack_r <= 1'b1;
			end
			S_SUB: begin
				state <= S_SUB2;
				sub_cap_r <= 1'b0;
				sub_rd_r <= 1'b1;
			end
			S_SUB2: begin
				state <= S_ACK;
				sub_rd_r <= 1'b0;
				ack_r <= 1'b1;
			end
			S_ACK: begin
				if (!stall) begin
					q_uop_r <= 1'b0;
					state <= S_IDLE;
					is_idle_r <= 1'b1;
					ack_r <= 1'b0;
				end
			end
			default: begin
				state <= S_IDLE;
				is_idle_r <= 1'b1;
			end
			endcase
			if (ack && q_write_ctl && q_own && (q_idx == W_STATE_IDX))
				st_idx <= q_wdata_m[9:0];
			if (ack && q_write_ctl && q_own && (q_idx == W_IRQ_EN))
				irq_en <= q_wdata_m[2:0];
			if (ack && q_write_ctl && q_own && (q_idx == W_RESULT))
				ev_result <= 1'b1;
			if (fence_ev)
				fence_pend <= 1'b1;
			else if (ack && q_write_ctl && q_own && (q_idx == W_IRQ) && q_wdata_m[1])
				fence_pend <= 1'b0;
			if (sub_rd && !q_write_ctl && q_own && (q_idx == W_PKT_INFO) && pkt_info) begin
				taken <= 1'b1;
				pkt_slot <= v_slot;
			end
			if (sb_we && q_idx == W_UOP_SELF)
				self_next <= q_wdata_m[0];
			else if (ack && q_uop_r && f_ready && q_uop_last_c)
				self_next <= 1'b0;
			if (sb_we && q_idx == W_FW_PMEM_CTL) begin
				wdt_hold_fw <= q_wdata_m[0];
				fw_prot_zero_done <= q_wdata_m[1];
			end
			if (ack && q_write_ctl && q_own && (q_idx == W_DONE) && pkt)
				done_pend <= 1'b1;
			if (done_pend && !f_valid) begin
				v_done <= 1'b1;
				done_pend <= 1'b0;
				taken <= 1'b0;
				done_sent <= 1'b1;
				pkt_slot <= 6'd0;
			end
			if (!v_valid)
				done_sent <= 1'b0;
		end
	end

	wire unused_ok = &{1'b0, d_addr[1:0], q_dmem_ctl, q_uop_last_r};
	wire unused_cycle = &{1'b0, cycle_hi_co};
`endif
endmodule

`default_nettype wire
