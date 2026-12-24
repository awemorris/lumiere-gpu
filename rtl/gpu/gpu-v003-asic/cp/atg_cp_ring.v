/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_ring: the multi-engine command ring:
 *   - 3 independent hardware queues (0: Graphics, 1: Compute, 2: Copy/DMA)
 *   - Independent BASE/SIZE/WPTR/RPTR per queue
 *   - Dynamic fetch arbiter (priority + round-robin)
 *   - Hardware preemption (CP_PREEMPT) and context switch
 *   - Inter-queue lightweight semaphore synchronization (CP_SEMA)
 *   - 8-entry circular line prefetch cache for zero-bubble packet delivery
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_ring #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter CLASS_V = 1,	/* 1: class V packets go to the CPU; 0: fault kind 2 */
	parameter HAS_HCR_REP = 0,
	parameter GHCI_ONLY = 0,
	parameter HAS_SECONDARY_RING = 0,
	parameter GHCI_MINOR = 0,
	parameter HAS_PMEM = 0
) (
	input wire clk,
	input wire rst_n,
	input wire core_rst_n,
	/* HCR register snoop (from atg_cp_regs) */
	input wire hcr_we,
	input wire [9:0] hcr_widx,
	input wire [31:0] hcr_wdata,
	input wire [31:0] hcr_wmask,
	input wire [9:0] hcr_ridx,
	input wire [59:0] hcr_ridx_rep,
	output wire [31:0] hcr_rdata,
	/* Control (from atg_cp_ctl) */
	input wire run,
	input wire halt,
	input wire step,
	input wire open,
	input wire fw_prot_zero_done,
	/* Class N packets (to atg_cp_seq) */
	output wire n_valid,
	input wire n_ready,
	output wire [31:0] n_data,
	output wire n_last,
	/* Class V packets (to atg_cpu) */
	output wire v_valid,
	output wire [31:0] v_addr,
	output wire [31:0] v_addr_hi,
	output wire [15:0] v_dwords,
	output wire [7:0] v_tag,
	output wire [31:0] v_hdr,
	input wire v_done,
	/* Dedicated DMA transfer queue (RING_DMA to atg_blt_3d) */
	output wire dma_req_valid,
	input  wire dma_req_ready,
	output wire [31:0] dma_src_base,
	output wire [31:0] dma_dst_base,
	output wire [31:0] dma_src_row_stride,
	output wire [31:0] dma_dst_row_stride,
	output wire [31:0] dma_src_slice_stride,
	output wire [31:0] dma_dst_slice_stride,
	output wire [15:0] dma_copy_w,
	output wire [15:0] dma_copy_h,
	output wire [15:0] dma_copy_d,
	input  wire dma_done,
	output wire dma_empty,
	output wire dma_busy,
	/* Status */
	output wire empty,
	output wire retire,
	output wire busy,
	/* Multi-queue & Preemption status */
	output wire [1:0] queue_id,
	output wire preempt_ev,
	/* Fault report to atg_cp_ctl (one source of its `src_*` vectors) */
	output wire fault,
	output wire [6:0] fault_rep,
	output wire [3:0] fault_kind,
	output wire [31:0] fault_addr,
	output wire [31:0] fault_addr_hi,
	output wire [7:0] fault_tag,
	/* AMB client port (design §4.1) */
	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error
);
	`include "ghci_regs.vh"

	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam WS = LINE_SHIFT - 2;

	localparam [9:0] I_BASE0_LO = HCR_IDX_RING_BASE_LO;
	localparam [9:0] I_BASE0_HI = HCR_IDX_RING_BASE_HI;
	localparam [9:0] I_BASE0    = HCR_IDX_RING_BASE_LO;
	localparam [9:0] I_SIZE0    = HCR_IDX_RING_SIZE;
	localparam [9:0] I_WPTR0    = HCR_IDX_RING_WPTR;
	localparam [9:0] I_RPTR0    = HCR_IDX_RING_RPTR;

	/* Legacy multi-ring and DMA MMIO indices removed in GHCI 1.0 */

	localparam [3:0] R_IDLE         = 4'd0;
	localparam [3:0] R_HDR          = 4'd1;	/* fetch the header at cur */
	localparam [3:0] R_DEC          = 4'd12;	/* decode the header */
	localparam [3:0] R_DEC2         = 4'd13;
	localparam [3:0] R_N            = 4'd2;	/* stream a class N packet */
	localparam [3:0] R_V            = 4'd3;	/* a class V packet waits for v_done */
	localparam [3:0] R_ADV          = 4'd4;	/* move RPTR past the packet */
	localparam [3:0] R_REQ          = 4'd5;	/* on-demand line read request */
	localparam [3:0] R_RSP          = 4'd6;	/* on-demand line read response */
	localparam [3:0] R_FAULT        = 4'd7;
	localparam [3:0] R_CTX_SAVE_REQ = 4'd8;	/* preemption context save AMB write req */
	localparam [3:0] R_CTX_SAVE_RSP = 4'd9;	/* preemption context save AMB write rsp */
	localparam [3:0] R_CTX_REST_REQ = 4'd10;	/* preemption context restore AMB read req */
	localparam [3:0] R_CTX_REST_RSP = 4'd11;	/* preemption context restore AMB read rsp */

	function [4:0] decode_ring_size;
		input [31:0] bytes;
		case (bytes)
			32'h0000_1000: decode_ring_size = 5'd12;
			32'h0000_2000: decode_ring_size = 5'd13;
			32'h0000_4000: decode_ring_size = 5'd14;
			32'h0000_8000: decode_ring_size = 5'd15;
			32'h0001_0000: decode_ring_size = 5'd16;
			32'h0002_0000: decode_ring_size = 5'd17;
			32'h0004_0000: decode_ring_size = 5'd18;
			32'h0008_0000: decode_ring_size = 5'd19;
			32'h0010_0000: decode_ring_size = 5'd20;
			32'h0020_0000: decode_ring_size = 5'd21;
			32'h0040_0000: decode_ring_size = 5'd22;
			32'h0080_0000: decode_ring_size = 5'd23;
			32'h0100_0000: decode_ring_size = 5'd24;
			default:       decode_ring_size = 5'd0;
		endcase
	endfunction

	function [31:0] encode_ring_size;
		input [4:0] sz;
		case (sz)
			5'd12: encode_ring_size = 32'h0000_1000;
			5'd13: encode_ring_size = 32'h0000_2000;
			5'd14: encode_ring_size = 32'h0000_4000;
			5'd15: encode_ring_size = 32'h0000_8000;
			5'd16: encode_ring_size = 32'h0001_0000;
			5'd17: encode_ring_size = 32'h0002_0000;
			5'd18: encode_ring_size = 32'h0004_0000;
			5'd19: encode_ring_size = 32'h0008_0000;
			5'd20: encode_ring_size = 32'h0010_0000;
			5'd21: encode_ring_size = 32'h0020_0000;
			5'd22: encode_ring_size = 32'h0040_0000;
			5'd23: encode_ring_size = 32'h0080_0000;
			5'd24: encode_ring_size = 32'h0100_0000;
			default: encode_ring_size = 32'h0000_1000;
		endcase
	endfunction

	localparam [1:0] PF_IDLE = 2'd0;
	localparam [1:0] PF_REQ  = 2'd1;
	localparam [1:0] PF_RSP  = 2'd2;
	localparam [1:0] PF_WR   = 2'd3;
	localparam integer NSL   = LINE_BYTES / 4;

	/*
	 * 3 Independent Hardware Queues
	 */
	reg [63:0] base [0:2];
	(* max_fanout = 16 *) reg [31:0] size0_enc_r;
	(* keep = "true" *) reg [4:0] size [0:2];
	(* keep = "true" *) reg [4:0] size_m_lo [0:2];
	(* keep = "true" *) reg [4:0] size_m_hi [0:2];
	(* keep = "true" *) reg [4:0] size_n_lo [0:2];
	(* keep = "true" *) reg [4:0] size_n_hi [0:2];
	function [5:0] fn_inc6_pa;
		input [5:0] a;
		reg [5:0] s0_n, s1, s2_n;
		begin
			s0_n = ~(a    & {a[4:0],    1'b1});
			s1   = ~(s0_n | {s0_n[3:0], 2'b00});
			s2_n = ~(s1   & {s1[1:0],   4'hF});
			fn_inc6_pa = a ^ {~s2_n[4:0], 1'b1};
		end
	endfunction
	function [7:0] fn_dec3to8;
		input [2:0] idx;
		begin
			fn_dec3to8 = {
				idx == 3'd7, idx == 3'd6, idx == 3'd5, idx == 3'd4,
				idx == 3'd3, idx == 3'd2, idx == 3'd1, idx == 3'd0
			};
		end
	endfunction
	function [3:0] fn_dec2to4;
		input [1:0] idx;
		begin
			fn_dec2to4 = {
				idx == 2'd3, idx == 2'd2, idx == 2'd1, idx == 2'd0
			};
		end
	endfunction
	reg [21:0] wptr [0:2];
	reg [21:0] rptr [0:2];

	/* Dedicated DMA Transfer Queue registers */
	reg [31:0] dma_base;
	(* max_fanout = 16 *) reg [4:0]  dma_size;
	reg [17:0] dma_wptr;
	reg [17:0] dma_rptr;
	(* max_fanout = 16 *) reg [31:0] dma_sem;
	reg [31:0] dma_dst_base_r;
	reg [31:0] dma_src_row_stride_r, dma_dst_row_stride_r;
	reg [31:0] dma_src_slice_stride_r, dma_dst_slice_stride_r;
	reg [15:0] dma_copy_w_r, dma_copy_h_r, dma_copy_d_r;
	reg dma_active;
	(* keep = "true" *) reg dma_active_b;
	reg dma_req_v;

	/* Pure-Boolean alternating NAND/NOR prefix helpers (zero am_add/am_sub). */
	function [7:0] fn_inc8;
		input [7:0] a;
		reg [7:0] s0_n, s1, s2_n;
		begin
			s0_n = ~(a    & {a[6:0],    1'b1});
			s1   = ~(s0_n | {s0_n[5:0], 2'b00});
			s2_n = ~(s1   & {s1[3:0],   4'hF});
			fn_inc8 = a ^ {~s2_n[6:0], 1'b1};
		end
	endfunction

	function [7:0] fn_dec8;
		input [7:0] a;
		begin
			fn_dec8 = ~fn_inc8(~a);
		end
	endfunction

	function [8:0] fn_inc9;
		input [8:0] a;
		reg [8:0] s0_n, s1, s2_n, s3;
		begin
			s0_n = ~(a    & {a[7:0],    1'b1});
			s1   = ~(s0_n | {s0_n[6:0], 2'b00});
			s2_n = ~(s1   & {s1[4:0],   4'hF});
			s3   = ~(s2_n | {s2_n[0],   8'h00});
			fn_inc9 = a ^ {s3[7:0], 1'b1};
		end
	endfunction

	function [15:0] fn_inc16;
		input [15:0] a;
		reg [15:0] s0_n, s1, s2_n, s3;
		begin
			s0_n = ~(a    & {a[14:0],    1'b1});
			s1   = ~(s0_n | {s0_n[13:0], 2'b00});
			s2_n = ~(s1   & {s1[11:0],   4'hF});
			s3   = ~(s2_n | {s2_n[7:0],  8'h00});
			fn_inc16 = a ^ {s3[14:0], 1'b1};
		end
	endfunction

	function [15:0] fn_dec16;
		input [15:0] a;
		begin
			fn_dec16 = ~fn_inc16(~a);
		end
	endfunction

	function [17:0] fn_inc18;
		input [17:0] a;
		reg [17:0] s0_n, s1, s2_n, s3, s4_n;
		begin
			s0_n = ~(a    & {a[16:0],    1'b1});
			s1   = ~(s0_n | {s0_n[15:0], 2'b00});
			s2_n = ~(s1   & {s1[13:0],   4'hF});
			s3   = ~(s2_n | {s2_n[9:0],  8'h00});
			s4_n = ~(s3   & {s3[1:0],    16'hFFFF});
			fn_inc18 = a ^ {~s4_n[16:0], 1'b1};
		end
	endfunction

	function [31:0] fn_inc32;
		input [31:0] a;
		reg [31:0] s0_n, s1, s2_n, s3, s4_n;
		begin
			s0_n = ~(a    & {a[30:0],    1'b1});
			s1   = ~(s0_n | {s0_n[29:0], 2'b00});
			s2_n = ~(s1   & {s1[27:0],   4'hF});
			s3   = ~(s2_n | {s2_n[23:0], 8'h00});
			s4_n = ~(s3   & {s3[15:0],   16'hFFFF});
			fn_inc32 = a ^ {~s4_n[30:0], 1'b1};
		end
	endfunction

	function [7:0] fn_addsub8;
		input [7:0] a_in;
		input [7:0] b_in;
		input sub;
		reg [7:0] b, g0_n, p0_n, p0, g1, p1, g2_n, p2_n, g3;
		begin
			b    = b_in ^ {8{sub}};
			g0_n = ~(a_in & b);
			p0_n = ~(a_in | b);
			p0   = g0_n & ~p0_n;
			g1   = ~(g0_n & (p0_n | {g0_n[6:0], ~sub}));
			p1   = ~(p0_n | {p0_n[6:0], 1'b1});
			g2_n = ~(g1   | (p1 & {g1[5:0], sub, 1'b0}));
			p2_n = ~(p1   & {p1[5:0], 2'b00});
			g3   = ~(g2_n & (p2_n | {g2_n[3:0], {4{~sub}}}));
			fn_addsub8 = p0 ^ {g3[6:0], sub};
		end
	endfunction

	function [15:0] fn_add15_ci;
		input [14:0] a_in;
		input [14:0] b_in;
		input        ci;
		reg [14:0] g0_n, p0_n, p0, g1, p1, g2_n, p2_n, g3, p3, g4_n;
		begin
			g0_n = ~(a_in & b_in);
			p0_n = ~(a_in | b_in);
			p0   = g0_n & ~p0_n;
			g1   = ~(g0_n & (p0_n | {g0_n[13:0], ~ci}));
			p1   = ~(p0_n | {p0_n[13:0], 1'b1});
			g2_n = ~(g1   | (p1   & {g1[12:0],   ci, 1'b0}));
			p2_n = ~(p1   & {p1[12:0],   2'b00});
			g3   = ~(g2_n & (p2_n | {g2_n[10:0], {4{~ci}}}));
			p3   = ~(p2_n | {p2_n[10:0], 4'hF});
			g4_n = ~(g3   | (p3   & {g3[6:0],    {8{ci}}}));
			fn_add15_ci = {~g4_n[14], p0 ^ {~g4_n[13:0], ci}};
		end
	endfunction

	function [8:0] fn_add8_ci;
		input [7:0] a_in;
		input [7:0] b_in;
		input       ci;
		reg [7:0] g0_n, p0_n, p0, g1, p1, g2_n, p2_n, g3, p3, g4_n;
		begin
			g0_n = ~(a_in & b_in);
			p0_n = ~(a_in | b_in);
			p0   = g0_n & ~p0_n;
			g1   = ~(g0_n & (p0_n | {g0_n[6:0], ~ci}));
			p1   = ~(p0_n | {p0_n[6:0], 1'b1});
			g2_n = ~(g1   | (p1   & {g1[5:0],   ci, 1'b0}));
			p2_n = ~(p1   & {p1[5:0],   2'b00});
			g3   = ~(g2_n & (p2_n | {g2_n[3:0], {4{~ci}}}));
			p3   = ~(p2_n | {p2_n[3:0], 4'hF});
			g4_n = ~(g3   | (p3   & {8{ci}}));
			fn_add8_ci = {~g4_n[7], p0 ^ {~g4_n[6:0], ci}};
		end
	endfunction

	function [22:0] fn_add22_sub;
		input [21:0] a_in;
		input [21:0] b_in;
		reg [21:0] g0_n, p0_n, p0, g1, p1, g2_n, p2_n, g3, p3, g4_n, p4_n, g5;
		begin
			g0_n = ~(a_in & b_in);
			p0_n = ~(a_in | b_in);
			p0   = g0_n & ~p0_n;
			g1   = ~(g0_n & (p0_n | {g0_n[20:0], 1'b0}));
			p1   = ~(p0_n | {p0_n[20:0], 1'b1});
			g2_n = ~(g1   | (p1   & {g1[19:0],   2'b10}));
			p2_n = ~(p1   & {p1[19:0],   2'b00});
			g3   = ~(g2_n & (p2_n | {g2_n[17:0], 4'h0}));
			p3   = ~(p2_n | {p2_n[17:0], 4'hF});
			g4_n = ~(g3   | (p3   & {g3[13:0],   8'hFF}));
			p4_n = ~(p3   & {p3[13:0],   8'h00});
			g5   = ~(g4_n & (p4_n | {g4_n[5:0],  16'h0000}));
			fn_add22_sub = {g5[21], p0 ^ {g5[20:0], 1'b1}};
		end
	endfunction

	function [22:0] fn_add22_co;
		input [21:0] a_in;
		input [21:0] b_in;
		reg [21:0] g0_n, p0_n, p0, g1, p1, g2_n, p2_n, g3, p3, g4_n, p4_n, g5;
		begin
			g0_n = ~(a_in & b_in);
			p0_n = ~(a_in | b_in);
			p0   = g0_n & ~p0_n;
			g1   = ~(g0_n & (p0_n | {g0_n[20:0], 1'b1}));
			p1   = ~(p0_n | {p0_n[20:0], 1'b1});
			g2_n = ~(g1   | (p1   & {g1[19:0],   2'b00}));
			p2_n = ~(p1   & {p1[19:0],   2'b00});
			g3   = ~(g2_n & (p2_n | {g2_n[17:0], 4'hF}));
			p3   = ~(p2_n | {p2_n[17:0], 4'hF});
			g4_n = ~(g3   | (p3   & {g3[13:0],   8'h00}));
			p4_n = ~(p3   & {p3[13:0],   8'h00});
			g5   = ~(g4_n & (p4_n | {g4_n[5:0],  16'hFFFF}));
			fn_add22_co = {g5[21], p0 ^ {g5[20:0], 1'b0}};
		end
	endfunction

	function [23:0] fn_add23_ci;
		input [22:0] a_in;
		input [22:0] b_in;
		input ci;
		reg [22:0] g0_n, p0_n, p0, g1, p1, g2_n, p2_n, g3, p3, g4_n, p4_n, g5;
		begin
			g0_n = ~(a_in & b_in);
			p0_n = ~(a_in | b_in);
			p0   = g0_n & ~p0_n;
			g1   = ~(g0_n & (p0_n | {g0_n[21:0], ~ci}));
			p1   = ~(p0_n | {p0_n[21:0], 1'b1});
			g2_n = ~(g1   | (p1   & {g1[20:0],   ci, 1'b0}));
			p2_n = ~(p1   & {p1[20:0],   2'b00});
			g3   = ~(g2_n & (p2_n | {g2_n[18:0], {4{~ci}}}));
			p3   = ~(p2_n | {p2_n[18:0], 4'hF});
			g4_n = ~(g3   | (p3   & {g3[14:0],   {8{ci}}}));
			p4_n = ~(p3   & {p3[14:0],   8'h00});
			g5   = ~(g4_n & (p4_n | {g4_n[6:0],  {16{~ci}}}));
			fn_add23_ci = {g5[22], p0 ^ {g5[21:0], ci}};
		end
	endfunction


	function fn_cmp_gt8;
		input [7:0] a_in;
		input [7:0] b_in;
		reg [7:0] g0_n, t0_n, g1, t1, g2_n, t2_n, g3;
		begin
			/* a > b <=> b < a */
			g0_n = ~(a_in & ~b_in);
			t0_n = ~(a_in | ~b_in);
			g1   = ~(g0_n & (t0_n | {g0_n[6:0], 1'b1}));
			t1   = ~(t0_n | {t0_n[6:0], 1'b1});
			g2_n = ~(g1   | (t1   & {g1[5:0],   2'b00}));
			t2_n = ~(t1   & {t1[5:0],   2'b00});
			g3   = ~(g2_n & (t2_n | {g2_n[3:0], 4'hF}));
			fn_cmp_gt8 = g3[7];
		end
	endfunction

	function fn_cmp_gt9;
		input [8:0] a_in;
		input [8:0] b_in;
		reg [8:0] g0_n, t0_n, g1, t1, g2_n, t2_n, g3, t3, g4_n;
		begin
			g0_n = ~(a_in & ~b_in);
			t0_n = ~(a_in | ~b_in);
			g1   = ~(g0_n & (t0_n | {g0_n[7:0], 1'b1}));
			t1   = ~(t0_n | {t0_n[7:0], 1'b1});
			g2_n = ~(g1   | (t1   & {g1[6:0],   2'b00}));
			t2_n = ~(t1   & {t1[6:0],   2'b00});
			g3   = ~(g2_n & (t2_n | {g2_n[4:0], 4'hF}));
			t3   = ~(t2_n | {t2_n[4:0], 4'hF});
			g4_n = ~(g3   | (t3   & {g3[0],     8'h00}));
			fn_cmp_gt9 = ~g4_n[8];
		end
	endfunction

	wire [17:0] dma_rptr_next = fn_inc18(dma_rptr);
	wire unused_dr_co = 1'b0;

	wire [31:0] dma_sem_next = fn_inc32(dma_sem);
	wire unused_ds_co = 1'b0;

	assign dma_req_valid        = dma_req_v;
	assign dma_src_base         = dma_base;
	assign dma_dst_base         = dma_dst_base_r;
	assign dma_src_row_stride   = dma_src_row_stride_r;
	assign dma_dst_row_stride   = dma_dst_row_stride_r;
	assign dma_src_slice_stride = dma_src_slice_stride_r;
	assign dma_dst_slice_stride = dma_dst_slice_stride_r;
	assign dma_copy_w           = dma_copy_w_r;
	assign dma_copy_h           = dma_copy_h_r;
	assign dma_copy_d           = dma_copy_d_r;
	assign dma_empty            = (dma_wptr == dma_rptr);
	assign dma_busy             = dma_active || (dma_wptr != dma_rptr);

	wire [4:0] size0_ml = size_m_lo[0];
	wire [4:0] size0_mh = size_m_hi[0];
	wire [4:0] size0_nl = size_n_lo[0];
	wire [4:0] size0_nh = size_n_hi[0];
	wire [4:0] size1_ml = size_m_lo[1];
	wire [4:0] size1_mh = size_m_hi[1];
	wire [4:0] size1_nl = size_n_lo[1];
	wire [4:0] size1_nh = size_n_hi[1];
	wire [4:0] size2_ml = size_m_lo[2];
	wire [4:0] size2_mh = size_m_hi[2];
	wire [4:0] size2_nl = size_n_lo[2];
	wire [4:0] size2_nh = size_n_hi[2];

	reg [21:0] mask0_r, mask1_r, mask2_r;
	reg [22:0] nwords0_r, nwords1_r, nwords2_r;

	wire [21:0] mask [0:2];
	assign mask[0] = mask0_r;
	assign mask[1] = mask1_r;
	assign mask[2] = mask2_r;

	wire [22:0] nwords [0:2];
	assign nwords[0] = nwords0_r;
	assign nwords[1] = nwords1_r;
	assign nwords[2] = nwords2_r;
	wire unused_size_mn = &{1'b0, size0_ml, size0_mh, size0_nl, size0_nh,
		size1_ml, size1_mh, size1_nl, size1_nh,
		size2_ml, size2_mh, size2_nl, size2_nh};

	(* max_fanout = 16 *) reg [1:0] active_qid;
	reg [1:0] interrupted_qid;
	reg [21:0] saved_rptr;
	reg [31:0] ctx_base;
	reg ctx_base_z_r;
	reg preempt_pending;
	(* max_fanout = 12, extract_enable = "no" *) reg preempt_active;
	reg preempt_saved;
	reg preempt_auto;
	reg [3:0] prio_mode;
	reg preempt_pulse;
	reg [1:0] last_non_q0;
	reg size0_bad_r;
	reg run_prev_r;

	(* keep = "true" *) reg [31:0] wdata_a, wdata_b, wdata_c, wdata_d;
	reg [4:0] dec_sz_r;
	reg dec_sz_nz_r;
	(* keep = "true" *) reg [8:0]  wdata_d1;
	(* keep = "true" *) reg [31:0] wmask_a, wmask_b, wmask_c;
	wire [4:0] hcr_dec_sz_w = decode_ring_size(hcr_wdata);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wdata_a  <= 32'd0;
			wdata_b  <= 32'd0;
			wdata_c  <= 32'd0;
			wdata_d  <= 32'd0;
			dec_sz_r <= 5'd0;
			dec_sz_nz_r <= 1'b0;
			wdata_d1 <= 9'd0;
			wmask_a  <= 32'd0;
			wmask_b  <= 32'd0;
			wmask_c  <= 32'd0;
		end else begin
			wdata_a  <= hcr_wdata;
			wdata_b  <= hcr_wdata;
			wdata_c  <= hcr_wdata;
			wdata_d  <= hcr_wdata;
			dec_sz_r <= hcr_dec_sz_w;
			dec_sz_nz_r <= (hcr_dec_sz_w != 5'd0);
			wdata_d1 <= hcr_wdata[8:0];
			wmask_a  <= hcr_wmask;
			wmask_b  <= hcr_wmask;
			wmask_c  <= hcr_wmask;
		end
	end
	reg [7:0] sema [0:7];
	reg [2:0] queue_sema_id [0:2];
	reg [2:0] queue_sema_wait;

	wire [1:0] sema_cmd = wdata_d1[1:0];
	wire [2:0] sema_w_id = wdata_d1[4:2];
	wire [1:0] sema_w_qid = wdata_d1[6:5];
	wire sema_set_q_wait = wdata_d1[7];
	wire sema_clr_q_wait = wdata_d1[8];

	wire [7:0] sema_cur;
	wire [7:0] sema_op_val = (wdata_d[23:16] == 8'd0) ? 8'd1 : wdata_d[23:16];
	wire [7:0] sema_next;
	wire sema_co;

	assign sema_cur = sema[wdata_d[4:2]];

	assign sema_next = fn_addsub8(sema_cur, sema_op_val, wdata_d[1:0] == 2'd2);
	assign sema_co = 1'b0;

	/*
	 * Active Queue Signals & Status
	 */
	wire [2:0] q_empty;
	assign q_empty[0] = (wptr[0] == rptr[0]);
	assign q_empty[1] = (wptr[1] == rptr[1]);
	assign q_empty[2] = (wptr[2] == rptr[2]);

	wire [2:0] has_work;
	assign has_work[0] = !q_empty[0] && !(queue_sema_wait[0] && (sema[queue_sema_id[0]] == 8'd0));
	assign has_work[1] = !q_empty[1] && !(queue_sema_wait[1] && (sema[queue_sema_id[1]] == 8'd0));
	assign has_work[2] = !q_empty[2] && !(queue_sema_wait[2] && (sema[queue_sema_id[2]] == 8'd0));

	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] aqid_av_r0a, aqid_av_r0b, aqid_av_r1a, aqid_av_r1b, aqid_av_r2, aqid_av_r3;

	(* keep = "true" *) reg [1:0] aqid_f [0:28];
	(* keep = "true" *) reg [3:0] preempt_pend_sr_r;
	wire [21:0] wptr_act = {
		wptr[aqid_f[3]][21:17], wptr[aqid_f[2]][16:11],
		wptr[aqid_f[1]][10:6],  wptr[aqid_f[0]][5:0]
	};
	wire [21:0] rptr_act = {
		rptr[aqid_f[7]][21:17], rptr[aqid_f[6]][16:11],
		rptr[aqid_f[5]][10:6],  rptr[aqid_f[4]][5:0]
	};
	wire [63:0] base_act = {
		base[aqid_f[13]][63:32],
		base[aqid_f[13]][31:28], base[aqid_f[12]][27:24],
		base[aqid_f[11]][23:18], base[aqid_f[10]][17:12],
		base[aqid_f[9]][11:6],   base[aqid_f[8]][5:0]
	};
	wire [21:0] mask_act = {
		mask[aqid_f[17]][21:17], mask[aqid_f[16]][16:11],
		mask[aqid_f[15]][10:6],  mask[aqid_f[14]][5:0]
	};
	wire [22:0] nwords_act = {
		nwords[aqid_f[21]][22:18], nwords[aqid_f[20]][17:12],
		nwords[aqid_f[19]][11:6],  nwords[aqid_f[18]][5:0]
	};

	/*
	 * Arbiter Selection
	 */
	wire [1:0] aqid_f22 = aqid_f[22];
	reg [1:0] rr_next1, rr_next2;
	always @(*) begin
		case (aqid_f22)
		2'd0: begin rr_next1 = 2'd1; rr_next2 = 2'd2; end
		2'd1: begin rr_next1 = 2'd2; rr_next2 = 2'd0; end
		default: begin rr_next1 = 2'd0; rr_next2 = 2'd1; end
		endcase
	end

	reg [1:0] next_qid;
	reg [2:0] has_work_r;
	reg q0_empty_r;
	reg [1:0] q0_empty_rep, preempt_act_rep, aqid_nz_rep;
	wire [2:0] hw_sel = has_work_r;
	wire q0_empty_sel    = q0_empty_rep[0];
	wire q0_empty_sel_b  = q0_empty_rep[1];
	wire preempt_act_sel = preempt_act_rep[1];
	wire [1:0] q0_empty_b    = q0_empty_rep;
	wire [1:0] preempt_act_b = preempt_act_rep;
	wire [1:0] aqid_nz_b     = aqid_nz_rep;
	reg pm_strict_r, pm_rr_r;
	always @(*) begin
		if (preempt_active) begin
			next_qid = 2'd0;
		end else if (pm_strict_r) begin
			/* Strict Priority: Q0 > Q1 > Q2 */
			next_qid = hw_sel[0] ? 2'd0 :
				hw_sel[1] ? 2'd1 :
				hw_sel[2] ? 2'd2 : active_qid;
		end else if (pm_rr_r) begin
			/* Pure Round Robin */
			next_qid = hw_sel[rr_next1] ? rr_next1 :
				hw_sel[rr_next2] ? rr_next2 : active_qid;
		end else begin
			/* Balanced: Graphics prioritized, Compute & Copy interleaved */
			next_qid = hw_sel[0] ? 2'd0 :
				(last_non_q0 == 2'd1) ? (hw_sel[2] ? 2'd2 : (hw_sel[1] ? 2'd1 : 2'd0)) :
				(hw_sel[1] ? 2'd1 : (hw_sel[2] ? 2'd2 : 2'd0));
		end
	end

	(* max_fanout = 12, extract_enable = "no" *) reg [3:0] st;
	(* keep = "true" *) reg [3:0] st_b;
	(* dont_touch = "true" *)
	reg st_is_rsp_r, pf_st_is_rsp_r;
	reg ret_n;	/* the read is for R_N (else R_HDR) */
	(* max_fanout = 12, extract_enable = "no" *) reg [21:0] cur;	/* the header's dword index */
	reg [15:0] n;	/* dwords after the header */
	(* max_fanout = 16, extract_enable = "yes" *) reg [15:0] k;	/* R_N: dword of the packet on n_data (0 = header) */
	reg [7:0] tag;
	(* max_fanout = 16, extract_enable = "no" *) reg [31:0] hdr_data;
	(* max_fanout = 16 *) reg step_pend;
	(* max_fanout = 16 *) reg stale;
	reg h_bad_r, h_novf_r;
	reg h_bad_words_r, h_bad_avail_r;
	reg [1:0] h_class_r;
	reg [31:0] v_hdr_r;

	/*
	 * 8-entry circular prefetch line buffer (256 bytes = 64 words for 32B lines)
	 */
	reg [7:0] buf_valid;
	(* max_fanout = 16 *) reg [LA_W-1:0] buf_tag [0:7];
	reg [LINE_BYTES*8-1:0] buf_data [0:7];

	wire [LA_W-1:0] want_line;
	(* max_fanout = 16, extract_enable = "no" *) reg [LA_W-1:0] pf_line;
	wire [2:0] pf_idx;
	(* keep = "true" *) reg [2:0] pf_idx_rep [0:36];
	(* keep = "true" *) reg [15:0] rsp_ok_tag0_rep, rsp_ok_tag1_rep;
	reg rsp_is_tag0_r, rsp_is_tag1_r, rsp_is_tag2_r, rsp_is_tag3_r;
	reg rsp_err_tag0_r, rsp_error_r;
	reg [LINE_BYTES*8-1:0] rsp_rdata_r;
	(* keep = "true" *) reg [35:0] st_is_rsp_rep, pf_st_is_rsp_rep;
	(* keep = "true" *) reg [3:0] st_rreq_b, st_rrsp_b;
	(* keep = "true" *) reg [7:2] pa_hdr_lo_rep_r;
	(* keep = "true" *) reg [3:0] st_idle_age_r, hcr_we_age_r;
	(* keep = "true" *) reg [15:0] st_is_idle_w4a, st_is_idle_w4b, st_rn_w4a, st_rn_w4b;
	(* keep = "true" *) reg [15:0] hit_n_w4a, hit_n_w4b, k_eq_n_w4a, k_eq_n_w4b;
	(* keep = "true" *) reg [15:0] st_is_idle_mt, st_rn_mt, hit_n_mt, k_eq_n_mt;
	(* keep = "true" *) reg [3:0] pf_req_b, pf_rsp_b, pf_idle_b;
	(* keep = "true" *) reg [3:0] rsp_tag0_rep, rsp_tag1_rep;
	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n) begin
			rsp_ok_tag0_rep <= 16'd0;
			rsp_ok_tag1_rep <= 16'd0;
			rsp_is_tag0_r   <= 1'b0;
			rsp_is_tag1_r   <= 1'b0;
			rsp_is_tag2_r   <= 1'b0;
			rsp_is_tag3_r   <= 1'b0;
			rsp_err_tag0_r  <= 1'b0;
			rsp_error_r     <= 1'b0;
			rsp_rdata_r     <= {(LINE_BYTES*8){1'b0}};
			rsp_tag0_rep    <= 4'd0;
			rsp_tag1_rep    <= 4'd0;
		end else begin
			rsp_ok_tag0_rep <= {16{rsp_valid && (rsp_tag[1:0] == 2'd0) && !rsp_error}};
			rsp_ok_tag1_rep <= {16{rsp_valid && (rsp_tag[1:0] == 2'd1) && !rsp_error}};
			rsp_is_tag0_r   <= rsp_valid && (rsp_tag[1:0] == 2'd0);
			rsp_is_tag1_r   <= rsp_valid && (rsp_tag[1:0] == 2'd1);
			rsp_is_tag2_r   <= rsp_valid && (rsp_tag[1:0] == 2'd2);
			rsp_is_tag3_r   <= rsp_valid && (rsp_tag[1:0] == 2'd3);
			rsp_err_tag0_r  <= rsp_valid && (rsp_tag[1:0] == 2'd0) && rsp_error;
			rsp_error_r     <= rsp_error;
			rsp_rdata_r     <= rsp_rdata;
			rsp_tag0_rep    <= {4{rsp_valid && (rsp_tag[1:0] == 2'd0)}};
			rsp_tag1_rep    <= {4{rsp_valid && (rsp_tag[1:0] == 2'd1)}};
		end
	end
	wire rsp_ok_tag1 = rsp_ok_tag1_rep[0];
	wire rsp_ok_tag0 = rsp_ok_tag0_rep[0];
	wire pf_wr_lo = pf_st_is_rsp_r && rsp_ok_tag1;
	wire dm_wr_lo = st_is_rsp_r && rsp_ok_tag0;
	(* keep = "true" *) reg [3:0] dm_wr_tag_r;

	/*
	 * The dword wanted as byte address in memory
	 */
	(* max_fanout = 16 *) reg [ADDR_W-1:0] pa;
	(* keep = "true" *) reg [3:0] w4_oh_r        [0:31];
	(* keep = "true" *) reg [3:0] m4_oh_r        [0:7];
	(* keep = "true" *) reg [3:0] t4_oh_r        [0:1];
	(* keep = "true" *) reg [5:0] pa_low_rep     [0:1];
	(* keep = "true" *) reg [2:0] pa_widx_mid_r  [0:3];
	(* keep = "true" *) reg [2:0] pa_widx_rep    [0:40];
	(* keep = "true" *) reg [5:0] pa_hdr_low_rep [0:15];
	reg [WS-1:0] pa_word_gen;
	reg [2:0]    pa_widx_gen;
	wire [2:0] pa_widx_r = (LINE_BYTES == 32) ? pa_widx_rep[40] : pa_widx_gen;
	wire [ADDR_W-1:0] want_addr = pa;
	assign want_line = want_addr[ADDR_W-1:LINE_SHIFT];
	wire [WS-1:0] want_word = want_addr[LINE_SHIFT-1:2];
	wire [2:0] want_idx = want_line[2:0];

	wire [LA_W-1:0] wr_line_mux;
	assign wr_line_mux[6:0]       = (st_is_rsp_rep[32] && rsp_ok_tag0_rep[8])  ? want_line[6:0]       : pf_line[6:0];
	assign wr_line_mux[13:7]      = (st_is_rsp_rep[33] && rsp_ok_tag0_rep[9])  ? want_line[13:7]      : pf_line[13:7];
	assign wr_line_mux[20:14]     = (st_is_rsp_rep[34] && rsp_ok_tag0_rep[10]) ? want_line[20:14]     : pf_line[20:14];
	assign wr_line_mux[LA_W-1:21] = (st_is_rsp_rep[35] && rsp_ok_tag0_rep[11]) ? want_line[LA_W-1:21] : pf_line[LA_W-1:21];

	wire [7:0] bv_pf_hit, bv_dm_hit;
	genvar g_bi, g_sl;
	generate
		if (LINE_BYTES == 32) begin : g_wr_32
			for (g_sl = 0; g_sl < 32; g_sl = g_sl + 1) begin : g_sl_wr
				wire pf_wr_sl = pf_st_is_rsp_rep[g_sl] && rsp_ok_tag1_rep[g_sl >> 2];
				wire dm_wr_sl = st_is_rsp_rep[g_sl]    && rsp_ok_tag0_rep[g_sl >> 2];
				for (g_bi = 0; g_bi < 8; g_bi = g_bi + 1) begin : g_bi_wr
					wire slice_we = (pf_wr_sl && (pf_idx_rep[g_sl] == g_bi[2:0])) ||
					                (dm_wr_sl && (pa_widx_rep[g_sl] == g_bi[2:0]));
					always @(posedge clk) begin
						if (slice_we)
							buf_data[g_bi][g_sl*8 +: 8] <= rsp_rdata_r[g_sl*8 +: 8];
					end
				end
			end
			for (g_bi = 0; g_bi < 8; g_bi = g_bi + 1) begin : g_tag_bv_wr
				wire pf_hit_t0 = pf_st_is_rsp_rep[32] && rsp_ok_tag1_rep[12] && (pf_idx_rep[32] == g_bi[2:0]);
				wire dm_hit_t0 = st_is_rsp_rep[32]    && rsp_ok_tag0_rep[12] && (pa_widx_rep[32] == g_bi[2:0]);
				wire pf_hit_t1 = pf_st_is_rsp_rep[33] && rsp_ok_tag1_rep[13] && (pf_idx_rep[33] == g_bi[2:0]);
				wire dm_hit_t1 = st_is_rsp_rep[33]    && rsp_ok_tag0_rep[13] && (pa_widx_rep[33] == g_bi[2:0]);
				wire pf_hit_t2 = pf_st_is_rsp_rep[34] && rsp_ok_tag1_rep[14] && (pf_idx_rep[34] == g_bi[2:0]);
				wire dm_hit_t2 = st_is_rsp_rep[34]    && rsp_ok_tag0_rep[14] && (pa_widx_rep[34] == g_bi[2:0]);
				wire pf_hit_t3 = pf_st_is_rsp_rep[35] && rsp_ok_tag1_rep[15] && (pf_idx_rep[35] == g_bi[2:0]);
				wire dm_hit_t3 = st_is_rsp_rep[35]    && rsp_ok_tag0_rep[15] && (pa_widx_rep[35] == g_bi[2:0]);
				assign bv_pf_hit[g_bi] = pf_wr_lo && (pf_idx_rep[36] == g_bi[2:0]);
				assign bv_dm_hit[g_bi] = dm_wr_lo && (pa_widx_rep[36] == g_bi[2:0]);
				always @(posedge clk) begin
					if (pf_hit_t0 || dm_hit_t0) buf_tag[g_bi][6:0]       <= wr_line_mux[6:0];
					if (pf_hit_t1 || dm_hit_t1) buf_tag[g_bi][13:7]      <= wr_line_mux[13:7];
					if (pf_hit_t2 || dm_hit_t2) buf_tag[g_bi][20:14]     <= wr_line_mux[20:14];
					if (pf_hit_t3 || dm_hit_t3) buf_tag[g_bi][LA_W-1:21] <= wr_line_mux[LA_W-1:21];
				end
			end
		end else begin : g_wr_gen
			for (g_bi = 0; g_bi < 8; g_bi = g_bi + 1) begin : g_tag_bv_wr_g
				wire pf_hit_w = pf_wr_lo && (pf_line[2:0] == g_bi[2:0]);
				wire dm_hit_w = dm_wr_lo && (pa_widx_gen == g_bi[2:0]);
				assign bv_pf_hit[g_bi] = pf_hit_w;
				assign bv_dm_hit[g_bi] = dm_hit_w;
				always @(posedge clk) begin
					if (pf_hit_w || dm_hit_w) begin
						buf_data[g_bi] <= rsp_rdata_r;
						buf_tag[g_bi]  <= wr_line_mux;
					end
				end
			end
		end
	endgenerate

	reg [LA_W-1:0] cur_tag_r;
	reg cur_valid_r;
	wire cur_hit_comb = cur_valid_r && (cur_tag_r == want_line);

	/* 3-stage 4:1 -> 4:1 -> 4:1 read mux across 64 cache words (<= 12 cmos3, fo <= 16). */
	wire [31:0] h4_byte [0:15];
	wire [31:0] m4_word [0:3];
	wire [31:0] want_data;
	genvar g_h, g_m, g_hw, g_nb;
	generate
		if (LINE_BYTES == 32) begin : g_rd_32
			for (g_h = 0; g_h < 16; g_h = g_h + 1) begin : gen_h4_word
				localparam integer HLN = g_h >> 1;
				localparam integer HHF = g_h & 1;
				for (g_hw = 0; g_hw < 2; g_hw = g_hw + 1) begin : gen_h4_hw
					wire [3:0] w4 = w4_oh_r[g_h*2 + g_hw];
					assign h4_byte[g_h][g_hw*16 +: 16] =
						({16{w4[0]}} & buf_data[HLN][(HHF*4 + 0)*32 + g_hw*16 +: 16]) |
						({16{w4[1]}} & buf_data[HLN][(HHF*4 + 1)*32 + g_hw*16 +: 16]) |
						({16{w4[2]}} & buf_data[HLN][(HHF*4 + 2)*32 + g_hw*16 +: 16]) |
						({16{w4[3]}} & buf_data[HLN][(HHF*4 + 3)*32 + g_hw*16 +: 16]);
				end
			end
			for (g_m = 0; g_m < 4; g_m = g_m + 1) begin : gen_m4_word
				for (g_hw = 0; g_hw < 2; g_hw = g_hw + 1) begin : gen_m4_hw
					wire [3:0] m4 = m4_oh_r[g_m*2 + g_hw];
					assign m4_word[g_m][g_hw*16 +: 16] =
						({16{m4[0]}} & h4_byte[g_m*4 + 0][g_hw*16 +: 16]) |
						({16{m4[1]}} & h4_byte[g_m*4 + 1][g_hw*16 +: 16]) |
						({16{m4[2]}} & h4_byte[g_m*4 + 2][g_hw*16 +: 16]) |
						({16{m4[3]}} & h4_byte[g_m*4 + 3][g_hw*16 +: 16]);
				end
			end
			for (g_nb = 0; g_nb < 2; g_nb = g_nb + 1) begin : gen_want_data
				wire [3:0] t4 = t4_oh_r[g_nb];
				assign want_data[g_nb*16 +: 16] =
					({16{t4[0]}} & m4_word[0][g_nb*16 +: 16]) |
					({16{t4[1]}} & m4_word[1][g_nb*16 +: 16]) |
					({16{t4[2]}} & m4_word[2][g_nb*16 +: 16]) |
					({16{t4[3]}} & m4_word[3][g_nb*16 +: 16]);
			end
		end else begin : g_rd_gen
			assign want_data = buf_data[pa_widx_gen][{pa_word_gen, 5'd0} +: 32];
		end
	endgenerate
	reg hit_n_r;
	reg [1:0] hdr_wait;
	wire hit_n = hit_n_r;
	wire hit   = hit_n_r;

	wire ctx_base_zero = (ctx_base == 32'd0);
	wire prot_zero_hold = (HAS_PMEM != 0) && (CLASS_V != 0) && !fw_prot_zero_done;
	wire run_go = run && !prot_zero_hold;
	wire step_go = step_pend && !prot_zero_hold;
	wire go = (run_go && !halt) || step_go;
	wire go_sel = go;

	(* keep = "true" *) reg hcr_we_cfg;
	(* keep = "true" *) reg [3:0] hcr_we_cfg_open_r;
	(* keep = "true" *) reg [9:0] widx_a, widx_b;
	(* keep = "true" *) reg [2:0] doorbell;
	(* keep = "true" *) reg [3:0] doorbell0_rep;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			hcr_we_cfg <= 1'b0;
			hcr_we_cfg_open_r <= 4'd0;
			widx_a     <= 10'd0;
			widx_b     <= 10'd0;
			doorbell   <= 3'd0;
			doorbell0_rep <= 4'd0;
		end else begin
			hcr_we_cfg <= hcr_we && (hcr_widx[9:6] == 4'd0);
			hcr_we_cfg_open_r <= {4{hcr_we && (hcr_widx[9:6] == 4'd0) && open && !halt}};
			widx_a     <= hcr_widx;
			widx_b     <= hcr_widx;
			doorbell[0] <= hcr_we && (hcr_widx[9:6] == 4'd0) && (hcr_widx[5:0] == I_WPTR0[5:0]);
			doorbell[1] <= 1'b0;
			doorbell[2] <= 1'b0;
			doorbell0_rep <= {4{hcr_we && (hcr_widx[9:6] == 4'd0) && (hcr_widx[5:0] == I_WPTR0[5:0])}};
		end
	end
	wire [2:0] doorbell_w = doorbell;

	wire [21:0] wptr_new0 = ((wptr[0] & ~wmask_c[21:0]) | (wdata_c[21:0] & wmask_c[21:0])) & mask[0];
	wire [21:0] wptr_new1 = ((wptr[1] & ~wmask_c[21:0]) | (wdata_c[21:0] & wmask_c[21:0])) & mask[1];
	wire [21:0] wptr_new2 = ((wptr[2] & ~wmask_c[21:0]) | (wdata_c[21:0] & wmask_c[21:0])) & mask[2];

	/* Header decode (from registered hdr_data) — flat 3-LUT decode */
	wire [7:0] hd_op7 = hdr_data[7:0];
	wire hd_10_18 = (hd_op7[7:4] == 4'h1) && (!hd_op7[3] || !(hd_op7[2] | hd_op7[1] | hd_op7[0]));
	wire hd_20_37 = (hd_op7[7:5] == 3'b001) && (!(hd_op7[4] & hd_op7[3]) || (hd_op7 == 8'h3C) || ((GHCI_MINOR != 0) && (hd_op7 == 8'h38)));
	wire hd_40_46 = (hd_op7[7:3] == 5'b01000) && !(&hd_op7[2:0]);
	wire hd_50_57 = (hd_op7[7:3] == 5'b01010);
	wire hd_nop_or_unk = ((hd_op7 == 8'h00) || (hd_op7 >= 8'h19)) && (hdr_data[23:16] != 8'hA5) && (hdr_data[29:24] == 6'd0);
	wire is_pad_hdr = (GHCI_ONLY != 0) ? 1'b0 : ((hdr_data[31:30] == 2'b11) && (hdr_data[29:16] == 14'd0));
	wire is_ghci = (GHCI_ONLY != 0) ? 1'b1 : (!is_pad_hdr && (((hd_10_18 || hd_20_37 || hd_40_46 || hd_50_57) && (|hdr_data[15:8])) || (hd_nop_or_unk && ((|hdr_data[15:8]) || (hd_op7 != 8'h00)))));
	wire [7:0] ghci_n = (hdr_data[15:8] == 8'd0) ? 8'd0 : fn_dec8(hdr_data[15:8]);
	wire ghci_n_bo = 1'b0;
	reg [15:0] hdr_data_cmp_r;
	wire [7:0] hdc_op7 = hdr_data_cmp_r[7:0];
	wire hdc_10_18 = (hdc_op7[7:4] == 4'h1) && (!hdc_op7[3] || !(hdc_op7[2] | hdc_op7[1] | hdc_op7[0]));
	wire hdc_20_37 = ((hdc_op7[7:5] == 3'b001) && !(hdc_op7[4] & hdc_op7[3])) || (hdc_op7 == 8'h3C) || ((GHCI_MINOR != 0) && (hdc_op7 == 8'h38));
	wire hdc_40_46 = (hdc_op7[7:3] == 5'b01000) && !(&hdc_op7[2:0]);
	wire hdc_50_57 = (hdc_op7[7:3] == 5'b01010);
	wire is_ghci_cmp = (GHCI_ONLY != 0) ? 1'b1 : (!is_pad_hdr && (((hdc_10_18 || hdc_20_37 || hdc_40_46 || hdc_50_57) && (|hdr_data_cmp_r[15:8])) || (hd_nop_or_unk && ((|hdr_data_cmp_r[15:8]) || (hdc_op7 != 8'h00)))));
	wire fw_op_1x = (hd_op7[7:4] == 4'h1) && ((!hd_op7[3] && (hd_op7[2:0] != 3'd5)) || (hd_op7[3:0] == 4'h8));
	wire fw_op_2x = (hd_op7[7:4] == 4'h2) && (
		!hd_op7[3] ? (hd_op7[2:0] != 3'd3) :
		((hd_op7[2:0] != 3'd5) && ((GHCI_MINOR != 0) || (hd_op7[2:0] != 3'd7)))
	);
	wire fw_op_3x = (hd_op7[7:4] == 4'h3) && (
		(hd_op7[3:0] == 4'h0) || ((HAS_SECONDARY_RING != 0) && (hd_op7[3:0] == 4'h2)) ||
		(hd_op7[3:0] == 4'h5) || (hd_op7[3:0] == 4'h6) || (hd_op7[3:0] == 4'h7) ||
		((GHCI_MINOR != 0) && (hd_op7[3:0] == 4'h8)) || (hd_op7[3:0] == 4'hC));
	wire fw_op_4x = (hd_op7[7:3] == 5'b01000) && !(&hd_op7[2:0]);
	wire is_ghci_fw = (CLASS_V != 0) && is_ghci && (fw_op_1x || fw_op_2x || fw_op_3x || fw_op_4x);
	wire [1:0] h_class = is_ghci_cmp ? (is_ghci_fw ? 2'd2 : 2'd0) : hdr_data[31:30];
	wire [15:0] h_n = {
		is_ghci_cmp ? 8'd0   : (hdr_data[31] ? hdr_data[15:8] : 8'd0),
		is_ghci     ? ghci_n : hdr_data[7:0]
	};

	reg [21:0] cur_av_r;
	reg [21:0] wptr_act_r;
	reg [21:0] mask_act_r;
	reg [22:0] nwords_act_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			wptr_act_r   <= 22'd0;
			mask_act_r   <= 22'd0;
			nwords_act_r <= 23'd0;
		end else begin
			wptr_act_r   <= wptr_act;
			mask_act_r   <= mask_act;
			nwords_act_r <= nwords_act;
		end
	end

	wire [15:0] av_lo15_w  = fn_add15_ci(wptr_act_r[14:0], ~cur_av_r[14:0], 1'b1);
	wire [8:0]  av_hi0_w   = fn_add8_ci({1'b0, wptr_act_r[21:15]}, {1'b0, ~cur_av_r[21:15]}, 1'b0);
	wire [8:0]  av_hi1_w   = fn_add8_ci({1'b0, wptr_act_r[21:15]}, {1'b0, ~cur_av_r[21:15]}, 1'b1);
	wire [15:0] rem_lo15_w = fn_add15_ci(nwords_act_r[14:0], ~cur_av_r[14:0], 1'b0);
	wire [8:0]  rem_hi0_w  = fn_add8_ci(nwords_act_r[22:15], {1'b1, ~cur_av_r[21:15]}, 1'b0);
	wire [8:0]  rem_hi1_w  = fn_add8_ci(nwords_act_r[22:15], {1'b1, ~cur_av_r[21:15]}, 1'b1);

	reg [15:0] av_lo15_r, rem_lo15_r;
	reg        rem_lo15_c_r0, rem_lo15_c_r1;
	reg [6:0]  av_hi0_r, av_hi1_r;
	reg [8:0]  rem_hi0_r, rem_hi1_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			av_lo15_r     <= 16'd0;
			av_hi0_r      <= 7'd0;
			av_hi1_r      <= 7'd0;
			rem_lo15_r    <= 16'd0;
			rem_lo15_c_r0 <= 1'b0;
			rem_lo15_c_r1 <= 1'b0;
			rem_hi0_r     <= 9'd0;
			rem_hi1_r     <= 9'd0;
		end else begin
			av_lo15_r     <= av_lo15_w;
			av_hi0_r      <= av_hi0_w[6:0];
			av_hi1_r      <= av_hi1_w[6:0];
			rem_lo15_r    <= rem_lo15_w;
			rem_lo15_c_r0 <= rem_lo15_w[15];
			rem_lo15_c_r1 <= rem_lo15_w[15];
			rem_hi0_r     <= rem_hi0_w;
			rem_hi1_r     <= rem_hi1_w;
		end
	end

	wire [21:0] avail = {(av_lo15_r[15] ? av_hi1_r : av_hi0_r), av_lo15_r[14:0]} & mask_act_r;
	wire [22:0] rem_words_s   = {
		rem_lo15_c_r1 ? rem_hi1_r[7:4] : rem_hi0_r[7:4],
		rem_lo15_c_r0 ? rem_hi1_r[3:0] : rem_hi0_r[3:0],
		rem_lo15_r[14:0]
	};
	wire        rem_words_bo  = ~(rem_lo15_r[15] ? rem_hi1_r[8] : rem_hi0_r[8]);
	wire [8:0]  rem_lo8_p1_s  = fn_inc9({1'b0, rem_lo15_r[7:0]});
	wire [21:0] avail_d = 22'd0;
	wire [22:0] rem_sub_a = nwords_act_r;
	wire        avail_bo = 1'b0;
	(* max_fanout = 16 *) reg [21:0] avail_r;
	wire [21:0] avail_check = avail_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			avail_r <= 22'd0;
		else
			avail_r <= avail;
	end

	(* max_fanout = 16 *) reg [22:0] rem_words_r;
	(* max_fanout = 16 *) reg rem_words_bo_r;
	reg [8:0] rem_lo8_p1_r;
	wire rem_lo8_p1_s_co_unused = 1'b0;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			rem_words_r    <= 23'd0;
			rem_words_bo_r <= 1'b0;
			rem_lo8_p1_r   <= 9'd1;
		end else begin
			rem_words_r    <= rem_words_s;
			rem_words_bo_r <= rem_words_bo;
			rem_lo8_p1_r   <= rem_lo8_p1_s;
		end
	end

	wire [23:0] h_end_res = fn_add23_ci({1'b0, cur}, {7'd0, h_n}, 1'b1);
	reg  [5:0]  cur_p1_hi_r;
	wire [7:0]  cur_p1_hi_w = fn_inc8({2'b00, cur[21:16]});
	wire [15:0] p_end_lo15 = fn_add15_ci(cur[14:0], n[14:0], 1'b1);
	wire        p_end_b15  = cur[15] ^ n[15] ^ p_end_lo15[15];
	wire        p_end_c16  = (cur[15] & n[15]) | ((cur[15] | n[15]) & p_end_lo15[15]);
	wire [22:0] p_end_s    = {1'b0, p_end_c16 ? cur_p1_hi_r : cur[21:16], p_end_b15, p_end_lo15[14:0]};
	wire        p_end_co   = 1'b0;
	wire [22:0] h_end_s   = h_end_res[22:0];
	wire        h_end_co  = h_end_res[23];
	wire [22:0] h_end = h_end_s;
	wire rem_hi_nz   = |rem_words_r[22:16];
	wire rem_hi8_nz  = |rem_words_r[22:8];
	wire av_hi_nz    = |avail_check[21:16];
	wire av_hi8_nz   = |avail_check[21:8];
	wire rem_hi_b_gt = fn_cmp_gt8(hdr_data_cmp_r[15:8], rem_words_r[15:8]);
	wire rem_hi_b_eq = (hdr_data_cmp_r[15:8] == rem_words_r[15:8]);
	wire rem_lo_b_gt = fn_cmp_gt8(hdr_data_cmp_r[7:0],  rem_words_r[7:0]);
	wire av_hi_b_gt  = fn_cmp_gt8(hdr_data_cmp_r[15:8], avail_check[15:8]);
	wire av_hi_b_eq  = (hdr_data_cmp_r[15:8] == avail_check[15:8]);
	wire av_lo_b_gt  = fn_cmp_gt8(hdr_data_cmp_r[7:0],  avail_check[7:0]);
	wire av_lo_b_ge  = av_lo_b_gt || (hdr_data_cmp_r[7:0] == avail_check[7:0]);
	wire h_bad_ghci_w  = (hdr_data_cmp_r[15:8] == 8'd0) || (!rem_hi8_nz && fn_cmp_gt9({1'b0, hdr_data_cmp_r[15:8]}, rem_lo8_p1_r));
	wire h_bad_c2_w    = !rem_hi_nz  && (rem_hi_b_gt || (rem_hi_b_eq && rem_lo_b_gt));
	wire h_bad_lo_w    = !rem_hi8_nz && rem_lo_b_gt;
	wire h_bad_ghci_av = !av_hi8_nz  && fn_cmp_gt8(hdr_data_cmp_r[15:8], avail_check[7:0]);
	wire h_bad_c2_av   = !av_hi_nz   && (av_hi_b_gt || (av_hi_b_eq && av_lo_b_ge));
	wire h_bad_lo_av   = !av_hi8_nz  && av_lo_b_ge;
	wire h_bad_words   = rem_words_bo_r ||
		(is_ghci_cmp ? h_bad_ghci_w : (hdr_data[31] ? h_bad_c2_w : h_bad_lo_w));
	wire h_bad_avail   = is_ghci_cmp ? h_bad_ghci_av : (hdr_data[31] ? h_bad_c2_av : h_bad_lo_av);
	wire h_novf_words  = h_bad_words;
	wire h_bad         = h_bad_words || h_bad_avail;
	wire rem_lo8_p1_co_unused = 1'b0;
	wire h_novf = (h_class == 2'd2) && (CLASS_V == 0);
	wire [21:0] p_end = p_end_s[21:0] & mask_act_r;

	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n)
			has_work_r <= 3'd0;
		else if ((st == R_ADV) || (st == R_IDLE && preempt_active && ctx_base_zero && q0_empty_r))
			has_work_r <= 3'd0;
		else
			has_work_r <= has_work;
	end
	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n) begin
			q0_empty_r   <= 1'b0;
			q0_empty_rep <= 2'd0;
		end else if ((st == R_ADV) || (st == R_IDLE && preempt_active && ctx_base_zero && q0_empty_r) || doorbell0_rep[3]) begin
			q0_empty_r   <= 1'b0;
			q0_empty_rep <= 2'd0;
		end else begin
			q0_empty_r   <= q_empty[0];
			q0_empty_rep <= {2{q_empty[0]}};
		end
	end

	reg [21:0] p_end_r;
	(* keep = "true" *) reg [11:0] st_radv_f;
	wire rptr_rst_en  = (st == R_CTX_REST_RSP) && rsp_is_tag3_r;
	wire rptr_rst_enb = (st_b == R_CTX_REST_RSP) && rsp_is_tag3_r;
	wire rptr_save_en = (st == R_CTX_SAVE_RSP) && rsp_is_tag2_r;
	wire imm_rest_en  = (st == R_IDLE) && preempt_active && ctx_base_zero;
	wire imm_rest_enb = (st_b == R_IDLE) && preempt_active && ctx_base_zero;
	wire rptr_adv_q0_lo = (st == R_ADV)  && (aqid_f[22] == 2'd0);
	wire rptr_adv_q0_hi = (st_b == R_ADV) && (aqid_f[23] == 2'd0);
	wire rptr_adv_q1_lo = (st == R_ADV)  && (aqid_f[22] == 2'd1);
	wire rptr_adv_q1_hi = (st_b == R_ADV) && (aqid_f[23] == 2'd1);
	wire rptr_adv_q2_lo = (st == R_ADV)  && (aqid_f[22] == 2'd2);
	wire rptr_adv_q2_hi = (st_b == R_ADV) && (aqid_f[23] == 2'd2);
	wire rptr_we_q0_lo = rptr_adv_q0_lo || ((rptr_rst_en  || (imm_rest_en  && q0_empty_r)) && (interrupted_qid == 2'd0));
	wire rptr_we_q0_hi = rptr_adv_q0_hi || ((rptr_rst_enb || (imm_rest_enb && q0_empty_r)) && (interrupted_qid == 2'd0));
	wire rptr_we_q1_lo = rptr_adv_q1_lo || ((rptr_rst_en  || (imm_rest_en  && q0_empty_r)) && (interrupted_qid == 2'd1));
	wire rptr_we_q1_hi = rptr_adv_q1_hi || ((rptr_rst_enb || (imm_rest_enb && q0_empty_r)) && (interrupted_qid == 2'd1));
	wire rptr_we_q2_lo = rptr_adv_q2_lo || ((rptr_rst_en  || (imm_rest_en  && q0_empty_r)) && (interrupted_qid == 2'd2));
	wire rptr_we_q2_hi = rptr_adv_q2_hi || ((rptr_rst_enb || (imm_rest_enb && q0_empty_r)) && (interrupted_qid == 2'd2));
	wire rptr_mmio_rst_q0_lo = (hcr_we_cfg_open_r[0] && (widx_a == I_BASE0_LO || widx_a == I_BASE0)) ||
		(hcr_we_cfg_open_r[2] && (widx_a == I_BASE0_HI)) ||
		(hcr_we_cfg_open_r[3] && (widx_b == I_SIZE0 && wmask_c[0]));
	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n) begin
			rptr[0] <= 22'd0;
			rptr[1] <= 22'd0;
			rptr[2] <= 22'd0;
		end else begin
			if (rptr_mmio_rst_q0_lo) begin
				rptr[0] <= 22'd0;
			end else begin
				if (rptr_we_q0_lo) begin
					rptr[0][5:0]   <= st_radv_f[0]  ? p_end_r[5:0]   : saved_rptr[5:0];
					rptr[0][10:6]  <= st_radv_f[1]  ? p_end_r[10:6]  : saved_rptr[10:6];
				end
				if (rptr_we_q0_hi) begin
					rptr[0][16:11] <= st_radv_f[2]  ? p_end_r[16:11] : saved_rptr[16:11];
					rptr[0][21:17] <= st_radv_f[3]  ? p_end_r[21:17] : saved_rptr[21:17];
				end
			end
			if (rptr_we_q1_lo) begin
				rptr[1][5:0]   <= st_radv_f[4]  ? p_end_r[5:0]   : saved_rptr[5:0];
				rptr[1][10:6]  <= st_radv_f[5]  ? p_end_r[10:6]  : saved_rptr[10:6];
			end
			if (rptr_we_q1_hi) begin
				rptr[1][16:11] <= st_radv_f[6]  ? p_end_r[16:11] : saved_rptr[16:11];
				rptr[1][21:17] <= st_radv_f[7]  ? p_end_r[21:17] : saved_rptr[21:17];
			end
			if (rptr_we_q2_lo) begin
				rptr[2][5:0]   <= st_radv_f[8]  ? p_end_r[5:0]   : saved_rptr[5:0];
				rptr[2][10:6]  <= st_radv_f[9]  ? p_end_r[10:6]  : saved_rptr[10:6];
			end
			if (rptr_we_q2_hi) begin
				rptr[2][16:11] <= st_radv_f[10] ? p_end_r[16:11] : saved_rptr[16:11];
				rptr[2][21:17] <= st_radv_f[11] ? p_end_r[21:17] : saved_rptr[21:17];
			end
		end
	end

	function [3:0] fn_inc4;
		input [3:0] v;
		input ci;
		begin
			fn_inc4[0] = v[0] ^ ci;
			fn_inc4[1] = v[1] ^ (ci & v[0]);
			fn_inc4[2] = v[2] ^ (ci & v[0] & v[1]);
			fn_inc4[3] = v[3] ^ (ci & (&v[2:0]));
		end
	endfunction

	function [47:0] fn_inc48;
		input [47:0] v;
		reg [47:0] s0_n, s1, s2_n, s3, s4_n, s5;
		begin
			s0_n = ~(v    & {v[46:0],    1'b1});
			s1   = ~(s0_n | {s0_n[45:0], 2'b00});
			s2_n = ~(s1   & {s1[43:0],   4'hF});
			s3   = ~(s2_n | {s2_n[39:0], 8'h00});
			s4_n = ~(s3   & {s3[31:0],   16'hFFFF});
			s5   = ~(s4_n | {s4_n[15:0], 32'h0000_0000});
			fn_inc48 = v ^ {s5[46:0], 1'b1};
		end
	endfunction

	wire [ADDR_W-1:0] pa_4, pa_hdr;
	wire [15:0] k_n;
	wire pa_4_co = 1'b0;
	wire pa_hdr_co, k_co;

	(* max_fanout = 16 *) reg [63:0] base_act_r;
	(* max_fanout = 16 *) reg [21:0] rptr_act_r;
	(* max_fanout = 16 *) reg [23:0] pa_hdr_lo_r;
	(* dont_touch = "true" *)
	reg pa_hdr_c2_r0, pa_hdr_c2_r1;
	(* max_fanout = 16, equivalent_register_removal = "no" *) reg [ADDR_W-25:0] base_hi_r, base_hi_inc_r;
	(* max_fanout = 16 *) reg [ADDR_W-1:0] pa_hdr_r;
	reg [1:0] pa_hdr_age;

	/* Zero-extended to 48 (ADDR_W <= 48). */
	wire [47:0] pa_w_pad = {{(50 - ADDR_W){1'b0}}, pa[ADDR_W-1:2]};
	wire [47:0] base_hi_pad = {{(72 - ADDR_W){1'b0}}, base_act_r[ADDR_W-1:24]};
	wire [47:0] pa_w_inc = fn_inc48(pa_w_pad);
	assign pa_4 = {pa_w_inc[ADDR_W-3:0], pa[1:0]};

	/* pa_hdr: base_act_r + {rptr_act_r, 2'b00} via 22-bit prefix add + parallel upper increment (registered). */
	wire [22:0] ph_add_res = fn_add22_co(base_act_r[23:2], rptr_act_r);
	wire [7:0] ph_s0   = ph_add_res[7:0];
	wire [7:0] ph_s1_0 = ph_add_res[15:8];
	wire [7:0] ph_s1_1 = ph_add_res[15:8];
	wire [5:0] ph_s2_0 = ph_add_res[21:16];
	wire [5:0] ph_s2_1 = ph_add_res[21:16];
	wire ph_c0   = 1'b0;
	wire ph_c1   = 1'b0;
	wire ph_c2   = ph_add_res[22];
	wire ph_c2_0 = ph_add_res[22];
	wire ph_c2_1 = ph_add_res[22];
	wire [47:0] base_hi_inc = fn_inc48(base_hi_pad);
	wire [ADDR_W-25:0] ph_hi_mux;
	genvar g_ph;
	generate
		for (g_ph = 0; g_ph < (ADDR_W - 24); g_ph = g_ph + 1) begin : g_ph_mux
			assign ph_hi_mux[g_ph] = (g_ph < ((ADDR_W - 24) / 2)) ?
				(pa_hdr_c2_r0 ? base_hi_inc_r[g_ph] : base_hi_r[g_ph]) :
				(pa_hdr_c2_r1 ? base_hi_inc_r[g_ph] : base_hi_r[g_ph]);
		end
	endgenerate
	assign pa_hdr = pa_hdr_r;
	assign pa_hdr_co = ph_c2;
	wire k_eq_n;
	assign k_n = fn_inc16(k);
	assign k_co = 1'b0;

	/*
	 * Background Prefetch Engine
	 */
	wire [LA_W-1:0] next_line;
	wire unused_nl_co = 1'b0;
	wire [47:0] want_line_pad = {{(48 - LA_W){1'b0}}, want_line};
	wire [47:0] next_line_inc = fn_inc48(want_line_pad);
	assign next_line = next_line_inc[LA_W-1:0];
	reg [LA_W-1:0] next_line_r;
	reg [LA_W-1:0] nxt_tag_r;
	reg nxt_valid_r;
	reg next_hit_r;
	reg [2:0] nl_settle_r;
	(* keep = "true" *) reg [2:0] next_idx_rep [0:4];
	wire [2:0] next_idx = next_idx_rep[4];
	wire nxt_hit_comb = nxt_valid_r && (nxt_tag_r == next_line_r);
	wire next_hit = next_hit_r;

	(* max_fanout = 16 *) reg [1:0] pf_st;
	assign pf_idx = pf_line[2:0];

	wire ctx_save_req = (st == R_CTX_SAVE_REQ);
	wire ctx_rest_req = (st == R_CTX_REST_REQ);
	wire ctx_req = ctx_save_req || ctx_rest_req;

	// Prefetch next line while executing Class N packet before boundary hit
	(* max_fanout = 16 *) reg k_eq_n_r;
	reg [15:0] n_m1_r;
	wire [15:0] n_m1_s = fn_dec16(n);
	assign k_eq_n = k_eq_n_r;
	wire [31:0] wptr0_written = (wdata_c & wmask_c) | ({10'd0, wptr[0]} & ~wmask_c);
	wire [31:0] wptr0_pre_wr  = (hcr_wdata & hcr_wmask) | ({10'd0, wptr[0]} & ~hcr_wmask);
	wire [31:0] wptr0_oob_bits = {wptr0_pre_wr[31:22], wptr0_pre_wr[21:0] & ~mask[0]};
	wire [10:0] wptr0_oob_g;
	assign wptr0_oob_g[0]  = !(wptr0_oob_bits[0]  | wptr0_oob_bits[1]  | wptr0_oob_bits[2]);
	assign wptr0_oob_g[1]  = !(wptr0_oob_bits[3]  | wptr0_oob_bits[4]  | wptr0_oob_bits[5]);
	assign wptr0_oob_g[2]  = !(wptr0_oob_bits[6]  | wptr0_oob_bits[7]  | wptr0_oob_bits[8]);
	assign wptr0_oob_g[3]  = !(wptr0_oob_bits[9]  | wptr0_oob_bits[10] | wptr0_oob_bits[11]);
	assign wptr0_oob_g[4]  = !(wptr0_oob_bits[12] | wptr0_oob_bits[13] | wptr0_oob_bits[14]);
	assign wptr0_oob_g[5]  = !(wptr0_oob_bits[15] | wptr0_oob_bits[16] | wptr0_oob_bits[17]);
	assign wptr0_oob_g[6]  = !(wptr0_oob_bits[18] | wptr0_oob_bits[19] | wptr0_oob_bits[20]);
	assign wptr0_oob_g[7]  = !(wptr0_oob_bits[21] | wptr0_oob_bits[22] | wptr0_oob_bits[23]);
	assign wptr0_oob_g[8]  = !(wptr0_oob_bits[24] | wptr0_oob_bits[25] | wptr0_oob_bits[26]);
	assign wptr0_oob_g[9]  = !(wptr0_oob_bits[27] | wptr0_oob_bits[28] | wptr0_oob_bits[29]);
	assign wptr0_oob_g[10] = !(wptr0_oob_bits[30] | wptr0_oob_bits[31]);
	wire wptr0_oob_h0 = !(wptr0_oob_g[0] & wptr0_oob_g[1] & wptr0_oob_g[2]);
	wire wptr0_oob_h1 = !(wptr0_oob_g[3] & wptr0_oob_g[4] & wptr0_oob_g[5]);
	wire wptr0_oob_h2 = !(wptr0_oob_g[6] & wptr0_oob_g[7] & wptr0_oob_g[8]);
	wire wptr0_oob_h3 = !(wptr0_oob_g[9] & wptr0_oob_g[10]);
	wire wptr0_oob_any_pre = !(!(wptr0_oob_h0 | wptr0_oob_h1) & !(wptr0_oob_h2 | wptr0_oob_h3));
	reg wptr0_oob_any_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) wptr0_oob_any_r <= 1'b0;
		else        wptr0_oob_any_r <= wptr0_oob_any_pre;
	end
	wire wptr0_oob = doorbell_w[0] && wptr0_oob_any_r;
	wire base0_hi_bad = (ADDR_W < 64) ? (|(base[0] >> ADDR_W)) : 1'b0;
	wire run_cfg_bad = (run && !run_prev_r) && (size0_bad_r || (|base[0][5:0]) || base0_hi_bad);
	wire cfg_fault_now = (wptr0_oob || run_cfg_bad) && (st != R_FAULT);

	wire pf_trigger = !cfg_fault_now && (st == R_N) && !k_eq_n && !next_hit_r && !nl_settle_r[0] && (pf_st == PF_IDLE) && !ctx_req && go;
	reg pf_trigger_r0;
	(* keep = "true" *) reg [9:0] pf_trigger_rep;
	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n) begin
			pf_trigger_r0  <= 1'b0;
			pf_trigger_rep <= 10'd0;
		end else begin
			pf_trigger_r0  <= pf_trigger;
			pf_trigger_rep <= {10{pf_trigger}};
		end
	end
	wire pf_start = pf_trigger_r0;
	wire pa_we_hdr = (st == R_IDLE);
	wire pa_we_adv = (st == R_N) && hit_n_r && n_ready && !k_eq_n;
	wire save_rptr_raw = preempt_pending && (active_qid != 2'd0) && ((st == R_IDLE) || (st == R_ADV));
	wire bvc_db = doorbell[aqid_f[24]];
	wire hw_sel_act = (aqid_f[24] == 2'd0) ? hw_sel[0] : (aqid_f[24] == 2'd1) ? hw_sel[1] : hw_sel[2];
	wire bvc_arb_idle = (st == R_IDLE) && !preempt_pending && !preempt_active && go_sel;
	wire bvc_pre_rsp = (save_rptr_raw && ctx_base_zero) || imm_rest_en || (q0_empty_r && imm_rest_en) || rptr_save_en || rptr_rst_en;
	wire bvc_arb_db = bvc_db || (bvc_arb_idle && !hw_sel_act);
	wire bv_clr_fsm = bvc_arb_db || bvc_pre_rsp;
	wire [7:0] bv_d_next = bv_clr_fsm ? 8'd0 : (buf_valid | bv_pf_hit | bv_dm_hit);
	wire hn_hdr_en = (st == R_HDR) && (hdr_wait == 2'b01);
	wire hn_set_other = (pa_we_adv && (&want_word) && next_hit_r) || dm_wr_lo;
	wire hn_clr_other = (pa_we_adv && (&want_word) && !next_hit_r) || bvc_db;
	wire hit_n_next = hn_hdr_en ? cur_hit_comb : (hn_set_other ? 1'b1 : (hn_clr_other ? 1'b0 : hit_n_r));
	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n)
			hit_n_r <= 1'b0;
		else
			hit_n_r <= hit_n_next;
	end
	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n) begin
			buf_valid  <= 8'd0;
			next_hit_r <= 1'b0;
		end else begin
			buf_valid  <= bv_d_next;
			next_hit_r <= bv_clr_fsm ? 1'b0 : nxt_hit_comb;
		end
	end
	reg empty_r;
	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n)
			empty_r <= 1'b1;
		else if (doorbell[0] || doorbell[1] || doorbell[2])
			empty_r <= 1'b0;
		else
			empty_r <= q_empty[0] && q_empty[1] && q_empty[2];
	end

	(* keep = "true", equivalent_register_removal = "no" *) reg [6:0] f_pulse_rep;
	reg [3:0] f_kind;
	reg [31:0] f_addr;
	reg [31:0] f_addr_hi;
	reg ret_pulse;


	assign fault = f_pulse_rep[0];
	assign fault_rep = f_pulse_rep;
	assign fault_kind = f_kind;
	assign fault_addr = f_addr;
	assign fault_addr_hi = f_addr_hi;
	assign fault_tag = tag;
	assign retire = ret_pulse;
	assign empty = empty_r;
	assign busy = (st != R_IDLE && st != R_FAULT) || (pf_st != PF_IDLE) ||
		preempt_pending || preempt_active;
	assign queue_id = active_qid;
	assign preempt_ev = preempt_pulse;

	assign n_valid = (st == R_N) && hit_n;
	assign n_data = want_data;
	assign n_last = k_eq_n_r;

	wire [63:0] pa_4_ext = {{(64-ADDR_W){1'b0}}, pa_4};
	wire [63:0] ctx_base_ext = {32'd0, ctx_base};
	wire [63:0] want_addr_ext = {{(64-ADDR_W){1'b0}}, want_addr};
	assign v_valid = (st == R_V);
	assign v_addr = pa_4_ext[31:0];
	assign v_addr_hi = pa_4_ext[63:32];
	assign v_dwords = n;
	assign v_tag = tag;
	assign v_hdr = v_hdr_r;

	// AMB port multiplexing
	wire demand_req = (st == R_REQ);
	wire [LA_W-1:0] ctx_line = ctx_base_ext[ADDR_W-1:LINE_SHIFT];
	wire [LINE_BYTES*8-1:0] ctx_save_wdata =
		{{(LINE_BYTES*8 > 80 ? LINE_BYTES*8 - 80 : 1){1'b0}}, 10'd0, saved_rptr, 14'd0, interrupted_qid, 32'h43545853};

	(* keep = "true" *) reg [3:0] st_rreq_f, st_rcrr_f;
	(* keep = "true" *) reg [9:0] st_rcsr_f;
	(* keep = "true" *) reg [3:0] ctx_req_f;
	wire ring_req_valid_c = ctx_req || demand_req || (pf_st == PF_REQ);
	wire ring_req_ready;
	wire [LA_W-1:0] ring_req_line_c;
	assign ring_req_line_c[6:0]       = ctx_req_f[0] ? ctx_line[6:0]       : (st_rreq_f[0] ? want_line[6:0]       : pf_line[6:0]);
	assign ring_req_line_c[13:7]      = ctx_req_f[1] ? ctx_line[13:7]      : (st_rreq_f[1] ? want_line[13:7]      : pf_line[13:7]);
	assign ring_req_line_c[20:14]     = ctx_req_f[2] ? ctx_line[20:14]     : (st_rreq_f[2] ? want_line[20:14]     : pf_line[20:14]);
	assign ring_req_line_c[LA_W-1:21] = ctx_req_f[3] ? ctx_line[LA_W-1:21] : (st_rreq_f[3] ? want_line[LA_W-1:21] : pf_line[LA_W-1:21]);
	wire [LINE_BYTES-1:0] ring_req_be_c = {
		{(LINE_BYTES-24){st_rcsr_f[3]}},
		{8{st_rcsr_f[2]}},
		{8{st_rcsr_f[1]}},
		{8{st_rcsr_f[0]}}
	};
	wire [LINE_BYTES*8-1:0] ring_req_wdata_c;
	assign ring_req_wdata_c[15:0]    = st_rcsr_f[4] ? ctx_save_wdata[15:0]    : 16'd0;
	assign ring_req_wdata_c[31:16]   = st_rcsr_f[8] ? ctx_save_wdata[31:16]   : 16'd0;
	assign ring_req_wdata_c[47:32]   = st_rcsr_f[5] ? ctx_save_wdata[47:32]   : 16'd0;
	assign ring_req_wdata_c[63:48]   = st_rcsr_f[7] ? ctx_save_wdata[63:48]   : 16'd0;
	assign ring_req_wdata_c[79:64]   = st_rcsr_f[6] ? ctx_save_wdata[79:64]   : 16'd0;
	assign ring_req_wdata_c[95:80]   = st_rcsr_f[9] ? ctx_save_wdata[95:80]   : 16'd0;
	assign ring_req_wdata_c[LINE_BYTES*8-1:96] = {(LINE_BYTES*8-96){1'b0}};
	wire [7:0] ring_req_tag_c = st_rcsr_f[7] ? 8'd2 : (st_rcrr_f[0] ? 8'd3 : (demand_req ? 8'd0 : 8'd1));
	am_skid #(.WIDTH(1 + LA_W + LINE_BYTES + LINE_BYTES*8 + 8)) u_req_skid (
		.clk(clk), .rst_n(core_rst_n),
		.in_valid(ring_req_valid_c), .in_ready(ring_req_ready),
		.in_data({ctx_save_req, ring_req_line_c, ring_req_be_c, ring_req_wdata_c, ring_req_tag_c}),
		.out_valid(req_valid), .out_ready(req_ready),
		.out_data({req_write, req_line, req_be, req_wdata, req_tag})
	);

	/* Registers surviving CTRL.RESET */

	reg [21:0] dec_mask_w;
	reg [22:0] dec_nwords_w;
	integer mi_d;
	always @(*) begin
		for (mi_d = 0; mi_d < 22; mi_d = mi_d + 1)
			dec_mask_w[mi_d] = {27'd0, dec_sz_r} > mi_d + 2;
		for (mi_d = 0; mi_d < 23; mi_d = mi_d + 1)
			dec_nwords_w[mi_d] = {27'd0, dec_sz_r} == mi_d + 2;
	end

	integer bi, bj;	/* one loop variable per always block */
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (bi = 0; bi < 3; bi = bi + 1) begin
				base[bi] <= 64'd0;
				size[bi] <= 5'd12;
				size_m_lo[bi] <= 5'd12;
				size_m_hi[bi] <= 5'd12;
				size_n_lo[bi] <= 5'd12;
				size_n_hi[bi] <= 5'd12;
			end
			mask0_r <= 22'h0003FF;
			mask1_r <= 22'h0003FF;
			mask2_r <= 22'h0003FF;
			nwords0_r <= 23'h000400;
			nwords1_r <= 23'h000400;
			nwords2_r <= 23'h000400;
			dma_base <= 32'd0;
			dma_size <= 5'd12;
			size0_enc_r <= 32'h0000_1000;
			dma_dst_base_r <= 32'd0;
			dma_src_row_stride_r <= 32'd512;
			dma_dst_row_stride_r <= 32'd512;
			dma_src_slice_stride_r <= 32'd65536;
			dma_dst_slice_stride_r <= 32'd65536;
			dma_copy_w_r <= 16'd512;
			dma_copy_h_r <= 16'd128;
			dma_copy_d_r <= 16'd64;
			ctx_base <= 32'd0;
			ctx_base_z_r <= 1'b1;
			prio_mode <= 4'd0;
			pm_strict_r <= 1'b0;
			pm_rr_r     <= 1'b0;
			preempt_auto <= 1'b0;
			size0_bad_r <= 1'b0;
			run_prev_r <= 1'b0;
		end else begin
			run_prev_r <= run;
			pm_strict_r <= (prio_mode == 4'd1);
			pm_rr_r     <= (prio_mode == 4'd2);
			if (hcr_we_cfg_open_r[0]) begin
				if (widx_a == I_BASE0_LO || widx_a == I_BASE0)
					base[0][15:0] <= (base[0][15:0] & ~wmask_a[15:0]) | (wdata_a[15:0] & wmask_a[15:0]);
			end
			if (hcr_we_cfg_open_r[1]) begin
				if (widx_a == I_BASE0_LO || widx_a == I_BASE0)
					base[0][31:16] <= ((base[0][31:16] & ~wmask_a[31:16]) | (wdata_a[31:16] & wmask_a[31:16]));
			end
			if (hcr_we_cfg_open_r[2]) begin
				if (widx_a == I_BASE0_HI)
					base[0][47:32] <= (base[0][47:32] & ~wmask_a[15:0]) | (wdata_a[15:0] & wmask_a[15:0]);
			end
			if (hcr_we_cfg_open_r[3]) begin
				if (widx_a == I_BASE0_HI)
					base[0][63:48] <= (base[0][63:48] & ~wmask_a[31:16]) | (wdata_a[31:16] & wmask_a[31:16]);
				if (widx_b == I_SIZE0 && wmask_c[0])
					size0_bad_r <= !dec_sz_nz_r;
				if (widx_b == I_SIZE0 && wmask_c[0] && dec_sz_nz_r) begin
					size0_enc_r  <= encode_ring_size(dec_sz_r);
					size[0]      <= dec_sz_r;
					size_m_lo[0] <= dec_sz_r;
					size_m_hi[0] <= dec_sz_r;
					size_n_lo[0] <= dec_sz_r;
					size_n_hi[0] <= dec_sz_r;
					mask0_r      <= dec_mask_w;
					nwords0_r    <= dec_nwords_w;
				end
			end
		end
	end

	wire idle_save_c  = preempt_pending && aqid_nz_b[0] && !ctx_base_zero;
	wire idle_rest_c  = !idle_save_c && preempt_act_b[0] && q0_empty_b[1] && !ctx_base_zero;
	wire idle_inst_sw = (preempt_pending && aqid_nz_b[0] && ctx_base_zero) ||
		(preempt_act_b[0] && q0_empty_b[1] && ctx_base_zero);
	wire idle_hdr_c   = go_sel && !cfg_fault_now && !idle_save_c && !idle_rest_c && !idle_inst_sw && hw_sel[active_qid] && (pa_hdr_age == 2'd3);
	wire [3:0] st_d_idle = idle_save_c ? R_CTX_SAVE_REQ :
		(idle_rest_c ? R_CTX_REST_REQ : (idle_hdr_c ? R_HDR : R_IDLE));
	wire [3:0] st_d_hdr  = (hdr_wait == 2'b00) ? ((!hit_n_r || stale) ? R_REQ : R_DEC) : R_HDR;
	wire [3:0] st_d_dec2 = (h_bad_words_r || h_bad_avail_r || h_novf_r) ? R_FAULT :
		((h_class_r == 2'd2) ? R_V : ((h_class_r == 2'd3) ? R_ADV : R_N));
	wire [3:0] st_d_n    = !hit_n ? R_REQ : ((n_ready && k_eq_n) ? R_ADV : R_N);
	wire [3:0] st_d_v    = v_done ? R_ADV : R_V;
	wire [3:0] st_d_adv  = (preempt_pending && aqid_nz_b[1] && !ctx_base_zero) ? R_CTX_SAVE_REQ : R_IDLE;
	wire [3:0] st_d_req  = ring_req_ready ? R_RSP : R_REQ;
	wire [3:0] st_d_rsp  = rsp_is_tag0_r ? (rsp_error_r ? R_FAULT : (ret_n ? R_N : R_HDR)) : R_RSP;
	wire [3:0] st_d_csr  = rsp_is_tag2_r ? R_IDLE : R_CTX_SAVE_RSP;
	wire [3:0] st_d_crr  = rsp_is_tag3_r ? R_IDLE : R_CTX_REST_RSP;
	reg [3:0] st_fin_c;
	always @(*) begin
		case (st)
		R_IDLE:         st_fin_c = st_d_idle;
		R_HDR:          st_fin_c = st_d_hdr;
		R_N:            st_fin_c = st_d_n;
		R_V:            st_fin_c = st_d_v;
		R_ADV:          st_fin_c = st_d_adv;
		R_REQ:          st_fin_c = st_d_req;
		R_RSP:          st_fin_c = st_d_rsp;
		R_FAULT:        st_fin_c = R_FAULT;
		R_CTX_SAVE_REQ: st_fin_c = st_d_csr;
		R_CTX_SAVE_RSP: st_fin_c = st_d_csr;
		R_CTX_REST_REQ: st_fin_c = ring_req_ready ? R_CTX_REST_RSP : R_CTX_REST_REQ;
		R_CTX_REST_RSP: st_fin_c = st_d_crr;
		R_DEC:          st_fin_c = R_DEC2;
		R_DEC2:         st_fin_c = st_d_dec2;
		default:        st_fin_c = st;
		endcase
	end
	/* Fix R_CTX_SAVE_REQ transition separately since st_d_csr is for RSP */
	wire [3:0] st_d_idle_b = idle_save_c ? R_CTX_SAVE_REQ :
		(idle_rest_c ? R_CTX_REST_REQ : (idle_hdr_c ? R_HDR : R_IDLE));
	wire [3:0] st_d_adv_b  = (preempt_pending && aqid_nz_b[1] && !ctx_base_zero) ? R_CTX_SAVE_REQ : R_IDLE;
	reg [3:0] st_fin_b_c;
	always @(*) begin
		case (st_b)
		R_IDLE:         st_fin_b_c = st_d_idle_b;
		R_HDR:          st_fin_b_c = st_d_hdr;
		R_N:            st_fin_b_c = st_d_n;
		R_V:            st_fin_b_c = st_d_v;
		R_ADV:          st_fin_b_c = st_d_adv_b;
		R_REQ:          st_fin_b_c = st_d_req;
		R_RSP:          st_fin_b_c = st_d_rsp;
		R_FAULT:        st_fin_b_c = R_FAULT;
		R_CTX_SAVE_REQ: st_fin_b_c = st_d_csr;
		R_CTX_SAVE_RSP: st_fin_b_c = st_d_csr;
		R_CTX_REST_REQ: st_fin_b_c = ring_req_ready ? R_CTX_REST_RSP : R_CTX_REST_REQ;
		R_CTX_REST_RSP: st_fin_b_c = st_d_crr;
		R_DEC:          st_fin_b_c = R_DEC2;
		R_DEC2:         st_fin_b_c = st_d_dec2;
		default:        st_fin_b_c = st_b;
		endcase
	end
	wire [3:0] st_next_b     = cfg_fault_now ? R_FAULT : ((st_b == R_CTX_SAVE_REQ) ? (ring_req_ready ? R_CTX_SAVE_RSP : R_CTX_SAVE_REQ) : st_fin_b_c);
	wire [3:0] st_next_final = cfg_fault_now ? R_FAULT : ((st == R_CTX_SAVE_REQ) ? (ring_req_ready ? R_CTX_SAVE_RSP : R_CTX_SAVE_REQ) : st_fin_c);
	wire nx_is_idle_w = !cfg_fault_now && (
		(st == R_IDLE && !idle_save_c && !idle_rest_c && !idle_hdr_c) ||
		(st == R_ADV && !(preempt_pending && aqid_nz_b[1] && !ctx_base_zero)) ||
		(st == R_CTX_SAVE_RSP && rsp_is_tag2_r) ||
		(st == R_CTX_REST_RSP && rsp_is_tag3_r));
	wire nx_is_idle_b = !cfg_fault_now && (
		(st_b == R_IDLE && !idle_save_c && !idle_rest_c && !idle_hdr_c) ||
		(st_b == R_ADV && !(preempt_pending && aqid_nz_b[1] && !ctx_base_zero)) ||
		(st_b == R_CTX_SAVE_RSP && rsp_is_tag2_r) ||
		(st_b == R_CTX_REST_RSP && rsp_is_tag3_r));
	wire nx_is_n_w = !cfg_fault_now && (
		(st == R_N && hit_n && !(n_ready && k_eq_n)) ||
		(st == R_DEC2 && !(h_bad_words_r || h_bad_avail_r || h_novf_r) && (h_class_r != 2'd2) && (h_class_r != 2'd3)) ||
		(st == R_RSP && rsp_is_tag0_r && !rsp_error_r && ret_n));
	wire nx_is_adv_b = !cfg_fault_now && (
		(st_b == R_DEC2 && !(h_bad_words_r || h_bad_avail_r || h_novf_r) && (h_class_r == 2'd3)) ||
		(st_b == R_N && hit_n && n_ready && k_eq_n) ||
		(st_b == R_V && v_done));
	wire nx_is_dec2_w    = !cfg_fault_now && (st == R_DEC);
	wire nx_is_csr_rsp_w = !cfg_fault_now && ((st == R_CTX_SAVE_REQ && ring_req_ready) || (st == R_CTX_SAVE_RSP && !rsp_is_tag2_r));
	wire nx_is_crr_rsp_w = !cfg_fault_now && ((st == R_CTX_REST_REQ && ring_req_ready) || (st == R_CTX_REST_RSP && !rsp_is_tag3_r));
	wire [3:0] st_nx_asic = st_next_final;
	wire unused_st_nx_asic = &{1'b0, st_nx_asic};
	wire nx_is_hdr_w = !cfg_fault_now && (
		(st == R_IDLE && idle_hdr_c) ||
		(st == R_HDR && (hdr_wait != 2'b00)) ||
		(st == R_RSP && rsp_is_tag0_r && !rsp_error_r && !ret_n));
	wire nx_is_adv_w = !cfg_fault_now && (
		(st == R_DEC2 && !(h_bad_words_r || h_bad_avail_r || h_novf_r) && (h_class_r == 2'd3)) ||
		(st == R_N && hit_n && n_ready && k_eq_n) ||
		(st == R_V && v_done));
	wire nx_is_req_w = !cfg_fault_now && (
		(st == R_HDR && (hdr_wait == 2'b00) && (!hit_n_r || stale)) ||
		(st == R_N && !hit_n) ||
		(st == R_REQ && !ring_req_ready));
	wire nx_is_rsp_w = !cfg_fault_now && (
		(st == R_REQ && ring_req_ready) ||
		(st == R_RSP && !rsp_is_tag0_r));
	wire nx_is_csr_w = !cfg_fault_now && (
		(st == R_IDLE && idle_save_c) ||
		(st == R_ADV && preempt_pending && aqid_nz_b[1] && !ctx_base_zero) ||
		(st == R_CTX_SAVE_REQ && !ring_req_ready));
	wire nx_is_crr_w = !cfg_fault_now && (
		(st == R_IDLE && idle_rest_c) ||
		(st == R_CTX_REST_REQ && !ring_req_ready));
	wire nx_is_dec_w = !cfg_fault_now &&
		(st == R_HDR && (hdr_wait == 2'b00) && hit_n_r && !stale);

	(* keep = "true" *) reg [7:0] st_rhdr_f;
	(* keep = "true" *) reg [4:0] st_rdec_f;
	(* keep = "true" *) reg [9:0] st_rdec2_f;
	(* keep = "true" *) reg [7:0] st_cur_idle_f;
	(* keep = "true" *) reg [1:0] st_idle_aq_f;
	(* keep = "true" *) reg [3:0] st_idle_sr_f;
	(* keep = "true" *) reg [3:0] st_adv_aq_f, st_csr_aq_f, st_crr_aq_f, st_adv_sr_f;
	(* keep = "true" *) reg [12:0] st_is_idle_pa, st_rn_b, hit_n_pa_f, k_eq_n_pa_f;
	(* keep = "true" *) reg [9:0] pf_idle_f;
	(* keep = "true" *) reg [11:0] pa_hdr_age0_f, pa_hdr_age2_f;
	(* keep = "true" *) reg [4:0] pa_hdr_age1_f;

	wire [13:0] pa_adv_c;
	wire [31:0] w4_oh_we;
	wire [7:0]  m4_oh_we;
	wire [1:0]  t4_oh_we;
	wire [12:0] pa_low_we;
	wire [3:0]  pa_full_we;
	wire [5:0]  pa_nxt_low_d [0:12];
	wire [3:0]  w4_oh_d [0:7];
	wire [3:0]  m4_oh_d [0:3];
	wire [3:0]  t4_oh_d [0:1];
	genvar g_pa;
	generate
		for (g_pa = 0; g_pa < 13; g_pa = g_pa + 1) begin : g_pa_dom
			assign pa_adv_c[g_pa]     = st_rn_b[g_pa] && hit_n_pa_f[g_pa] && n_ready && !k_eq_n_pa_f[g_pa];
			wire [5:0] pa4_d          = fn_inc6_pa(pa_low_rep[g_pa & 1]);
			wire [5:0] pnxt_d         = st_is_idle_pa[g_pa] ? pa_hdr_low_rep[g_pa] : pa4_d;
			assign pa_nxt_low_d[g_pa] = pnxt_d;
			assign pa_low_we[g_pa]    = st_is_idle_pa[g_pa] || pa_adv_c[g_pa];
		end
		assign pa_adv_c[13] = st_rn_b[12] && hit_n_pa_f[12] && n_ready && !k_eq_n_pa_f[12];
		for (g_pa = 0; g_pa < 8; g_pa = g_pa + 1) begin : g_pa_w4
			assign w4_oh_d[g_pa]        = fn_dec2to4(pa_nxt_low_d[g_pa][1:0]);
			assign w4_oh_we[g_pa*4 + 0] = pa_low_we[g_pa];
			assign w4_oh_we[g_pa*4 + 1] = pa_low_we[g_pa];
			assign w4_oh_we[g_pa*4 + 2] = pa_low_we[g_pa];
			assign w4_oh_we[g_pa*4 + 3] = pa_low_we[g_pa];
		end
		for (g_pa = 0; g_pa < 4; g_pa = g_pa + 1) begin : g_pa_m4
			assign m4_oh_d[g_pa]        = fn_dec2to4(pa_nxt_low_d[8 + g_pa][3:2]);
			assign m4_oh_we[g_pa*2 + 0] = pa_low_we[8 + g_pa];
			assign m4_oh_we[g_pa*2 + 1] = pa_low_we[8 + g_pa];
		end
		for (g_pa = 0; g_pa < 2; g_pa = g_pa + 1) begin : g_pa_t4
			assign t4_oh_d[g_pa]  = fn_dec2to4(pa_nxt_low_d[10 + g_pa][5:4]);
			assign t4_oh_we[g_pa] = pa_low_we[10 + g_pa];
		end
		for (g_pa = 0; g_pa < 4; g_pa = g_pa + 1) begin : g_pa_full_we_g
			assign pa_full_we[g_pa] = st_cur_idle_f[4 + g_pa] || pa_adv_c[g_pa];
		end
	endgenerate

	wire [3:0] aq_ce_c, aq_set0_c, aq_seti_c;
	wire [1:0] aq_d_c [0:3];
	genvar g_aq;
	generate
		for (g_aq = 0; g_aq < 4; g_aq = g_aq + 1) begin : g_aq_grp
			wire aq_adv0 = st_adv_aq_f[g_aq] && preempt_pending && ctx_base_zero && (aqid_f[g_aq] != 2'd0);
			wire aq_idl0 = st_idle_aq_f[g_aq >> 1] && preempt_pending && ctx_base_zero && (aqid_f[g_aq] != 2'd0);
			wire aq_sav0 = st_csr_aq_f[g_aq] && rsp_is_tag2_r;
			assign aq_set0_c[g_aq] = aq_adv0 || aq_idl0 || aq_sav0;
			wire aq_rsti = (st_idle_aq_f[g_aq >> 1] && preempt_active && q0_empty_r && ctx_base_zero && !(preempt_pending && (aqid_f[g_aq] != 2'd0))) ||
			               (st_crr_aq_f[g_aq] && rsp_is_tag3_r);
			assign aq_seti_c[g_aq] = aq_rsti;
			wire aq_gon  = st_idle_aq_f[g_aq >> 1] && go_sel && !(preempt_pending && (aqid_f[g_aq] != 2'd0)) && !(preempt_active && q0_empty_r) &&
			               !hw_sel[aqid_f[g_aq]] && (|hw_sel);
			assign aq_ce_c[g_aq] = aq_set0_c[g_aq] || aq_seti_c[g_aq] || aq_gon;
			assign aq_d_c[g_aq]  = ({2{~aq_set0_c[g_aq]}}) & (aq_seti_c[g_aq] ? interrupted_qid : next_qid);
		end
	endgenerate

	wire [3:0] dm_rsp_set_c = st_rreq_b & {4{ring_req_ready}};
	wire [3:0] dm_rsp_clr_c = st_rrsp_b & rsp_tag0_rep;
	wire [3:0] pf_rsp_set_c = pf_req_b  & {4{ring_req_ready && !demand_req && !ctx_req}};
	wire [3:0] pf_rsp_clr_c = pf_rsp_b  & rsp_tag1_rep;
	wire pf_nx_idle_w = (pf_st == PF_IDLE) ? !pf_start : ((pf_st == PF_RSP) ? rsp_is_tag1_r : 1'b0);
	wire pf_nx_req_w  = (pf_st == PF_IDLE) ? pf_start  : ((pf_st == PF_REQ) ? !(ring_req_ready && !demand_req && !ctx_req) : 1'b0);
	wire pf_nx_rsp_w  = (pf_st == PF_REQ)  ? (ring_req_ready && !demand_req && !ctx_req) : ((pf_st == PF_RSP) ? !rsp_is_tag1_r : 1'b0);

	wire [3:0] pf_nx_rsp_g, nx_rsp_g;
	genvar g_rxg;
	generate
		for (g_rxg = 0; g_rxg < 4; g_rxg = g_rxg + 1) begin : g_rxg_blk
			assign nx_rsp_g[g_rxg]    = !cfg_fault_now && ((st_rreq_b[g_rxg] && ring_req_ready) || (st_rrsp_b[g_rxg] && !rsp_is_tag0_r));
			assign pf_nx_rsp_g[g_rxg] = (pf_req_b[g_rxg] && ring_req_ready && !demand_req && !ctx_req) || (pf_rsp_b[g_rxg] && !rsp_is_tag1_r);
		end
	endgenerate

	always @(posedge clk or negedge core_rst_n) begin
		if (!core_rst_n) begin
			for (bj = 0; bj < 3; bj = bj + 1) begin
				wptr[bj] <= 22'd0;
				queue_sema_id[bj] <= 3'd0;
			end
			queue_sema_wait <= 3'd0;
			for (bj = 0; bj < 8; bj = bj + 1)
				sema[bj] <= 8'd0;

			dma_wptr   <= 18'd0;
			dma_rptr   <= 18'd0;
			dma_sem    <= 32'd0;
			dma_active   <= 1'b0;
			dma_active_b <= 1'b0;
			dma_req_v    <= 1'b0;

			active_qid      <= 2'd0;
			aqid_av_r0a     <= 2'd0;
			aqid_av_r0b     <= 2'd0;
			aqid_av_r1a     <= 2'd0;
			aqid_av_r1b     <= 2'd0;
			aqid_av_r2      <= 2'd0;
			aqid_av_r3      <= 2'd0;
			interrupted_qid <= 2'd0;
			saved_rptr      <= 22'd0;
			preempt_pending <= 1'b0;
			preempt_active  <= 1'b0;
			preempt_saved   <= 1'b0;
			preempt_pulse   <= 1'b0;
			last_non_q0     <= 2'd1;

			st        <= R_IDLE;
			st_b      <= R_IDLE;
			preempt_pend_sr_r <= 4'd0;
			st_is_rsp_r <= 1'b0;
			pf_st_is_rsp_r <= 1'b0;
			ret_n     <= 1'b0;
			pa        <= {ADDR_W{1'b0}};
			base_act_r    <= 64'd0;
			rptr_act_r    <= 22'd0;
			pa_hdr_lo_r   <= 24'd0;
			pa_hdr_c2_r0  <= 1'b0;
			pa_hdr_c2_r1  <= 1'b0;
			base_hi_r     <= {(ADDR_W-24){1'b0}};
			base_hi_inc_r <= {(ADDR_W-24){1'b0}};
			pa_hdr_r      <= {ADDR_W{1'b0}};
			pa_hdr_age    <= 2'd0;
			cur       <= 22'd0;
			n         <= 16'd0;
			k         <= 16'd0;
			tag       <= 8'd0;
			hdr_data  <= 32'd0;
			step_pend <= 1'b0;
			stale     <= 1'b0;
			h_bad_r   <= 1'b0;
			h_bad_words_r <= 1'b0;
			h_bad_avail_r <= 1'b0;
			h_novf_r  <= 1'b0;
			h_class_r <= 2'd0;
			v_hdr_r <= 32'd0;
			p_end_r     <= 22'd0;
			cur_p1_hi_r <= 6'd0;
			for (bj = 0; bj < 32; bj = bj + 1)
				w4_oh_r[bj] <= 4'h1;
			for (bj = 0; bj < 8; bj = bj + 1)
				m4_oh_r[bj] <= 4'h1;
			for (bj = 0; bj < 16; bj = bj + 1)
				pa_hdr_low_rep[bj] <= 6'd0;
			for (bj = 0; bj < 2; bj = bj + 1) begin
				t4_oh_r[bj]    <= 4'h1;
				pa_low_rep[bj] <= 6'd0;
			end
			for (bj = 0; bj < 4; bj = bj + 1)
				pa_widx_mid_r[bj] <= 3'd0;
			for (bj = 0; bj < 41; bj = bj + 1)
				pa_widx_rep[bj] <= 3'd0;
			pa_word_gen <= {WS{1'b0}};
			pa_widx_gen <= 3'd0;
			for (bj = 0; bj < 37; bj = bj + 1)
				pf_idx_rep[bj] <= 3'd0;
			for (bj = 0; bj < 5; bj = bj + 1)
				next_idx_rep[bj] <= 3'd0;
			for (bj = 0; bj < 29; bj = bj + 1)
				aqid_f[bj] <= 2'd0;
			preempt_act_rep <= 2'd0;
			aqid_nz_rep     <= 2'd0;
			st_is_rsp_rep    <= 36'd0;
			pf_st_is_rsp_rep <= 36'd0;
			st_is_idle_pa    <= 13'h1FFF;
			st_rn_b          <= 13'd0;
			st_rreq_b        <= 4'd0;
			st_rrsp_b        <= 4'd0;
			pa_hdr_lo_rep_r  <= 6'd0;
			hcr_we_age_r     <= 4'd0;
			pf_req_b         <= 4'd0;
			pf_rsp_b         <= 4'd0;
			pf_idle_b        <= 4'hF;
			pf_idle_f        <= 10'h3FF;
			st_rreq_f        <= 4'd0;
			st_rcrr_f        <= 4'd0;
			st_rcsr_f        <= 10'd0;
			ctx_req_f        <= 4'd0;
			st_radv_f        <= 12'd0;
			st_rhdr_f        <= 8'd0;
			st_rdec_f        <= 5'd0;
			st_rdec2_f       <= 10'd0;
			st_cur_idle_f    <= 8'hFF;
			st_idle_aq_f     <= 2'h3;
			st_adv_aq_f      <= 4'd0;
			st_csr_aq_f      <= 4'd0;
			st_crr_aq_f      <= 4'd0;
			st_idle_sr_f     <= 4'hF;
			st_adv_sr_f      <= 4'd0;
			hit_n_pa_f       <= 13'd0;
			k_eq_n_pa_f      <= 13'd0;
			pa_hdr_age0_f    <= 12'hFFF;
			pa_hdr_age1_f    <= 5'd0;
			pa_hdr_age2_f    <= 12'd0;
			hdr_data_cmp_r   <= 16'd0;
			cur_av_r         <= 22'd0;
			dm_wr_tag_r      <= 4'd0;
			k_eq_n_r    <= 1'b0;
			n_m1_r      <= 16'd0;
			cur_tag_r   <= {LA_W{1'b0}};
			cur_valid_r <= 1'b0;
			hdr_wait    <= 2'b10;
			next_line_r <= {LA_W{1'b0}};
			nxt_tag_r   <= {LA_W{1'b0}};
			nxt_valid_r <= 1'b0;
			nl_settle_r <= 3'b000;
			pf_st     <= PF_IDLE;
			pf_line   <= {LA_W{1'b0}};
			f_pulse_rep   <= 7'd0;
			f_kind    <= 4'd0;
			f_addr    <= 32'd0;
			f_addr_hi <= 32'd0;
			ret_pulse <= 1'b0;
		end else begin
			if ((wptr0_oob || run_cfg_bad) && (st != R_FAULT)) begin
				f_pulse_rep <= 7'h7F;
				f_kind      <= GHCI_FAULT_KIND_KICK_ABSENT;
				f_addr      <= 32'd0;
				f_addr_hi   <= 32'd0;
			end else begin
				f_pulse_rep <= 7'd0;
			end
			ret_pulse     <= 1'b0;
			preempt_pulse <= 1'b0;
			cur_tag_r[6:0]       <= buf_tag[pa_widx_rep[37]][6:0];
			cur_tag_r[13:7]      <= buf_tag[pa_widx_rep[38]][13:7];
			cur_tag_r[20:14]     <= buf_tag[pa_widx_rep[39]][20:14];
			cur_tag_r[LA_W-1:21] <= buf_tag[pa_widx_rep[40]][LA_W-1:21];
			cur_valid_r          <= buf_valid[pa_widx_rep[40]];
			next_line_r          <= next_line;
			next_idx_rep[0]      <= next_line[2:0];
			next_idx_rep[1]      <= next_line[2:0];
			next_idx_rep[2]      <= next_line[2:0];
			next_idx_rep[3]      <= next_line[2:0];
			next_idx_rep[4]      <= next_line[2:0];
			nxt_tag_r[6:0]       <= buf_tag[next_idx_rep[0]][6:0];
			nxt_tag_r[13:7]      <= buf_tag[next_idx_rep[1]][13:7];
			nxt_tag_r[20:14]     <= buf_tag[next_idx_rep[2]][20:14];
			nxt_tag_r[LA_W-1:21] <= buf_tag[next_idx_rep[3]][LA_W-1:21];
			nxt_valid_r          <= buf_valid[next_idx_rep[4]];
			nl_settle_r <= {1'b0, nl_settle_r[2:1]};
			if (st_rhdr_f[0]) hdr_data[7:0]     <= want_data[7:0];
			if (st_rhdr_f[4]) hdr_data[15:8]    <= want_data[15:8];
			if (st_rhdr_f[1]) hdr_data[23:16]   <= want_data[23:16];
			if (st_rhdr_f[5]) hdr_data[31:24]   <= want_data[31:24];
			if (st_rhdr_f[2]) hdr_data_cmp_r[7:0]  <= want_data[7:0];
			if (st_rhdr_f[6]) hdr_data_cmp_r[15:8] <= want_data[15:8];
			if (st_rhdr_f[3]) k[7:0]            <= 8'd0;
			if (st_rhdr_f[7]) k[15:8]           <= 8'd0;
			if (st_rdec_f[0]) n                 <= h_n;
			if (st_rdec_f[1]) tag               <= is_ghci ? 8'd0 : hdr_data[23:16];
			if (st_rdec_f[4]) begin
				cur_p1_hi_r   <= cur_p1_hi_w[5:0];
				h_bad_words_r <= h_bad_words;
				h_bad_avail_r <= h_bad_avail;
				h_novf_r      <= h_novf;
				h_class_r     <= h_class;
				v_hdr_r       <= hdr_data;
			end
			if (st_rdec2_f[0]) begin
				k_eq_n_r      <= (n == 16'd0);
				n_m1_r[7:0]   <= n_m1_s[7:0];
			end
			if (st_rdec2_f[1]) n_m1_r[15:8]  <= n_m1_s[15:8];
			if (st_rdec2_f[2]) p_end_r[5:0]  <= p_end[5:0];
			if (st_rdec2_f[3]) p_end_r[10:6] <= p_end[10:6];
			if (st_rdec2_f[4]) p_end_r[16:11]<= p_end[16:11];
			if (st_rdec2_f[5]) p_end_r[21:17]<= p_end[21:17];
			if (preempt_pend_sr_r[0] && (aqid_f[25] != 2'd0)) begin
				if (st_idle_sr_f[0] || st_adv_sr_f[0]) interrupted_qid  <= aqid_f[25];
				if (st_idle_sr_f[0] || st_adv_sr_f[0]) saved_rptr[5:0]  <= st_idle_sr_f[0] ? rptr[aqid_f[25]][5:0]  : p_end_r[5:0];
			end
			if (preempt_pend_sr_r[1] && (aqid_f[26] != 2'd0)) begin
				if (st_idle_sr_f[1] || st_adv_sr_f[1]) saved_rptr[10:6] <= st_idle_sr_f[1] ? rptr[aqid_f[26]][10:6] : p_end_r[10:6];
			end
			if (preempt_pend_sr_r[2] && (aqid_f[27] != 2'd0)) begin
				if (st_idle_sr_f[2] || st_adv_sr_f[2]) saved_rptr[16:11] <= st_idle_sr_f[2] ? rptr[aqid_f[27]][16:11] : p_end_r[16:11];
			end
			if (preempt_pend_sr_r[3] && (aqid_f[28] != 2'd0)) begin
				if (st_idle_sr_f[3] || st_adv_sr_f[3]) saved_rptr[21:17] <= st_idle_sr_f[3] ? rptr[aqid_f[28]][21:17] : p_end_r[21:17];
			end
			if (st_cur_idle_f[0]) cur[10:0]       <= rptr_act_r[10:0];
			if (st_cur_idle_f[1]) cur[21:11]      <= rptr_act_r[21:11];
			if (st_cur_idle_f[2]) cur_av_r[10:0]  <= rptr_act_r[10:0];
			if (st_cur_idle_f[3]) cur_av_r[21:11] <= rptr_act_r[21:11];
			if (st_rdec2_f[6] || (st_rrsp_b[0] && rsp_err_tag0_r)) begin
				f_addr[7:0]    <= want_addr_ext[7:0];
				f_addr_hi[7:0] <= want_addr_ext[39:32];
			end
			if (st_rdec2_f[7] || (st_rrsp_b[1] && rsp_err_tag0_r)) begin
				f_addr[15:8]    <= want_addr_ext[15:8];
				f_addr_hi[15:8] <= want_addr_ext[47:40];
			end
			if (st_rdec2_f[8] || (st_rrsp_b[2] && rsp_err_tag0_r)) begin
				f_addr[23:16]    <= want_addr_ext[23:16];
				f_addr_hi[23:16] <= want_addr_ext[55:48];
			end
			if (st_rdec2_f[9] || (st_rrsp_b[3] && rsp_err_tag0_r)) begin
				f_addr[31:24]    <= want_addr_ext[31:24];
				f_addr_hi[31:24] <= want_addr_ext[63:56];
			end
			st_is_idle_pa    <= {13{nx_is_idle_w}};
			st_rn_b          <= {13{nx_is_n_w}};
			st_rreq_b        <= {4{nx_is_req_w}};
			st_rreq_f        <= {4{nx_is_req_w}};
			st_rcrr_f        <= {4{nx_is_crr_w}};
			st_rcsr_f        <= {10{nx_is_csr_w}};
			ctx_req_f        <= {4{nx_is_csr_w || nx_is_crr_w}};
			st_radv_f        <= {12{nx_is_adv_w}};
			st_rhdr_f        <= {8{nx_is_hdr_w}};
			st_rdec_f        <= {5{nx_is_dec_w}};
			st_rdec2_f       <= {10{nx_is_dec2_w}};
			st_cur_idle_f    <= {8{nx_is_idle_b}};
			st_idle_aq_f     <= {2{nx_is_idle_b}};
			st_adv_aq_f      <= {4{nx_is_adv_w}};
			st_csr_aq_f      <= {4{nx_is_csr_rsp_w}};
			st_crr_aq_f      <= {4{nx_is_crr_rsp_w}};
			st_idle_sr_f     <= {4{nx_is_idle_b}};
			st_adv_sr_f      <= {4{nx_is_adv_b}};
			hit_n_pa_f       <= {13{hit_n_next}};
			k_eq_n_pa_f      <= {13{st_rdec2_f[0] ? (n == 16'd0) : (pa_we_adv ? ((k[15:8] == n_m1_r[15:8]) && (k[7:0] == n_m1_r[7:0])) : k_eq_n_r)}};
			pf_idle_b        <= {4{pf_nx_idle_w}};
			pf_idle_f        <= {10{pf_nx_idle_w}};
			pf_req_b         <= {4{pf_nx_req_w}};
			dm_wr_tag_r      <= 4'd0;
			hcr_we_age_r     <= {4{hcr_we && (hcr_widx[9:6] == 4'd0) && open}};
			begin : g_nx_rsp_grp
				integer gi;
				for (gi = 0; gi < 4; gi = gi + 1) begin : g_rg
					st_rrsp_b[gi]               <= nx_rsp_g[gi];
					st_is_rsp_rep[gi*9 +: 9]    <= {9{nx_rsp_g[gi]}};
					pf_rsp_b[gi]                <= pf_nx_rsp_g[gi];
					pf_st_is_rsp_rep[gi*9 +: 9] <= {9{pf_nx_rsp_g[gi]}};
				end
			end

			if (pa_hdr_age0_f[0])  base_act_r[7:0]   <= base_act[7:0];
			if (pa_hdr_age0_f[1])  base_act_r[15:8]  <= base_act[15:8];
			if (pa_hdr_age0_f[2])  base_act_r[23:16] <= base_act[23:16];
			if (pa_hdr_age0_f[3])  base_act_r[31:24] <= base_act[31:24];
			if (pa_hdr_age0_f[4])  base_act_r[39:32] <= base_act[39:32];
			if (pa_hdr_age0_f[5])  base_act_r[47:40] <= base_act[47:40];
			if (pa_hdr_age0_f[6])  base_act_r[55:48] <= base_act[55:48];
			if (pa_hdr_age0_f[7])  base_act_r[63:56] <= base_act[63:56];
			if (pa_hdr_age0_f[8])  rptr_act_r[5:0]   <= rptr_act[5:0];
			if (pa_hdr_age0_f[9])  rptr_act_r[10:6]  <= rptr_act[10:6];
			if (pa_hdr_age0_f[10]) rptr_act_r[16:11] <= rptr_act[16:11];
			if (pa_hdr_age0_f[11]) rptr_act_r[21:17] <= rptr_act[21:17];
			if ((st_b != R_IDLE) || hcr_we_age_r[0]) begin
				pa_hdr_age         <= 2'd0;
				pa_hdr_age0_f[5:0] <= 6'h3F;
			end else if (pa_hdr_age0_f[11]) begin
				pa_hdr_age         <= 2'd1;
				pa_hdr_age0_f[5:0] <= 6'd0;
			end
			if ((st_b != R_IDLE) || hcr_we_age_r[1])
				pa_hdr_age0_f[11:6] <= 6'h3F;
			else if (pa_hdr_age0_f[11])
				pa_hdr_age0_f[11:6] <= 6'd0;
			if ((st_b != R_IDLE) || hcr_we_age_r[2])
				pa_hdr_age1_f <= 5'd0;
			else if (pa_hdr_age0_f[11])
				pa_hdr_age1_f <= 5'h1F;
			else if (pa_hdr_age1_f[2])
				pa_hdr_age1_f <= 5'd0;
			if ((st_b != R_IDLE) || hcr_we_age_r[3])
				pa_hdr_age2_f <= 12'd0;
			else if (pa_hdr_age1_f[2])
				pa_hdr_age2_f <= 12'hFFF;
			else if (pa_hdr_age2_f[7]) begin
				pa_hdr_age    <= 2'd3;
				pa_hdr_age2_f <= 12'd0;
			end
			if (pa_hdr_age1_f[0])
				pa_hdr_lo_r[9:0]   <= {ph_s0, base_act_r[1:0]};
			if (pa_hdr_age1_f[3])
				pa_hdr_lo_rep_r    <= ph_s0[5:0];
			if (pa_hdr_age1_f[1]) begin
				pa_hdr_lo_r[17:10] <= ph_c0 ? ph_s1_1 : ph_s1_0;
				pa_hdr_lo_r[23:18] <= ph_c1 ? ph_s2_1 : ph_s2_0;
				pa_hdr_c2_r0       <= ph_c2;
				pa_hdr_c2_r1       <= ph_c2;
			end
			if (pa_hdr_age1_f[2])
				base_hi_r     <= base_act_r[ADDR_W-1:24];
			if (pa_hdr_age1_f[4])
				base_hi_inc_r <= base_hi_inc[ADDR_W-25:0];
			if (pa_hdr_age2_f[0])  pa_hdr_r[11:0]        <= pa_hdr_lo_r[11:0];
			if (pa_hdr_age2_f[1])  pa_hdr_r[23:12]       <= pa_hdr_lo_r[23:12];
			if (pa_hdr_age2_f[2])  pa_hdr_r[ADDR_W-1:24] <= ph_hi_mux;
			if (pa_hdr_age2_f[3])  for (bj = 0;  bj < 2;  bj = bj + 1) pa_hdr_low_rep[bj] <= pa_hdr_lo_r[7:2];
			if (pa_hdr_age2_f[4])  for (bj = 2;  bj < 4;  bj = bj + 1) pa_hdr_low_rep[bj] <= pa_hdr_lo_r[7:2];
			if (pa_hdr_age2_f[5])  for (bj = 4;  bj < 6;  bj = bj + 1) pa_hdr_low_rep[bj] <= pa_hdr_lo_r[7:2];
			if (pa_hdr_age2_f[6])  for (bj = 6;  bj < 8;  bj = bj + 1) pa_hdr_low_rep[bj] <= pa_hdr_lo_r[7:2];
			if (pa_hdr_age2_f[8])  for (bj = 8;  bj < 10; bj = bj + 1) pa_hdr_low_rep[bj] <= pa_hdr_lo_rep_r;
			if (pa_hdr_age2_f[9])  for (bj = 10; bj < 12; bj = bj + 1) pa_hdr_low_rep[bj] <= pa_hdr_lo_rep_r;
			if (pa_hdr_age2_f[10]) for (bj = 12; bj < 14; bj = bj + 1) pa_hdr_low_rep[bj] <= pa_hdr_lo_rep_r;
			if (pa_hdr_age2_f[11]) for (bj = 14; bj < 16; bj = bj + 1) pa_hdr_low_rep[bj] <= pa_hdr_lo_rep_r;

			/* Doorbells */
			if (doorbell0_rep[0]) wptr[0][10:0]  <= wptr_new0[10:0];
			if (doorbell0_rep[1]) wptr[0][21:11] <= wptr_new0[21:11];
			if (doorbell0_rep[2] && (active_qid == 2'd0))
				stale <= 1'b1;
			if (doorbell_w[1]) begin
				wptr[1] <= wptr_new1;
				if (active_qid == 2'd1)
					stale <= 1'b1;
			end
			if (doorbell_w[2]) begin
				wptr[2] <= wptr_new2;
				if (active_qid == 2'd2)
					stale <= 1'b1;
			end

			/* Host MMIO DMA writes retired in GHCI 1.0 */

			if (!dma_active && (dma_wptr != dma_rptr) && go) begin
				dma_active   <= 1'b1;
				dma_active_b <= 1'b1;
				dma_req_v    <= 1'b1;
			end else if (dma_req_v && dma_req_ready) begin
				dma_req_v    <= 1'b0;
			end

			if (dma_active && dma_done) begin
				dma_active    <= 1'b0;
				dma_active_b  <= 1'b0;
				dma_rptr[8:0] <= dma_rptr_next[8:0];
				dma_sem    <= dma_sem_next;
			end
			if (dma_active_b && dma_done)
				dma_rptr[17:9] <= dma_rptr_next[17:9];

			/* Auto-preempt when Queue 0 receives work during Queue 1/2 execution */
			if (preempt_auto && hw_sel[0] && (active_qid != 2'd0) && !preempt_active) begin
				preempt_pending   <= 1'b1;
				preempt_pend_sr_r <= 4'hF;
			end

			if (step)
				step_pend <= 1'b1;
			else if (run_go && !halt)
				step_pend <= 1'b0;

			// ---------------------------------------------------------
			// Background Prefetcher FSM
			// ---------------------------------------------------------
			case (pf_st)
			PF_IDLE: begin
				if (pf_start) begin
					pf_st   <= PF_REQ;
				end
			end
			PF_REQ: begin
				if (ring_req_ready && !demand_req && !ctx_req) begin
					pf_st <= PF_RSP;
					pf_st_is_rsp_r <= 1'b1;
				end
			end
			PF_RSP: begin
				if (rsp_is_tag1_r) begin
					pf_st <= PF_IDLE;
					pf_st_is_rsp_r <= 1'b0;
				end
			end
			default: pf_st <= PF_IDLE;
			endcase

			// ---------------------------------------------------------
			// Main Command Execution FSM
			// ---------------------------------------------------------
			st   <= st_next_final;
			st_b <= st_next_final;
			case (st)
			R_IDLE: begin
				if (preempt_pending && (active_qid != 2'd0)) begin
					if (ctx_base_zero) begin
						/* Instant shadow context switch */
						preempt_saved   <= 1'b1;
						preempt_pending <= 1'b0;
						preempt_pend_sr_r <= 4'd0;
						preempt_active  <= 1'b1;
						preempt_pulse   <= 1'b1;
						preempt_act_rep <= 2'b11;
						pa_hdr_age      <= 2'd0;
					end
				end else if (preempt_act_sel && q0_empty_sel_b) begin
					/* High-priority Queue 0 finished: restore interrupted queue */
					if (ctx_base_zero) begin
						preempt_active  <= 1'b0;
						preempt_saved   <= 1'b0;
						preempt_pulse   <= 1'b1;
						preempt_act_rep <= 2'b00;
						pa_hdr_age      <= 2'd0;
					end
				end else if (go_sel) begin
					if (hw_sel[active_qid] && (pa_hdr_age == 2'd3)) begin
						step_pend <= 1'b0;
						hdr_wait  <= 2'b10;
					end else if (!hw_sel[active_qid] && (|hw_sel)) begin
						/* Arbiter switches to next active queue */
						pa_hdr_age <= 2'd0;
						if (next_qid != 2'd0)
							last_non_q0 <= next_qid;
					end
				end
			end

			R_HDR: begin
				if (hdr_wait == 2'b10) begin
					hdr_wait <= 2'b01;
				end else if (hdr_wait == 2'b01) begin
					hdr_wait <= 2'b00;
				end else begin
					hdr_wait <= 2'b10;
					if (!hit_n_r || stale) begin
						ret_n <= 1'b0;
						stale <= doorbell[active_qid];
					end
				end
			end

			R_DEC: begin
			end

			R_DEC2: begin
				if (h_bad_words_r || h_bad_avail_r || h_novf_r) begin
					f_pulse_rep <= 7'h7F;
					f_kind  <= h_novf_r ? GHCI_FAULT_KIND_INVALID_OP : GHCI_FAULT_KIND_BAD_REG;
				end
			end

			R_N: begin
				if (!hit_n) begin
					ret_n <= 1'b1;
				end else if (n_ready) begin
					if (k_eq_n) begin
					end
				end
			end

			R_V: begin
			end

			R_ADV: begin
				ret_pulse        <= 1'b1;
				if (queue_sema_wait[active_qid])
					queue_sema_wait[active_qid] <= 1'b0;
				if (preempt_pending && (active_qid != 2'd0)) begin
					if (ctx_base_zero) begin
						preempt_saved   <= 1'b1;
						preempt_pending <= 1'b0;
						preempt_pend_sr_r <= 4'd0;
						preempt_active  <= 1'b1;
						preempt_pulse   <= 1'b1;
						preempt_act_rep <= 2'b11;
					end
				end
			end

			R_REQ: begin
				if (ring_req_ready && demand_req) begin
					st_is_rsp_r <= 1'b1;
				end
			end

			R_RSP: begin
				if (rsp_is_tag0_r) begin
					st_is_rsp_r <= 1'b0;
					if (rsp_error_r) begin
						f_pulse_rep <= 7'h7F;
						f_kind  <= GHCI_FAULT_KIND_AXI_ERROR;
					end else begin
						hdr_wait <= 2'b00;
					end
				end
			end

			R_CTX_SAVE_REQ: begin
			end

			R_CTX_SAVE_RSP: begin
				if (rsp_is_tag2_r) begin
					preempt_saved   <= 1'b1;
					preempt_pending <= 1'b0;
					preempt_pend_sr_r <= 4'd0;
					preempt_active  <= 1'b1;
					preempt_pulse   <= 1'b1;
					preempt_act_rep <= 2'b11;
				end
			end

			R_CTX_REST_REQ: begin
			end

			R_CTX_REST_RSP: begin
				if (rsp_is_tag3_r) begin
					preempt_active        <= 1'b0;
					preempt_saved         <= 1'b0;
					preempt_pulse         <= 1'b1;
					preempt_act_rep       <= 2'b00;
				end
			end

			default: ;
			endcase

			if (aq_ce_c[0]) begin
				active_qid <= aq_d_c[0];
				for (bj = 0; bj < 6; bj = bj + 1) aqid_f[bj] <= aq_d_c[0];
				aqid_nz_rep <= {2{aq_d_c[0] != 2'd0}};
			end
			if (aq_ce_c[1]) for (bj = 6;  bj < 14; bj = bj + 1) aqid_f[bj] <= aq_d_c[1];
			if (aq_ce_c[2]) for (bj = 14; bj < 22; bj = bj + 1) aqid_f[bj] <= aq_d_c[2];
			if (aq_ce_c[3]) for (bj = 22; bj < 29; bj = bj + 1) aqid_f[bj] <= aq_d_c[3];
			if (pa_adv_c[0])
				k[7:0]   <= k_n[7:0];
			if (pa_adv_c[13]) begin
				k[15:8]  <= k_n[15:8];
				k_eq_n_r <= (k[15:8] == n_m1_r[15:8]) && (k[7:0] == n_m1_r[7:0]);
				if (&want_word)
					nl_settle_r <= 3'b111;
			end
			if (pa_full_we[0]) pa[7:0]        <= st_cur_idle_f[4] ? pa_hdr[7:0]        : pa_4[7:0];
			if (pa_full_we[1]) pa[15:8]       <= st_cur_idle_f[5] ? pa_hdr[15:8]       : pa_4[15:8];
			if (pa_full_we[2]) pa[23:16]      <= st_cur_idle_f[6] ? pa_hdr[23:16]      : pa_4[23:16];
			if (pa_full_we[3]) pa[ADDR_W-1:24]<= st_cur_idle_f[7] ? pa_hdr[ADDR_W-1:24]: pa_4[ADDR_W-1:24];
			if (pa_we_hdr || pa_we_adv) begin
				pa_word_gen <= pa_we_hdr ? pa_hdr[LINE_SHIFT-1:2] : pa_4[LINE_SHIFT-1:2];
				pa_widx_gen <= pa_we_hdr ? pa_hdr[LINE_SHIFT +: 3] : pa_4[LINE_SHIFT +: 3];
			end
			for (bj = 0; bj < 32; bj = bj + 1) begin
				if (w4_oh_we[bj]) w4_oh_r[bj] <= w4_oh_d[bj >> 2];
			end
			for (bj = 0; bj < 8; bj = bj + 1) begin
				if (m4_oh_we[bj]) m4_oh_r[bj] <= m4_oh_d[bj >> 1];
			end
			for (bj = 0; bj < 2; bj = bj + 1) begin
				if (t4_oh_we[bj]) t4_oh_r[bj] <= t4_oh_d[bj];
			end
			if (pa_low_we[8])  pa_low_rep[0] <= pa_nxt_low_d[8];
			if (pa_low_we[9])  pa_low_rep[1] <= pa_nxt_low_d[9];
			for (bj = 0; bj < 4; bj = bj + 1)
				pa_widx_mid_r[bj] <= pa[LINE_SHIFT +: 3];
			for (bj = 0; bj < 37; bj = bj + 1)
				pa_widx_rep[bj] <= pa_widx_mid_r[bj & 3];
			for (bj = 37; bj < 41; bj = bj + 1) begin
				if (pa_we_hdr || pa_we_adv) pa_widx_rep[bj] <= pa_we_hdr ? pa_hdr[LINE_SHIFT +: 3] : pa_4[LINE_SHIFT +: 3];
			end
			for (bj = 0; bj < 37; bj = bj + 1) begin
				if (pf_idle_f[bj >> 2] && pf_trigger_rep[bj >> 2])
					pf_idx_rep[bj] <= next_idx_rep[bj >> 3];
			end
			if (pf_idle_f[0] && pf_trigger_rep[0]) pf_line[13:0]      <= next_line_r[13:0];
			if (pf_idle_f[1] && pf_trigger_rep[1]) pf_line[LA_W-1:14] <= next_line_r[LA_W-1:14];
		end
	end

	wire [1:0] unused_ring_unused = 2'd0;

	wire [9:0] rr_s0 = (HAS_HCR_REP != 0) ? hcr_ridx_rep[9:0]   : hcr_ridx;
	wire [9:0] rr_s1 = (HAS_HCR_REP != 0) ? hcr_ridx_rep[19:10] : hcr_ridx;
	wire [9:0] rr_s2 = (HAS_HCR_REP != 0) ? hcr_ridx_rep[29:20] : hcr_ridx;
	wire [9:0] rr_s3 = (HAS_HCR_REP != 0) ? hcr_ridx_rep[39:30] : hcr_ridx;
	wire [9:0] rr_s4 = (HAS_HCR_REP != 0) ? hcr_ridx_rep[49:40] : hcr_ridx;
	wire [9:0] rr_s5 = (HAS_HCR_REP != 0) ? hcr_ridx_rep[59:50] : hcr_ridx;
	assign hcr_rdata[5:0] =
		(rr_s0 == I_BASE0_LO || rr_s0 == I_BASE0) ? base[0][5:0] :
		(rr_s0 == I_BASE0_HI) ? base[0][37:32] :
		(rr_s0 == I_SIZE0) ? size0_enc_r[5:0] :
		(rr_s0 == I_WPTR0) ? wptr[0][5:0] :
		(rr_s0 == I_RPTR0) ? rptr[0][5:0] : 6'd0;
	assign hcr_rdata[11:6] =
		(rr_s1 == I_BASE0_LO || rr_s1 == I_BASE0) ? base[0][11:6] :
		(rr_s1 == I_BASE0_HI) ? base[0][43:38] :
		(rr_s1 == I_SIZE0) ? size0_enc_r[11:6] :
		(rr_s1 == I_WPTR0) ? wptr[0][11:6] :
		(rr_s1 == I_RPTR0) ? rptr[0][11:6] : 6'd0;
	assign hcr_rdata[17:12] =
		(rr_s2 == I_BASE0_LO || rr_s2 == I_BASE0) ? base[0][17:12] :
		(rr_s2 == I_BASE0_HI) ? base[0][49:44] :
		(rr_s2 == I_SIZE0) ? size0_enc_r[17:12] :
		(rr_s2 == I_WPTR0) ? wptr[0][17:12] :
		(rr_s2 == I_RPTR0) ? rptr[0][17:12] : 6'd0;
	assign hcr_rdata[23:18] =
		(rr_s3 == I_BASE0_LO || rr_s3 == I_BASE0) ? base[0][23:18] :
		(rr_s3 == I_BASE0_HI) ? base[0][55:50] :
		(rr_s3 == I_SIZE0) ? size0_enc_r[23:18] :
		(rr_s3 == I_WPTR0) ? {2'd0, wptr[0][21:18]} :
		(rr_s3 == I_RPTR0) ? {2'd0, rptr[0][21:18]} : 6'd0;
	assign hcr_rdata[27:24] =
		(rr_s4 == I_BASE0_LO || rr_s4 == I_BASE0) ? base[0][27:24] :
		(rr_s4 == I_BASE0_HI) ? base[0][59:56] :
		(rr_s4 == I_SIZE0) ? size0_enc_r[27:24] : 4'd0;
	assign hcr_rdata[31:28] =
		(rr_s5 == I_BASE0_LO || rr_s5 == I_BASE0) ? base[0][31:28] :
		(rr_s5 == I_BASE0_HI) ? base[0][63:60] :
		(rr_s5 == I_SIZE0) ? size0_enc_r[31:28] : 4'd0;
	wire unused_ring_hcr_rep = &{1'b0, hcr_ridx_rep};

	wire unused_ok = &{1'b0, rsp_write, rsp_tag[7:2], h_end[18], avail_bo, h_end_co, p_end_co, pa_4_co, want_word,
		pa_hdr_co, k_co, unused_nl_co, sema_co, unused_dr_co, unused_ds_co, dma_size, ghci_n_bo, rem_lo8_p1_co_unused,
		base_act, rem_words_bo, rem_words_bo_r, rem_words_s[18], hit, next_hit,
		h_bad_r, h_bad_words_r, h_bad_avail_r, h_bad,
		base[1], base[2], size[1], size[2], wptr[1], wptr[2], rptr[1], rptr[2],
		dma_base, dma_wptr, dma_rptr, dma_sem, dma_dst_base_r, dma_src_row_stride_r,
		dma_src_slice_stride_r, dma_copy_d_r, dma_copy_h_r, dma_copy_w_r,
		interrupted_qid, preempt_saved, preempt_pending, preempt_active, has_work,
		active_qid, ctx_base, queue_sema_wait, sema[1], sema[0], fw_prot_zero_done,
		aqid_av_r0a, aqid_av_r0b, aqid_av_r1a, aqid_av_r1b, aqid_av_r2, aqid_av_r3};

endmodule

`default_nettype wire
