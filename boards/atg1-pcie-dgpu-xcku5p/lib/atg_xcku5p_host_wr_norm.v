/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_xcku5p_host_wr_norm: Host AXI4 write normalizer for XDMA AXI Bridge
 * slave (s_axib).
 *
 * Accepts 512-bit single-beat (64B cache-line aligned, AWLEN=0, AWSIZE=6)
 * writes from am_axi4_cdc (host_cc) on aclk and emits 128-bit AXI4 write
 * transactions onto s_axib whose WSTRB has no zero beats and no interior
 * zero byte gaps:
 *   - All-zero s_wstrb: no AW/W emitted downstream; BRESP=OKAY returned in order.
 *   - NARROW_OK=0 (default): always AWSIZE=4 (16B) and 16B-aligned AWADDR;
 *     multi-beat bursts (AWLEN=k-1) are emitted ONLY for consecutive 16B-aligned
 *     full lanes (all beats WSTRB=16'hFFFF). Partial/sub-16B lanes and intra-DW
 *     sparse byte enables emit AWLEN=0 single beats, split per contiguous byte run.
 *   - NARROW_OK=1: consecutive 16B full lanes emit AWSIZE=4 bursts (all beats
 *     16'hFFFF); partial lanes emit AWLEN=0 single beats per contiguous byte run
 *     clamped to aligned 8B (AWSIZE=3) or 4B (AWSIZE=2) windows.
 *   - 2-stage segment pipeline (ST_FIND -> prep_* -> ST_LAUNCH -> sub_*) breaks
 *     the segment-finder path for 250 MHz (4.0 ns) aclk closure.
 *   - Outstanding ordering and AXI IDs are preserved via an in-order B FIFO
 *     combining multiple sub-write BRESPs using worst-case severity.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_xcku5p_host_wr_norm #(
	parameter NARROW_OK = 0
) (
	input wire clk,
	input wire rst_n,

	/* Upstream 512-bit AXI4 write channel */
	input wire [3:0] s_awid,
	input wire [63:0] s_awaddr,
	input wire [7:0] s_awlen,
	input wire [2:0] s_awsize,
	input wire [1:0] s_awburst,
	input wire [3:0] s_awcache,
	input wire [2:0] s_awprot,
	input wire s_awvalid,
	output wire s_awready,

	input wire [511:0] s_wdata,
	input wire [63:0] s_wstrb,
	input wire s_wlast,
	input wire s_wvalid,
	output wire s_wready,

	output wire [3:0] s_bid,
	output wire [1:0] s_bresp,
	output wire s_bvalid,
	input wire s_bready,

	/* Downstream 128-bit AXI4 write channel (to s_axib) */
	output wire [3:0] m_awid,
	output wire [63:0] m_awaddr,
	output wire [3:0] m_awregion,
	output wire [7:0] m_awlen,
	output wire [2:0] m_awsize,
	output wire [1:0] m_awburst,
	output wire m_awvalid,
	input wire m_awready,

	output wire [127:0] m_wdata,
	output wire [15:0] m_wstrb,
	output wire m_wlast,
	output wire m_wvalid,
	input wire m_wready,

	input wire [3:0] m_bid,
	input wire [1:0] m_bresp,
	input wire m_bvalid,
	output wire m_bready
);
	localparam Q_DEPTH = 8;
	localparam Q_PTR_W = 3;

	/* Unused upstream attributes constrained by host_cc/atg_mc contract */
	wire unused_in = &{1'b0, s_awaddr[5:0], s_awlen, s_awsize, s_awburst, s_awcache, s_awprot, s_wlast, m_bid};

	function [2:0] fn_inc3;
		input [2:0] v;
		begin
			fn_inc3[0] = ~v[0];
			fn_inc3[1] = v[1] ^ v[0];
			fn_inc3[2] = v[2] ^ (v[1] & v[0]);
		end
	endfunction

	function [3:0] fn_inc4;
		input [3:0] v;
		begin
			fn_inc4[0] = ~v[0];
			fn_inc4[1] = v[1] ^ v[0];
			fn_inc4[2] = v[2] ^ (v[1] & v[0]);
			fn_inc4[3] = v[3] ^ (v[2] & v[1] & v[0]);
		end
	endfunction

	function [3:0] fn_dec4;
		input [3:0] v;
		begin
			fn_dec4[0] = ~v[0];
			fn_dec4[1] = v[1] ^ (~v[0]);
			fn_dec4[2] = v[2] ^ ((~v[1]) & (~v[0]));
			fn_dec4[3] = v[3] ^ ((~v[2]) & (~v[1]) & (~v[0]));
		end
	endfunction

	function [5:0] fn_inc6;
		input [5:0] v;
		begin
			fn_inc6[0] = ~v[0];
			fn_inc6[1] = v[1] ^ v[0];
			fn_inc6[2] = v[2] ^ (&v[1:0]);
			fn_inc6[3] = v[3] ^ (&v[2:0]);
			fn_inc6[4] = v[4] ^ (&v[3:0]);
			fn_inc6[5] = v[5] ^ (&v[4:0]);
		end
	endfunction

	/* 4-bit nibble gap detector: true if any 0 follows a seen 1 */
	function fn_nib_has_gap;
		input prev_nz;
		input [3:0] b;
		begin
			fn_nib_has_gap =
				((~b[0]) & prev_nz) |
				((~b[1]) & (prev_nz | b[0])) |
				((~b[2]) & (prev_nz | b[0] | b[1])) |
				((~b[3]) & (prev_nz | b[0] | b[1] | b[2]));
		end
	endfunction

	/* 4-bit nibble first-contiguous-run mask */
	function [3:0] fn_nib_run;
		input prev_gap;
		input prev_nz;
		input [3:0] b;
		reg g0, g1, g2;
		begin
			if (prev_gap) begin
				fn_nib_run = 4'b0000;
			end else begin
				g0 = (~b[0]) & prev_nz;
				g1 = (~b[1]) & (prev_nz | b[0]);
				g2 = (~b[2]) & (prev_nz | b[0] | b[1]);
				fn_nib_run[0] = b[0];
				fn_nib_run[1] = b[1] & ~g0;
				fn_nib_run[2] = b[2] & ~g0 & ~g1;
				fn_nib_run[3] = b[3] & ~g0 & ~g1 & ~g2;
			end
		end
	endfunction

	/* Upstream capture registers */
	reg have_aw, have_w;
	reg [3:0] cap_id;
	reg [63:6] cap_addr;
	reg [511:0] cap_wdata;
	reg [63:0] cap_wstrb;

	/* Active line state while segmenting */
	reg active_r;
	reg [63:6] act_addr;
	reg [511:0] act_wdata;
	reg [63:0] be_rem;

	/* Pipeline register between ST_FIND and ST_LAUNCH */
	reg prep_valid;
	reg [63:0] prep_awaddr;
	reg [7:0] prep_awlen;
	reg [2:0] prep_awsize;
	reg [1:0] prep_s_lane;
	reg [1:0] prep_e_lane;
	reg [63:0] prep_seg_mask;

	/* Downstream sub-transaction state */
	reg sub_aw_pend;
	reg sub_w_pend;
	reg [63:0] sub_awaddr;
	reg [7:0] sub_awlen;
	reg [2:0] sub_awsize;
	reg [1:0] sub_w_lane;
	reg [1:0] sub_w_end_lane;
	reg [63:0] sub_seg_mask;

	/* In-order completion FIFO (up to 32 sub-writes per 64B line) */
	reg [Q_PTR_W-1:0] q_head, q_tail;
	reg [Q_PTR_W:0] q_count;
	reg [3:0] q_id [0:Q_DEPTH-1];
	reg q_done [0:Q_DEPTH-1];
	reg [5:0] q_issued [0:Q_DEPTH-1];
	reg [5:0] q_acked [0:Q_DEPTH-1];
	reg [1:0] q_bresp [0:Q_DEPTH-1];

	wire q_full = (q_count == Q_DEPTH[Q_PTR_W:0]);
	wire q_empty = (q_count == {(Q_PTR_W+1){1'b0}});
	wire fifo_space = !q_full;

	wire accept_pair = have_aw && have_w && !active_r && fifo_space;
	wire pair_all_zero = (cap_wstrb == 64'd0);

	assign s_awready = rst_n && !have_aw && !active_r && fifo_space;
	assign s_wready  = rst_n && !have_w  && !active_r && fifo_space;

	/* Stage 1 (ST_FIND): Combinational segment finder on be_rem[63:0] (4x 16B lanes) */
	wire [2:0] lane_nz = {
		|be_rem[47:32],
		|be_rem[31:16],
		|be_rem[15:0]
	};
	wire [3:0] lane_full = {
		&be_rem[63:48],
		&be_rem[47:32],
		&be_rem[31:16],
		&be_rem[15:0]
	};

	wire [1:0] s_lane =
		lane_nz[0] ? 2'd0 :
		lane_nz[1] ? 2'd1 :
		lane_nz[2] ? 2'd2 : 2'd3;

	reg [15:0] cur_lane_be;
	reg s_lane_full;
	always @(*) begin
		case (s_lane)
			2'd0: begin cur_lane_be = be_rem[15:0];  s_lane_full = lane_full[0]; end
			2'd1: begin cur_lane_be = be_rem[31:16]; s_lane_full = lane_full[1]; end
			2'd2: begin cur_lane_be = be_rem[47:32]; s_lane_full = lane_full[2]; end
			default: begin cur_lane_be = be_rem[63:48]; s_lane_full = lane_full[3]; end
		endcase
	end

	/* Full-lane burst extent (consecutive 16'hFFFF lanes only) */
	reg [1:0] full_e_lane;
	reg [7:0] full_awlen;
	reg [3:0] full_lanes_mask;
	always @(*) begin
		case (s_lane)
			2'd0: begin
				if (!lane_full[1]) begin
					full_e_lane = 2'd0; full_awlen = 8'd0; full_lanes_mask = 4'b0001;
				end else if (!lane_full[2]) begin
					full_e_lane = 2'd1; full_awlen = 8'd1; full_lanes_mask = 4'b0011;
				end else if (!lane_full[3]) begin
					full_e_lane = 2'd2; full_awlen = 8'd2; full_lanes_mask = 4'b0111;
				end else begin
					full_e_lane = 2'd3; full_awlen = 8'd3; full_lanes_mask = 4'b1111;
				end
			end
			2'd1: begin
				if (!lane_full[2]) begin
					full_e_lane = 2'd1; full_awlen = 8'd0; full_lanes_mask = 4'b0010;
				end else if (!lane_full[3]) begin
					full_e_lane = 2'd2; full_awlen = 8'd1; full_lanes_mask = 4'b0110;
				end else begin
					full_e_lane = 2'd3; full_awlen = 8'd2; full_lanes_mask = 4'b1110;
				end
			end
			2'd2: begin
				if (!lane_full[3]) begin
					full_e_lane = 2'd2; full_awlen = 8'd0; full_lanes_mask = 4'b0100;
				end else begin
					full_e_lane = 2'd3; full_awlen = 8'd1; full_lanes_mask = 4'b1100;
				end
			end
			default: begin
				full_e_lane = 2'd3; full_awlen = 8'd0; full_lanes_mask = 4'b1000;
			end
		endcase
	end

	wire [63:0] full_seg_mask = {
		{16{full_lanes_mask[3]}},
		{16{full_lanes_mask[2]}},
		{16{full_lanes_mask[1]}},
		{16{full_lanes_mask[0]}}
	};

	/* Partial-lane contiguous byte run detector on cur_lane_be[15:0] (4x 4-bit nibbles) */
	wire nib_nz0 = |cur_lane_be[3:0];
	wire nib_nz1 = |cur_lane_be[7:4];
	wire nib_nz2 = |cur_lane_be[11:8];

	wire prev_nz1 = nib_nz0;
	wire prev_nz2 = nib_nz0 | nib_nz1;
	wire prev_nz3 = prev_nz2 | nib_nz2;

	wire nib_gap0 = fn_nib_has_gap(1'b0,     cur_lane_be[3:0]);
	wire nib_gap1 = fn_nib_has_gap(prev_nz1, cur_lane_be[7:4]);
	wire nib_gap2 = fn_nib_has_gap(prev_nz2, cur_lane_be[11:8]);

	wire prev_gap1 = nib_gap0;
	wire prev_gap2 = nib_gap0 | nib_gap1;
	wire prev_gap3 = prev_gap2 | nib_gap2;

	wire [3:0] run_n0 = fn_nib_run(1'b0,      1'b0,     cur_lane_be[3:0]);
	wire [3:0] run_n1 = fn_nib_run(prev_gap1, prev_nz1, cur_lane_be[7:4]);
	wire [3:0] run_n2 = fn_nib_run(prev_gap2, prev_nz2, cur_lane_be[11:8]);
	wire [3:0] run_n3 = fn_nib_run(prev_gap3, prev_nz3, cur_lane_be[15:12]);

	wire [3:0] run_dw_has = {|run_n3, |run_n2, |run_n1, |run_n0};

	reg [15:0] part_lane_mask;
	reg [1:0] part_addr_dw;
	reg [2:0] part_awsize;
	always @(*) begin
		if (NARROW_OK == 0) begin
			part_lane_mask = {run_n3, run_n2, run_n1, run_n0};
			part_addr_dw   = 2'd0;
			part_awsize    = 3'd4; /* 16 B */
		end else begin
			if (run_dw_has[0]) begin
				part_addr_dw = 2'd0;
				if (run_dw_has[1]) begin
					part_lane_mask = {8'h00, run_n1, run_n0};
					part_awsize    = 3'd3; /* 8 B */
				end else begin
					part_lane_mask = {12'h000, run_n0};
					part_awsize    = 3'd2; /* 4 B */
				end
			end else if (run_dw_has[1]) begin
				/* Do not cross 8B boundary from DW1 into DW2 */
				part_lane_mask = {8'h00, run_n1, 4'h0};
				part_addr_dw   = 2'd1;
				part_awsize    = 3'd2; /* 4 B */
			end else if (run_dw_has[2]) begin
				part_addr_dw = 2'd2;
				if (run_dw_has[3]) begin
					part_lane_mask = {run_n3, run_n2, 8'h00};
					part_awsize    = 3'd3; /* 8 B */
				end else begin
					part_lane_mask = {4'h0, run_n2, 8'h00};
					part_awsize    = 3'd2; /* 4 B */
				end
			end else begin
				part_lane_mask = {run_n3, 12'h000};
				part_addr_dw   = 2'd3;
				part_awsize    = 3'd2; /* 4 B */
			end
		end
	end

	reg [63:0] part_seg_mask;
	always @(*) begin
		case (s_lane)
			2'd0: part_seg_mask = {48'd0, part_lane_mask};
			2'd1: part_seg_mask = {32'd0, part_lane_mask, 16'd0};
			2'd2: part_seg_mask = {16'd0, part_lane_mask, 32'd0};
			default: part_seg_mask = {part_lane_mask, 48'd0};
		endcase
	end

	wire [63:0] seg_awaddr     = s_lane_full ? {act_addr[63:6], s_lane, 4'b0000} : {act_addr[63:6], s_lane, part_addr_dw, 2'b00};
	wire [7:0]  seg_awlen      = s_lane_full ? full_awlen : 8'd0;
	wire [2:0]  seg_awsize     = s_lane_full ? 3'd4 : part_awsize;
	wire [1:0]  seg_start_lane = s_lane;
	wire [1:0]  seg_end_lane   = s_lane_full ? full_e_lane : s_lane;
	wire [63:0] seg_mask       = s_lane_full ? full_seg_mask : part_seg_mask;

	wire [63:0] next_be_rem = be_rem & ~prep_seg_mask;
	wire sub_idle = !sub_aw_pend && !sub_w_pend;
	wire can_find_seg   = active_r && (|be_rem) && !prep_valid;
	wire can_launch_sub = active_r && prep_valid && sub_idle;
	wire sub_aw_fire = m_awvalid && m_awready;
	wire sub_w_fire  = m_wvalid && m_wready;

	assign m_awid     = 4'd0;
	assign m_awaddr   = sub_awaddr;
	assign m_awregion = 4'd0;
	assign m_awlen    = sub_awlen;
	assign m_awsize   = sub_awsize;
	assign m_awburst  = 2'b01; /* INCR */
	assign m_awvalid  = sub_aw_pend;

	assign m_wdata  = act_wdata[sub_w_lane*128 +: 128];
	assign m_wstrb  = sub_seg_mask[sub_w_lane*16 +: 16];
	assign m_wlast  = (sub_w_lane == sub_w_end_lane);
	assign m_wvalid = sub_w_pend;

	/* Downstream B channel handling */
	wire head_ready_to_ret = !q_empty && q_done[q_head] && (q_acked[q_head] == q_issued[q_head]);
	wire head_accepting_b  = !q_empty && (q_acked[q_head] != q_issued[q_head]);
	assign m_bready = rst_n && head_accepting_b;
	assign s_bvalid = head_ready_to_ret;
	assign s_bid    = q_id[q_head];
	assign s_bresp  = q_bresp[q_head];

	wire b_up_fire = s_bvalid && s_bready;
	wire b_dn_fire = m_bvalid && m_bready;

	/* Line completion happens when all bytes have been emitted and the last sub-write finishes */
	wire sub_aw_done_now = !sub_aw_pend || sub_aw_fire;
	wire sub_w_done_now  = !sub_w_pend  || (sub_w_fire && m_wlast);
	wire line_finishing  = active_r && (be_rem == 64'd0) && !prep_valid && !sub_idle && sub_aw_done_now && sub_w_done_now;

	wire [1:0] bresp_worst_next;
	assign bresp_worst_next =
		(m_bresp[1] && !q_bresp[q_head][1]) ? m_bresp :
		(!m_bresp[1] && q_bresp[q_head][1]) ? q_bresp[q_head] :
		(m_bresp > q_bresp[q_head]) ? m_bresp : q_bresp[q_head];

	wire [1:0] sub_w_lane_inc = {sub_w_lane[1] ^ sub_w_lane[0], ~sub_w_lane[0]};

	integer qi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			have_aw <= 1'b0;
			have_w <= 1'b0;
			cap_id <= 4'd0;
			cap_addr <= 58'd0;
			cap_wdata <= 512'd0;
			cap_wstrb <= 64'd0;
			active_r <= 1'b0;
			act_addr <= 58'd0;
			act_wdata <= 512'd0;
			be_rem <= 64'd0;
			prep_valid <= 1'b0;
			prep_awaddr <= 64'd0;
			prep_awlen <= 8'd0;
			prep_awsize <= 3'd4;
			prep_s_lane <= 2'd0;
			prep_e_lane <= 2'd0;
			prep_seg_mask <= 64'd0;
			sub_aw_pend <= 1'b0;
			sub_w_pend <= 1'b0;
			sub_awaddr <= 64'd0;
			sub_awlen <= 8'd0;
			sub_awsize <= 3'd4;
			sub_w_lane <= 2'd0;
			sub_w_end_lane <= 2'd0;
			sub_seg_mask <= 64'd0;
			q_head <= {Q_PTR_W{1'b0}};
			q_tail <= {Q_PTR_W{1'b0}};
			q_count <= {(Q_PTR_W+1){1'b0}};
			for (qi = 0; qi < Q_DEPTH; qi = qi + 1) begin
				q_id[qi] <= 4'd0;
				q_done[qi] <= 1'b0;
				q_issued[qi] <= 6'd0;
				q_acked[qi] <= 6'd0;
				q_bresp[qi] <= 2'b00;
			end
		end else begin
			/* Capture upstream AW / W */
			if (s_awvalid && s_awready) begin
				have_aw <= 1'b1;
				cap_id <= s_awid;
				cap_addr <= s_awaddr[63:6];
			end
			if (s_wvalid && s_wready) begin
				have_w <= 1'b1;
				cap_wdata <= s_wdata;
				cap_wstrb <= s_wstrb;
			end

			/* Claim FIFO slot when both AW and W are ready */
			if (accept_pair) begin
				have_aw <= 1'b0;
				have_w  <= 1'b0;
				q_id[q_tail]     <= cap_id;
				q_issued[q_tail] <= 6'd0;
				q_acked[q_tail]  <= 6'd0;
				q_bresp[q_tail]  <= 2'b00;
				if (pair_all_zero) begin
					q_done[q_tail] <= 1'b1;
					q_tail         <= fn_inc3(q_tail);
				end else begin
					q_done[q_tail] <= 1'b0;
					active_r       <= 1'b1;
					act_addr       <= cap_addr;
					act_wdata      <= cap_wdata;
					be_rem         <= cap_wstrb;
					prep_valid     <= 1'b0;
				end
			end

			/* Stage 1 (ST_FIND): register next segment */
			if (can_find_seg) begin
				prep_valid    <= 1'b1;
				prep_awaddr   <= seg_awaddr;
				prep_awlen    <= seg_awlen;
				prep_awsize   <= seg_awsize;
				prep_s_lane   <= seg_start_lane;
				prep_e_lane   <= seg_end_lane;
				prep_seg_mask <= seg_mask;
			end

			/* Stage 2 (ST_LAUNCH): launch registered sub-transaction */
			if (can_launch_sub) begin
				prep_valid     <= 1'b0;
				sub_aw_pend    <= 1'b1;
				sub_w_pend     <= 1'b1;
				sub_awaddr     <= prep_awaddr;
				sub_awlen      <= prep_awlen;
				sub_awsize     <= prep_awsize;
				sub_w_lane     <= prep_s_lane;
				sub_w_end_lane <= prep_e_lane;
				sub_seg_mask   <= prep_seg_mask;
				be_rem         <= next_be_rem;
			end else begin
				if (sub_aw_fire)
					sub_aw_pend <= 1'b0;
				if (sub_w_fire) begin
					if (m_wlast)
						sub_w_pend <= 1'b0;
					else
						sub_w_lane <= sub_w_lane_inc;
				end
			end

			if (sub_aw_fire)
				q_issued[q_tail] <= fn_inc6(q_issued[q_tail]);

			if (line_finishing) begin
				active_r       <= 1'b0;
				q_done[q_tail] <= 1'b1;
				q_tail         <= fn_inc3(q_tail);
			end

			if (b_dn_fire) begin
				q_acked[q_head] <= fn_inc6(q_acked[q_head]);
				q_bresp[q_head] <= bresp_worst_next;
			end

			if (b_up_fire)
				q_head <= fn_inc3(q_head);

			/* FIFO occupancy count */
			case ({ accept_pair, b_up_fire })
				2'b10: q_count <= fn_inc4(q_count);
				2'b01: q_count <= fn_dec4(q_count);
				default: ;
			endcase
		end
	end

endmodule

`default_nettype wire
