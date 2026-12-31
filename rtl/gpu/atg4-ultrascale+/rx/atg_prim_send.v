/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_prim_send: Type C primitive sender (spec/atg4.md §8.5, §8.6, §8.7).
 *
 * - Reads clip positions and varyings from PT for non-raw triangles
 *   (supports VARY_WORDS <= 16 words/vertex).
 * - Frees PT entries (keep[26:24]) as soon as the message is written into the
 *   M-entry TX buffer (or immediately when drop_prim discards an empty bbox).
 * - Holds M=4 messages with per-destination masks and sends to destinations
 *   independently as their slot credits allow, preserving per-destination order.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_prim_send #(
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter SLOTS_PER_SRC = 8,
	parameter NPHYS = 4,
	parameter BEAT_W = NPHYS * 32,
	parameter MSG_W = 2792
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,

	/* Snooped STATE for VARYING_COUNT */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,

	/* From atg_rx_setup */
	input wire sp_valid,
	output wire sp_ready,
	input wire [767:0] sp_tri,
	input wire [31:0] sp_prim_id,
	input wire [31:0] sp_layer,
	input wire [31:0] sp_vp_idx,
	input wire sp_last,

	/* Run end mark from atg_rx_front (after setup drains) */
	input wire end_valid,
	output wire end_ready,

	/* PT read + free (front-only PT release) */
	output reg pt_rd,
	output reg [7:0] pt_idx,
	output reg [6:0] pt_word,
	input wire [BEAT_W-1:0] pt_rdata_w,
	output reg pt_free,
	output reg [7:0] pt_free_idx,

	/* To atg_primring */
	output wire tx_valid,
	input wire tx_ready,
	output wire [NGPC-1:0] tx_dst_mask,
	output wire [MSG_W-1:0] tx_msg,

	/* Slot returns from atg_primring */
	input wire tx_ret_valid,
	input wire [GPC_W-1:0] tx_ret_dst,

	output wire busy
);
	`include "atg1_regs.vh"

	localparam CRED_W = 5;
	localparam M_BUF = 4;
	localparam MW = 2;

	/* Snooped varying count (0..16 words per vertex) */
	reg [4:0] s_vary_cnt;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			s_vary_cnt <= 5'd0;
		else if (st_we && (st_idx == GHCI_S_VARYING_COUNT))
			s_vary_cnt <= (st_wdata > 32'd16) ? 5'd16 : st_wdata[4:0];
	end

	/* Tile bounding box from sp_tri[351:288] = {by1, bx1, by0, bx0} (exclusive max) */
	wire [15:0] bx0 = sp_tri[303:288];
	wire [15:0] by0 = sp_tri[319:304];
	wire [15:0] bx1 = sp_tri[335:320];
	wire [15:0] by1 = sp_tri[351:336];
	wire [15:0] bx1_m1, by1_m1;
	wire bx_bo, by_bo;
	am_sub #(.W(16)) u_bx1_m1 (.a(bx1), .b(16'd1), .bi(1'b0), .d(bx1_m1), .bo(bx_bo));
	am_sub #(.W(16)) u_by1_m1 (.a(by1), .b(16'd1), .bi(1'b0), .d(by1_m1), .bo(by_bo));

	wire bbox_empty = (bx1 <= bx0) || (by1 <= by0);
	wire [11:0] min_tx = {2'b00, bx0[15:6]};
	wire [11:0] min_ty = {2'b00, by0[15:6]};
	wire [11:0] max_tx = bbox_empty ? min_tx : {2'b00, bx1_m1[15:6]};
	wire [11:0] max_ty = bbox_empty ? min_ty : {2'b00, by1_m1[15:6]};

	wire [NGPC-1:0] tile_dst_mask;
	atg_rx_tile_mask #(.NGPC(NGPC)) u_tmask (
		.min_tx(min_tx), .min_ty(min_ty),
		.max_tx(max_tx), .max_ty(max_ty),
		.dst_mask(tile_dst_mask)
	);

	wire drop_prim = bbox_empty || (tile_dst_mask == {NGPC{1'b0}});
	wire in_raw    = sp_tri[764];

	/* M-entry TX buffer */
	reg [MSG_W-1:0] buf_msg  [0:M_BUF-1];
	reg [NGPC-1:0]  buf_mask [0:M_BUF-1];
	reg [MW-1:0]    wp, rp;
	reg [2:0]       buf_cnt;
	wire [MW-1:0] wp_p1, rp_p1;
	wire [MW-1:0] rp_p2 = {~rp[1], rp[0]};
	wire [MW-1:0] rp_p3 = (rp == 2'd0) ? 2'd3 : (rp == 2'd1) ? 2'd0 : (rp == 2'd2) ? 2'd1 : 2'd2;
	wire wp_co, rp_co;
	am_add #(.W(MW)) u_wp_inc (.a(wp), .b({{(MW-1){1'b0}}, 1'b1}), .ci(1'b0), .s(wp_p1), .co(wp_co));
	am_add #(.W(MW)) u_rp_inc (.a(rp), .b({{(MW-1){1'b0}}, 1'b1}), .ci(1'b0), .s(rp_p1), .co(rp_co));

	wire buf_full  = (buf_cnt == 3'd4);
	wire buf_empty = (buf_cnt == 3'd0);

	/* Per-destination credits */
	reg  [CRED_W-1:0] credit [0:NGPC-1];
	wire [NGPC-1:0]   cred_ok;
	wire [CRED_W-1:0] cred_nxt [0:NGPC-1];
	wire [NGPC-1:0]   cred_co;

	/* PT reader & free serializer */
	reg        reading_pt;
	reg        rd_pos, rd_done;
	reg [1:0]  rd_v;
	reg [3:0]  rd_w;
	reg [2:0]  r_rv_q;
	reg        r_pt_pos, r_rv_pos1, r_rv_pos2, r_rv_pos3;
	reg [1:0]  r_pt_v, r_rv_v1, r_rv_v2, r_rv_v3;
	reg [3:0]  r_pt_w, r_rv_w1, r_rv_w2, r_rv_w3;

	reg [767:0] cur_tri;
	reg [31:0]  cur_prim_id, cur_layer, cur_vp_idx;
	reg         cur_last;
	reg [4:0]   cur_vc;
	reg [NGPC-1:0] cur_dst_mask;
	reg [383:0] cur_pos;
	reg [1535:0] cur_vary;

	reg [2:0]  pt_free_pend;
	reg [23:0] pt_free_ents;

	wire [4:0] rd_w_p4;
	wire rdw_co;
	am_add #(.W(5)) u_rdw_p4 (.a({1'b0, rd_w}), .b(5'd4), .ci(1'b0), .s(rd_w_p4), .co(rdw_co));
	wire [1:0] rd_v1 = {rd_v[1] ^ rd_v[0], ~rd_v[0]};

	/* Pick oldest buffer entry with any credit-ready destination */
	reg [MW-1:0]     pick_m;
	reg              pick_vld;
	reg [NGPC-1:0]   pick_mask;
	reg [NGPC-1:0]   blocked_dst;
	integer m_i;
	reg [1:0] m_idx;
	always @(*) begin
		pick_vld    = 1'b0;
		pick_m      = rp;
		pick_mask   = {NGPC{1'b0}};
		blocked_dst = {NGPC{1'b0}};
		for (m_i = 0; m_i < M_BUF; m_i = m_i + 1) begin
			case (m_i[1:0])
			2'd0: m_idx = rp;
			2'd1: m_idx = rp_p1;
			2'd2: m_idx = rp_p2;
			default: m_idx = rp_p3;
			endcase
			if ((m_i[2:0] < buf_cnt) && (buf_mask[m_idx] != {NGPC{1'b0}})) begin
				if (!pick_vld && ((buf_mask[m_idx] & cred_ok & ~blocked_dst) != {NGPC{1'b0}})) begin
					pick_vld  = 1'b1;
					pick_m    = m_idx[MW-1:0];
					pick_mask = buf_mask[m_idx] & cred_ok & ~blocked_dst;
				end
				blocked_dst = blocked_dst | buf_mask[m_idx];
			end
		end
	end

	assign tx_valid    = pick_vld && !sess_abort;
	assign tx_dst_mask = pick_mask;
	assign tx_msg      = buf_msg[pick_m];
	wire   tx_fire     = tx_valid && tx_ready;

	wire can_accept_in = !reading_pt && !buf_full && (pt_free_pend == 3'b000);
	assign end_ready = can_accept_in && !sess_abort;
	assign sp_ready  = !end_valid && can_accept_in && !sess_abort;
	assign busy      = !buf_empty || reading_pt || sp_valid || end_valid || (pt_free_pend != 3'b000);

	genvar gd;
	generate
	for (gd = 0; gd < NGPC; gd = gd + 1) begin : g_cred
		wire dec_w = tx_fire && tx_dst_mask[gd];
		wire inc_w = tx_ret_valid && (tx_ret_dst == gd[GPC_W-1:0]);
		reg [CRED_W-1:0] delta_w;
		always @(*) begin
			case ({dec_w, inc_w})
			2'b10:   delta_w = {CRED_W{1'b1}};              /* -1 */
			2'b01:   delta_w = {{(CRED_W-1){1'b0}}, 1'b1};  /* +1 */
			default: delta_w = {CRED_W{1'b0}};
			endcase
		end
		am_add #(.W(CRED_W)) u_cred_add (
			.a(credit[gd]), .b(delta_w), .ci(1'b0),
			.s(cred_nxt[gd]), .co(cred_co[gd])
		);
		assign cred_ok[gd] = (credit[gd] != {CRED_W{1'b0}});
	end
	endgenerate

	wire pt_wr_done = reading_pt && rd_done && (r_rv_q == 3'd0);
	wire buf_push   = (end_valid && end_ready) ||
		(sp_valid && sp_ready && !drop_prim && in_raw) ||
		pt_wr_done;
	wire buf_pop    = !buf_empty && (buf_mask[rp] == {NGPC{1'b0}});
	reg [2:0] bcnt_delta;
	wire [2:0] buf_cnt_nxt;
	wire bcnt_co;
	always @(*) begin
		case ({buf_push, buf_pop})
		2'b10:   bcnt_delta = 3'd1;
		2'b01:   bcnt_delta = 3'd7;
		default: bcnt_delta = 3'd0;
		endcase
	end
	am_add #(.W(3)) u_bcnt_add (.a(buf_cnt), .b(bcnt_delta), .ci(1'b0), .s(buf_cnt_nxt), .co(bcnt_co));

	integer i;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (i = 0; i < NGPC; i = i + 1)
				credit[i] <= SLOTS_PER_SRC[CRED_W-1:0];
			for (i = 0; i < M_BUF; i = i + 1) begin
				buf_mask[i] <= {NGPC{1'b0}};
				buf_msg[i]  <= {MSG_W{1'b0}};
			end
			wp <= {MW{1'b0}};
			rp <= {MW{1'b0}};
			buf_cnt <= 3'd0;
			reading_pt <= 1'b0;
			rd_pos <= 1'b1;
			rd_done <= 1'b0;
			rd_v <= 2'd0;
			rd_w <= 4'd0;
			r_rv_q <= 3'd0;
			r_pt_pos <= 1'b0; r_rv_pos1 <= 1'b0; r_rv_pos2 <= 1'b0; r_rv_pos3 <= 1'b0;
			r_pt_v   <= 2'd0; r_rv_v1   <= 2'd0; r_rv_v2   <= 2'd0; r_rv_v3   <= 2'd0;
			r_pt_w   <= 4'd0; r_rv_w1   <= 4'd0; r_rv_w2   <= 4'd0; r_rv_w3   <= 4'd0;
			pt_rd <= 1'b0;
			pt_idx <= 8'd0;
			pt_word <= 7'd0;
			pt_free <= 1'b0;
			pt_free_idx <= 8'd0;
			pt_free_pend <= 3'b000;
			pt_free_ents <= 24'd0;
			cur_tri <= 768'd0;
			cur_prim_id <= 32'd0;
			cur_layer <= 32'd0;
			cur_vp_idx <= 32'd0;
			cur_last <= 1'b0;
			cur_vc <= 5'd0;
			cur_dst_mask <= {NGPC{1'b0}};
			cur_pos <= 384'd0;
			cur_vary <= 1536'd0;
		end else if (sess_abort) begin
			for (i = 0; i < NGPC; i = i + 1)
				credit[i] <= SLOTS_PER_SRC[CRED_W-1:0];
			for (i = 0; i < M_BUF; i = i + 1)
				buf_mask[i] <= {NGPC{1'b0}};
			wp <= {MW{1'b0}};
			rp <= {MW{1'b0}};
			buf_cnt <= 3'd0;
			reading_pt <= 1'b0;
			rd_done <= 1'b0;
			r_rv_q <= 3'd0;
			pt_rd <= 1'b0;
			pt_free <= 1'b0;
			pt_free_pend <= 3'b000;
		end else begin
			for (i = 0; i < NGPC; i = i + 1)
				credit[i] <= cred_nxt[i];

			pt_rd <= 1'b0;
			pt_free <= 1'b0;
			r_rv_q <= {r_rv_q[1:0], pt_rd};
			r_rv_pos1 <= r_pt_pos; r_rv_pos2 <= r_rv_pos1; r_rv_pos3 <= r_rv_pos2;
			r_rv_v1   <= r_pt_v;   r_rv_v2   <= r_rv_v1;   r_rv_v3   <= r_rv_v2;
			r_rv_w1   <= r_pt_w;   r_rv_w2   <= r_rv_w1;   r_rv_w3   <= r_rv_w2;

			/* PT free serializer (1 entry/cycle) */
			if (pt_free_pend[0]) begin
				pt_free <= 1'b1;
				pt_free_idx <= pt_free_ents[7:0];
				pt_free_pend <= {1'b0, pt_free_pend[2:1]};
				pt_free_ents <= {8'd0, pt_free_ents[23:8]};
			end else if (pt_free_pend != 3'b000) begin
				pt_free_pend <= {1'b0, pt_free_pend[2:1]};
				pt_free_ents <= {8'd0, pt_free_ents[23:8]};
			end

			/* Capture PT read results */
			if (r_rv_q[2]) begin
				if (r_rv_pos3)
					cur_pos[{r_rv_v3, 7'd0} +: 128] <= pt_rdata_w[127:0];
				else
					cur_vary[{r_rv_v3, r_rv_w3[3:2], 7'd0} +: 128] <= pt_rdata_w[127:0];
			end

			/* Accept new input */
			if (end_valid && end_ready) begin
				buf_msg[wp]  <= {1'b1, {(MSG_W-1){1'b0}}};
				buf_mask[wp] <= {NGPC{1'b1}};
				wp <= wp_p1;
			end else if (sp_valid && sp_ready) begin
				if (drop_prim) begin
					if (!in_raw) begin
						pt_free_pend <= sp_tri[762:760];
						pt_free_ents <= sp_tri[759:736];
					end
				end else if (in_raw) begin
					buf_msg[wp]  <= {1'b0, 1'b0, 5'd0, sp_last, sp_vp_idx, sp_layer, sp_prim_id, sp_tri, 384'd0, 1536'd0};
					buf_mask[wp] <= tile_dst_mask;
					wp <= wp_p1;
				end else begin
					reading_pt   <= 1'b1;
					rd_pos       <= 1'b1;
					rd_done      <= 1'b0;
					rd_v         <= 2'd0;
					rd_w         <= 4'd0;
					cur_tri      <= sp_tri;
					cur_prim_id  <= sp_prim_id;
					cur_layer    <= sp_layer;
					cur_vp_idx   <= sp_vp_idx;
					cur_last     <= sp_last;
					cur_vc       <= s_vary_cnt;
					cur_dst_mask <= tile_dst_mask;
				end
			end

			/* PT reader for non-raw triangle */
			if (reading_pt && !rd_done) begin
				pt_rd    <= 1'b1;
				pt_idx   <= cur_tri[736 + 8 * rd_v +: 8];
				pt_word  <= rd_pos ? 7'd0 : {2'd0, rd_w_p4};
				r_pt_pos <= rd_pos;
				r_pt_v   <= rd_v;
				r_pt_w   <= rd_w;
				if (rd_pos || (rd_w_p4 >= cur_vc)) begin
					rd_w <= 4'd0;
					if (rd_v == 2'd2) begin
						rd_v <= 2'd0;
						if (rd_pos) begin
							rd_pos <= 1'b0;
							if (cur_vc == 5'd0)
								rd_done <= 1'b1;
						end else begin
							rd_done <= 1'b1;
						end
					end else begin
						rd_v <= rd_v1;
					end
				end else begin
					rd_w <= rd_w_p4[3:0];
				end
			end

			/* Finish PT read -> push to TX buffer and free PT */
			if (pt_wr_done) begin
				reading_pt   <= 1'b0;
				buf_msg[wp]  <= {1'b0, 1'b1, cur_vc, cur_last, cur_vp_idx, cur_layer, cur_prim_id, cur_tri, cur_pos, cur_vary};
				buf_mask[wp] <= cur_dst_mask;
				wp           <= wp_p1;
				pt_free_pend <= cur_tri[762:760];
				pt_free_ents <= cur_tri[759:736];
			end

			/* TX send: clear sent destination bits */
			if (tx_fire)
				buf_mask[pick_m] <= buf_mask[pick_m] & ~pick_mask;

			/* Pop head when all destinations sent */
			if (buf_pop)
				rp <= rp_p1;

			buf_cnt <= buf_cnt_nxt;
		end
	end

	wire unused_ok = &{1'b0, bx_bo, by_bo, bx1_m1[5:0], by1_m1[5:0], bx0[5:0], by0[5:0],
		wp_co, rp_co, rdw_co, bcnt_co, cred_co, pt_rdata_w};
endmodule

`default_nettype wire
