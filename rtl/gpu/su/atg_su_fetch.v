/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_fetch: Instruction fetch: takes a (warp, pc, address) from the
 * scheduler, reads the 64-bit instruction from the I$ and hands it to the
 * decoder.
 *
 * The behaviour, and where it differs from
 * the design: spec/gpu/su/atg_su_fetch.md (§10 Status).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_fetch #(
	parameter WARP_W = 2	/* log2(NWARPS) */
) (
	input wire clk,
	input wire rst_n,
	/* From atg_su_sched */
	input wire f_valid,
	output wire f_ready,
	input wire [WARP_W-1:0] f_warp,
	input wire [15:0] f_pc,
	input wire [31:0] f_addr,
	input wire f_addr_cy,
	/* I$ port (atg_su_icache) */
	output wire ic_req,
	output wire [WARP_W-1:0] ic_warp,
	input wire ic_ready,
	output wire [31:0] ic_addr,
	output wire ic_addr_cy,
	input wire ic_rvalid,
	input wire [63:0] ic_rdata,
	/* To atg_su_dec */
	output wire d_valid,
	input wire d_ready,
	output wire [WARP_W-1:0] d_warp,
	output wire [15:0] d_pc,
	output wire [63:0] d_instr
);
	/* Four in-flight fetches in order (depth 4, pointer mod 8):
	 * {warp, pc, addr} buffered at request, issued to I$, instruction
	 * written on ic_rvalid; the head leaves when it has its data.
	 * Force slice registers to prevent Distributed RAM inference. */
	(* ram_style = "registers" *) reg [WARP_W-1:0] q_warp [0:3];
	(* ram_style = "registers" *) reg [15:0] q_pc [0:3];
	(* ram_style = "registers" *) reg [31:0] q_addr [0:3];
	(* max_fanout = 12 *) reg [3:0] q_have;
	(* keep = "true", max_fanout = 12 *) reg [2:0] rp;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] h_lo_r, h_hi_r;
	(* keep = "true", max_fanout = 12 *) reg [2:0] wp, fp;	/* request, read and fill pointers (mod 8, index bits [1:0]) */
	(* keep = "true", max_fanout = 12 *) reg [2:0] ip;	/* icache issue pointer */
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] ip_0, ip_1, ip_2, ip_3, ip_4, ip_5;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] wp_ic0, wp_ic1, wp_ic2, wp_ic3, wp_ic4, wp_ic5;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] wp_oh_ctl_r, wp_oh_pc_r, wp_oh_alo_r, wp_oh_ahi_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg room_f_r, room_ctl_r, room_q_r, room_pc_r, room_alo_r, room_ahi_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg room_ic0_r, room_ic1_r, room_ic2_r, room_ic3_r, room_ic4_r, room_ic5_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg ic_rv_c_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [10:0] ic_rv_sl_r;
	(* shreg_extract = "no" *) reg [63:0] ic_rd_r;
	(* shreg_extract = "no" *) reg [31:0] cur_ic_addr_r;
	reg [3:0] q_addr_cy;
	reg cur_ic_addr_cy_r;
	(* shreg_extract = "no" *) reg [WARP_W-1:0] cur_ic_warp_r;
	wire [2:0] used;
	wire [2:0] wp_next;
	wire [2:0] wp_next_0, wp_next_1, wp_next_2, wp_next_3, wp_next_4, wp_next_5;
	wire [2:0] fp_next;
	wire [2:0] rp_next;
	wire [2:0] ip_next;
	wire [2:0] ip_next_0, ip_next_1, ip_next_2, ip_next_3, ip_next_4, ip_next_5;
	wire us_bo_unused, wp_co_unused, fp_co_unused, rp_co_unused, ip_co_unused;
	wire wp0_co_u, wp1_co_u, wp2_co_u, wp3_co_u, wp4_co_u, wp5_co_u;
	wire ip0_co_u, ip1_co_u, ip2_co_u, ip3_co_u, ip4_co_u, ip5_co_u;
	am_sub #(.W(3)) u_used (.a(wp), .b(rp), .bi(1'b0), .d(used), .bo(us_bo_unused));
	am_add #(.W(3)) u_wp (.a(wp), .b(3'd0), .ci(1'b1), .s(wp_next), .co(wp_co_unused));
	am_add #(.W(3)) u_wp0 (.a(wp_ic0), .b(3'd0), .ci(1'b1), .s(wp_next_0), .co(wp0_co_u));
	am_add #(.W(3)) u_wp1 (.a(wp_ic1), .b(3'd0), .ci(1'b1), .s(wp_next_1), .co(wp1_co_u));
	am_add #(.W(3)) u_wp2 (.a(wp_ic2), .b(3'd0), .ci(1'b1), .s(wp_next_2), .co(wp2_co_u));
	am_add #(.W(3)) u_wp3 (.a(wp_ic3), .b(3'd0), .ci(1'b1), .s(wp_next_3), .co(wp3_co_u));
	am_add #(.W(3)) u_wp4 (.a(wp_ic4), .b(3'd0), .ci(1'b1), .s(wp_next_4), .co(wp4_co_u));
	am_add #(.W(3)) u_wp5 (.a(wp_ic5), .b(3'd0), .ci(1'b1), .s(wp_next_5), .co(wp5_co_u));
	am_add #(.W(3)) u_fp (.a(fp), .b(3'd0), .ci(1'b1), .s(fp_next), .co(fp_co_unused));
	am_add #(.W(3)) u_rp (.a(rp), .b(3'd0), .ci(1'b1), .s(rp_next), .co(rp_co_unused));
	am_add #(.W(3)) u_ip (.a(ip), .b(3'd0), .ci(1'b1), .s(ip_next), .co(ip_co_unused));
	am_add #(.W(3)) u_ip0 (.a(ip_0), .b(3'd0), .ci(1'b1), .s(ip_next_0), .co(ip0_co_u));
	am_add #(.W(3)) u_ip1 (.a(ip_1), .b(3'd0), .ci(1'b1), .s(ip_next_1), .co(ip1_co_u));
	am_add #(.W(3)) u_ip2 (.a(ip_2), .b(3'd0), .ci(1'b1), .s(ip_next_2), .co(ip2_co_u));
	am_add #(.W(3)) u_ip3 (.a(ip_3), .b(3'd0), .ci(1'b1), .s(ip_next_3), .co(ip3_co_u));
	am_add #(.W(3)) u_ip4 (.a(ip_4), .b(3'd0), .ci(1'b1), .s(ip_next_4), .co(ip4_co_u));
	am_add #(.W(3)) u_ip5 (.a(ip_5), .b(3'd0), .ci(1'b1), .s(ip_next_5), .co(ip5_co_u));

	/* Decouple f_ready from ic_ready: f_ready is asserted whenever queue has room */
	assign f_ready = room_f_r;
	wire f_valid_ctl, f_valid_pc;
	wire [5:0] f_valid_ic;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fv_ctl (.I0(f_valid), .O(f_valid_ctl));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fv_pc  (.I0(f_valid), .O(f_valid_pc));
	genvar gfv;
	generate
		for (gfv = 0; gfv < 6; gfv = gfv + 1) begin : g_fv_ic
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fv_ic (.I0(f_valid), .O(f_valid_ic[gfv]));
		end
	endgenerate
`else
	assign f_valid_ctl = f_valid;
	assign f_valid_pc  = f_valid;
	assign f_valid_ic  = {6{f_valid}};
`endif
	wire push_w     = f_valid_ctl && room_ctl_r;
	wire push_w_q   = f_valid_ctl && room_q_r;
	wire push_w_ic0 = f_valid_ic[0] && room_ic0_r;
	wire push_w_ic1 = f_valid_ic[1] && room_ic1_r;
	wire push_w_ic2 = f_valid_ic[2] && room_ic2_r;
	wire push_w_ic3 = f_valid_ic[3] && room_ic3_r;
	wire push_w_ic4 = f_valid_ic[4] && room_ic4_r;
	wire push_w_ic5 = f_valid_ic[5] && room_ic5_r;
	wire push_w_pc  = f_valid_pc && room_pc_r;
	wire push_w_alo = f_valid_pc && room_alo_r;
	wire push_w_ahi = f_valid_pc && room_ahi_r;
	wire [3:0] push_ctl, push_q_ce, push_pc_ce, push_alo_ce, push_ahi_ce;
	genvar gpf;
	generate
		for (gpf = 0; gpf < 4; gpf = gpf + 1) begin : g_push_buf
			assign push_ctl[gpf]    = push_w     && wp_oh_ctl_r[gpf];
			assign push_q_ce[gpf]   = push_w_q   && wp_oh_ctl_r[gpf];
			assign push_pc_ce[gpf]  = push_w_pc  && wp_oh_pc_r[gpf];
			assign push_alo_ce[gpf] = push_w_alo && wp_oh_alo_r[gpf];
			assign push_ahi_ce[gpf] = push_w_ahi && wp_oh_ahi_r[gpf];
		end
	endgenerate
	wire push_0 = push_ctl[0];
	wire push_1 = push_ctl[1];
	wire push_2 = push_ctl[2];
	wire push_3 = push_ctl[3];

	/* I$ issue interface: driven from registered q_addr/q_warp and ic_req_r */
	(* keep = "true", equivalent_register_removal = "no" *) reg ic_req_r, ic_req_r_c, ic_req_r_ca, ic_req_r_cb;
	(* keep = "true", equivalent_register_removal = "no" *) reg ic_req_r_0, ic_req_r_1, ic_req_r_2, ic_req_r_3, ic_req_r_4, ic_req_r_5;
	assign ic_req = ic_req_r;
	wire [1:0] hip = ip[1:0];
	assign ic_warp = cur_ic_warp_r;
	assign ic_addr = cur_ic_addr_r;
	assign ic_addr_cy = cur_ic_addr_cy_r;
	wire ip_advance   = ic_req_r_c  && ic_ready;
	wire ip_advance_a = ic_req_r_ca && ic_ready;
	wire ip_advance_b = ic_req_r_cb && ic_ready;
	wire neq_00 = (wp != ip);
	wire neq_10 = (wp_next != ip);
	wire neq_01 = (wp != ip_next);
	wire row0_ic = push_w ? neq_10 : neq_00;
	wire row1_ic = push_w ? neq_00 : neq_01;
	wire ic_req_nxt = ip_advance ? row1_ic : row0_ic;
	wire has_after_adv_0 = (ip_next_0 != wp_ic0);
	wire has_after_adv_1 = (ip_next_1 != wp_ic1);
	wire has_after_adv_2 = (ip_next_2 != wp_ic2);
	wire has_after_adv_3 = (ip_next_3 != wp_ic3);
	wire has_after_adv_4 = (ip_next_4 != wp_ic4);
	wire has_after_adv_5 = (ip_next_5 != wp_ic5);
	wire cur_we_idle_0 = !ic_req_r_0 && push_w_ic0;
	wire cur_we_idle_1 = !ic_req_r_1 && push_w_ic1;
	wire cur_we_idle_2 = !ic_req_r_2 && push_w_ic2;
	wire cur_we_idle_3 = !ic_req_r_3 && push_w_ic3;
	wire cur_we_idle_4 = !ic_req_r_4 && push_w_ic4;
	wire cur_we_idle_5 = !ic_req_r_5 && push_w_ic5;
	wire cur_we_adv_0  = has_after_adv_0 || push_w_ic0;
	wire cur_we_adv_1  = has_after_adv_1 || push_w_ic1;
	wire cur_we_adv_2  = has_after_adv_2 || push_w_ic2;
	wire cur_we_adv_3  = has_after_adv_3 || push_w_ic3;
	wire cur_we_adv_4  = has_after_adv_4 || push_w_ic4;
	wire cur_we_adv_5  = has_after_adv_5 || push_w_ic5;
	wire [31:0] cur_addr_adv = {
		has_after_adv_5 ? q_addr[ip_next_5[1:0]][31:30] : f_addr[31:30],
		has_after_adv_4 ? q_addr[ip_next_4[1:0]][29:24] : f_addr[29:24],
		has_after_adv_3 ? q_addr[ip_next_3[1:0]][23:18] : f_addr[23:18],
		has_after_adv_2 ? q_addr[ip_next_2[1:0]][17:12] : f_addr[17:12],
		has_after_adv_1 ? q_addr[ip_next_1[1:0]][11:6]  : f_addr[11:6],
		has_after_adv_0 ? q_addr[ip_next_0[1:0]][5:0]   : f_addr[5:0]
	};
	wire [WARP_W-1:0] cur_warp_adv = has_after_adv_5 ? q_warp[ip_next_5[1:0]] : f_warp;
	wire unused_hip_dup = &{1'b0, hip, h,
		wp0_co_u, wp1_co_u, wp2_co_u, wp3_co_u, wp4_co_u, wp5_co_u,
		ip0_co_u, ip1_co_u, ip2_co_u, ip3_co_u, ip4_co_u, ip5_co_u};

	wire fill_0 = ic_rv_c_r && (fp[1:0] == 2'd0);
	wire fill_1 = ic_rv_c_r && (fp[1:0] == 2'd1);
	wire fill_2 = ic_rv_c_r && (fp[1:0] == 2'd2);
	wire fill_3 = ic_rv_c_r && (fp[1:0] == 2'd3);

	wire rst_p = !rst_n;
	wire [1:0] h = rp[1:0];
	(* keep = "true", equivalent_register_removal = "no" *) reg d_valid_r, d_valid_r_ctl, d_valid_r_a, d_valid_r_b, d_valid_r_ha, d_valid_r_hb;
	assign d_valid = d_valid_r;
	assign d_warp = q_warp[h_lo_r];
	assign d_pc = {q_pc[h_hi_r][15:8], q_pc[h_lo_r][7:0]};
	wire pop    = d_valid_r_ctl && d_ready;
	wire pop_a  = d_valid_r_a   && d_ready;
	wire pop_b  = d_valid_r_b   && d_ready;
	wire pop_ha = d_valid_r_ha  && d_ready;
	wire pop_hb = d_valid_r_hb  && d_ready;
	wire unused_used_h = &{1'b0, used};

	wire [2:0] wp_nxt = push_w ? wp_next : wp;
	wire [2:0] rp_nxt = pop    ? rp_next : rp;
	wire room_nxt = !((wp_nxt[1:0] == rp_nxt[1:0]) && (wp_nxt[2] != rp_nxt[2]));
	wire [3:0] q_have_nxt = {
		fill_3 ? 1'b1 : (push_3 ? 1'b0 : q_have[3]),
		fill_2 ? 1'b1 : (push_2 ? 1'b0 : q_have[2]),
		fill_1 ? 1'b1 : (push_1 ? 1'b0 : q_have[1]),
		fill_0 ? 1'b1 : (push_0 ? 1'b0 : q_have[0])
	};
	wire q_have_rp_nxt  = q_have_nxt[rp[1:0]];
	wire q_have_rp1_nxt = q_have_nxt[rp_next[1:0]];
	wire d_valid_nxt = (wp_nxt != rp_nxt) && (pop ? q_have_rp1_nxt : q_have_rp_nxt);

	genvar gqs;
	generate
		for (gqs = 0; gqs < 11; gqs = gqs + 1) begin : g_qins_sl
			localparam integer QB0 = gqs * 6;
			localparam integer QBW = (QB0 + 6 <= 64) ? 6 : (64 - QB0);
			(* dont_touch = "true" *) reg [1:0] fp_sl;
			(* dont_touch = "true" *) reg [1:0] rp_sl;
			wire ic_rv_s = ic_rv_sl_r[gqs];
			wire pop_s   = (gqs < 6) ? pop_a : pop_b;
			wire fill0_sl = ic_rv_s && (fp_sl == 2'd0);
			wire fill1_sl = ic_rv_s && (fp_sl == 2'd1);
			wire fill2_sl = ic_rv_s && (fp_sl == 2'd2);
			wire fill3_sl = ic_rv_s && (fp_sl == 2'd3);
			(* shreg_extract = "no" *) reg [QBW-1:0] q_ins0_r, q_ins1_r, q_ins2_r, q_ins3_r;
			always @(posedge clk) begin
				if (fill0_sl)
					q_ins0_r <= ic_rd_r[QB0 +: QBW];
				if (fill1_sl)
					q_ins1_r <= ic_rd_r[QB0 +: QBW];
				if (fill2_sl)
					q_ins2_r <= ic_rd_r[QB0 +: QBW];
				if (fill3_sl)
					q_ins3_r <= ic_rd_r[QB0 +: QBW];
			end
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					fp_sl <= 2'd0;
					rp_sl <= 2'd0;
				end else begin
					if (ic_rv_s)
						fp_sl <= {fp_sl[1] ^ fp_sl[0], ~fp_sl[0]};
					if (pop_s)
						rp_sl <= {rp_sl[1] ^ rp_sl[0], ~rp_sl[0]};
				end
			end
			assign d_instr[QB0 +: QBW] = (rp_sl == 2'd3) ? q_ins3_r :
			                             (rp_sl == 2'd2) ? q_ins2_r :
			                             (rp_sl == 2'd1) ? q_ins1_r : q_ins0_r;
		end
	endgenerate

	always @(posedge clk) begin
		ic_rd_r <= ic_rdata;
		if (push_q_ce[0])   q_warp[0]        <= f_warp;
		if (push_pc_ce[0])  q_pc[0]          <= f_pc;
		if (push_alo_ce[0]) q_addr[0][15:0]  <= f_addr[15:0];
		if (push_ahi_ce[0]) begin q_addr[0][31:16] <= f_addr[31:16]; q_addr_cy[0] <= f_addr_cy; end
		if (push_q_ce[1])   q_warp[1]        <= f_warp;
		if (push_pc_ce[1])  q_pc[1]          <= f_pc;
		if (push_alo_ce[1]) q_addr[1][15:0]  <= f_addr[15:0];
		if (push_ahi_ce[1]) begin q_addr[1][31:16] <= f_addr[31:16]; q_addr_cy[1] <= f_addr_cy; end
		if (push_q_ce[2])   q_warp[2]        <= f_warp;
		if (push_pc_ce[2])  q_pc[2]          <= f_pc;
		if (push_alo_ce[2]) q_addr[2][15:0]  <= f_addr[15:0];
		if (push_ahi_ce[2]) begin q_addr[2][31:16] <= f_addr[31:16]; q_addr_cy[2] <= f_addr_cy; end
		if (push_q_ce[3])   q_warp[3]        <= f_warp;
		if (push_pc_ce[3])  q_pc[3]          <= f_pc;
		if (push_alo_ce[3]) q_addr[3][15:0]  <= f_addr[15:0];
		if (push_ahi_ce[3]) begin q_addr[3][31:16] <= f_addr[31:16]; q_addr_cy[3] <= f_addr_cy; end
	end

	wire cur_addr_ce_0 = cur_we_idle_0 || (ic_req_r_0 && cur_we_adv_0 && ic_ready);
	wire cur_addr_ce_1 = cur_we_idle_1 || (ic_req_r_1 && cur_we_adv_1 && ic_ready);
	wire cur_addr_ce_2 = cur_we_idle_2 || (ic_req_r_2 && cur_we_adv_2 && ic_ready);
	wire cur_addr_ce_3 = cur_we_idle_3 || (ic_req_r_3 && cur_we_adv_3 && ic_ready);
	wire cur_addr_ce_4 = cur_we_idle_4 || (ic_req_r_4 && cur_we_adv_4 && ic_ready);
	wire cur_addr_ce_5 = cur_we_idle_5 || (ic_req_r_5 && cur_we_adv_5 && ic_ready);
	wire [31:0] cur_ic_addr_nxt = {
		cur_we_idle_5 ? f_addr[31:30] : cur_addr_adv[31:30],
		cur_we_idle_4 ? f_addr[29:24] : cur_addr_adv[29:24],
		cur_we_idle_3 ? f_addr[23:18] : cur_addr_adv[23:18],
		cur_we_idle_2 ? f_addr[17:12] : cur_addr_adv[17:12],
		cur_we_idle_1 ? f_addr[11:6]  : cur_addr_adv[11:6],
		cur_we_idle_0 ? f_addr[5:0]   : cur_addr_adv[5:0]
	};
	wire [WARP_W-1:0] cur_ic_warp_nxt = cur_we_idle_5 ? f_warp : cur_warp_adv;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wp <= 3'd0;
			wp_ic0 <= 3'd0; wp_ic1 <= 3'd0; wp_ic2 <= 3'd0;
			wp_ic3 <= 3'd0; wp_ic4 <= 3'd0; wp_ic5 <= 3'd0;
			wp_oh_ctl_r <= 4'b0001;
			wp_oh_pc_r  <= 4'b0001;
			wp_oh_alo_r <= 4'b0001;
			wp_oh_ahi_r <= 4'b0001;
			room_f_r   <= 1'b1;
			room_ctl_r <= 1'b1;
			room_q_r   <= 1'b1;
			room_ic0_r <= 1'b1; room_ic1_r <= 1'b1; room_ic2_r <= 1'b1;
			room_ic3_r <= 1'b1; room_ic4_r <= 1'b1; room_ic5_r <= 1'b1;
			room_pc_r  <= 1'b1;
			room_alo_r <= 1'b1;
			room_ahi_r <= 1'b1;
			ic_rv_c_r  <= 1'b0;
			ic_rv_sl_r <= 11'd0;
			ip <= 3'd0;
			ip_0 <= 3'd0; ip_1 <= 3'd0; ip_2 <= 3'd0;
			ip_3 <= 3'd0; ip_4 <= 3'd0; ip_5 <= 3'd0;
			cur_ic_addr_r <= 32'd0;
			cur_ic_addr_cy_r <= 1'b0;
			cur_ic_warp_r <= {WARP_W{1'b0}};
			rp <= 3'd0;
			h_lo_r <= 2'd0;
			h_hi_r <= 2'd0;
			fp <= 3'd0;
			q_have <= 4'b0000;
			d_valid_r     <= 1'b0;
			d_valid_r_ctl <= 1'b0;
			d_valid_r_a   <= 1'b0;
			d_valid_r_b   <= 1'b0;
			d_valid_r_ha  <= 1'b0;
			d_valid_r_hb  <= 1'b0;
			ic_req_r   <= 1'b0;
			ic_req_r_c <= 1'b0;
			ic_req_r_ca <= 1'b0;
			ic_req_r_cb <= 1'b0;
			ic_req_r_0 <= 1'b0; ic_req_r_1 <= 1'b0; ic_req_r_2 <= 1'b0;
			ic_req_r_3 <= 1'b0; ic_req_r_4 <= 1'b0; ic_req_r_5 <= 1'b0;
		end else begin
			ic_rv_c_r  <= ic_rvalid;
			ic_rv_sl_r <= {11{ic_rvalid}};
			room_f_r   <= room_nxt;
			room_ctl_r <= room_nxt;
			room_q_r   <= room_nxt;
			room_ic0_r <= room_nxt; room_ic1_r <= room_nxt; room_ic2_r <= room_nxt;
			room_ic3_r <= room_nxt; room_ic4_r <= room_nxt; room_ic5_r <= room_nxt;
			room_pc_r  <= room_nxt;
			room_alo_r <= room_nxt;
			room_ahi_r <= room_nxt;
			d_valid_r     <= d_valid_nxt;
			d_valid_r_ctl <= d_valid_nxt;
			d_valid_r_a   <= d_valid_nxt;
			d_valid_r_b   <= d_valid_nxt;
			d_valid_r_ha  <= d_valid_nxt;
			d_valid_r_hb  <= d_valid_nxt;
			ic_req_r   <= ic_req_nxt;
			ic_req_r_c <= ic_req_nxt;
			ic_req_r_ca <= ic_req_nxt;
			ic_req_r_cb <= ic_req_nxt;
			ic_req_r_0 <= ic_req_nxt; ic_req_r_1 <= ic_req_nxt; ic_req_r_2 <= ic_req_nxt;
			ic_req_r_3 <= ic_req_nxt; ic_req_r_4 <= ic_req_nxt; ic_req_r_5 <= ic_req_nxt;
			if (push_w) begin
				wp <= wp_next;
				wp_oh_ctl_r <= {wp_oh_ctl_r[2:0], wp_oh_ctl_r[3]};
			end
			if (push_w_ic0) wp_ic0 <= wp_next_0;
			if (push_w_ic1) wp_ic1 <= wp_next_1;
			if (push_w_ic2) wp_ic2 <= wp_next_2;
			if (push_w_ic3) wp_ic3 <= wp_next_3;
			if (push_w_ic4) wp_ic4 <= wp_next_4;
			if (push_w_ic5) wp_ic5 <= wp_next_5;
			if (push_w_pc)  wp_oh_pc_r  <= {wp_oh_pc_r[2:0],  wp_oh_pc_r[3]};
			if (push_w_alo) wp_oh_alo_r <= {wp_oh_alo_r[2:0], wp_oh_alo_r[3]};
			if (push_w_ahi) wp_oh_ahi_r <= {wp_oh_ahi_r[2:0], wp_oh_ahi_r[3]};
			if (ip_advance)   ip <= ip_next;
			if (ip_advance_a) begin
				ip_0 <= ip_next_0; ip_1 <= ip_next_1; ip_2 <= ip_next_2;
			end
			if (ip_advance_b) begin
				ip_3 <= ip_next_3; ip_4 <= ip_next_4; ip_5 <= ip_next_5;
			end
			if (cur_addr_ce_0) cur_ic_addr_r[5:0]   <= cur_ic_addr_nxt[5:0];
			if (cur_addr_ce_1) cur_ic_addr_r[11:6]  <= cur_ic_addr_nxt[11:6];
			if (cur_addr_ce_2) cur_ic_addr_r[17:12] <= cur_ic_addr_nxt[17:12];
			if (cur_addr_ce_3) cur_ic_addr_r[23:18] <= cur_ic_addr_nxt[23:18];
			if (cur_addr_ce_4) cur_ic_addr_r[29:24] <= cur_ic_addr_nxt[29:24];
			if (cur_addr_ce_5) begin
				cur_ic_addr_r[31:30] <= cur_ic_addr_nxt[31:30];
				cur_ic_addr_cy_r     <= cur_we_idle_5 ? f_addr_cy :
					(has_after_adv_5 ? q_addr_cy[ip_next_5[1:0]] : f_addr_cy);
				cur_ic_warp_r        <= cur_ic_warp_nxt;
			end
			if (fill_0)
				q_have[0] <= 1'b1;
			else if (push_0)
				q_have[0] <= 1'b0;
			if (fill_1)
				q_have[1] <= 1'b1;
			else if (push_1)
				q_have[1] <= 1'b0;
			if (fill_2)
				q_have[2] <= 1'b1;
			else if (push_2)
				q_have[2] <= 1'b0;
			if (fill_3)
				q_have[3] <= 1'b1;
			else if (push_3)
				q_have[3] <= 1'b0;
			if (ic_rv_c_r)
				fp <= fp_next;
			if (pop)
				rp <= rp_next;
			if (pop_ha)
				h_lo_r <= rp_next[1:0];
			if (pop_hb)
				h_hi_r <= rp_next[1:0];
		end
	end
endmodule

`default_nettype wire
